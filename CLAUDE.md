# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Environment & Build

`ZEPHYR_SDK_INSTALL_DIR` is set permanently to `/c/Users/hoang/zephyr-sdk-1.0.1` in `~/.bashrc`.
All `west` commands run from the **workspace root** `ecu-ws/`, not from inside `ecu_stm32/`.

```bash
# Build (run from ecu-ws/)
west build -p always -b ecu_f103 -d ecu_stm32/build/abs     ecu_stm32/apps/abs
west build -p always -b ecu_f103 -d ecu_stm32/build/eps     ecu_stm32/apps/eps
west build -p always -b ecu_f103 -d ecu_stm32/build/airbag  ecu_stm32/apps/airbag
west build -p always -b ecu_f103 -d ecu_stm32/build/bringup ecu_stm32/apps/bringup

# Build all + size summary (PowerShell, run from ecu_stm32/)
.\tools\zephyr_build_all.ps1
.\tools\zephyr_build_all.ps1 -Debug   # thread analyzer + stacks + asserts

# Tests
bash ecu_stm32/tests/run_tests.sh         # host gcc, no board
bash ecu_stm32/tests/run_qemu_tests.sh    # qemu-system-arm required

# Flash via USB-UART bootloader (BOOT0=1, RESET, then:)
python ecu_stm32/flash_uart.py --node ABS --port COM4 --monitor
# After flash: BOOT0=0, RESET to run. --monitor-only to view logs only.
```

---

## Hardware Constraints (STM32F103C8 "Blue Pill")

Do not modify these without checking the referenced files first.

| Resource | Constraint | Where defined |
|----------|-----------|---------------|
| Flash | 64 KB total. ABS 61%, EPS 67%, Airbag 64%, EPS+debug 93% | `zephyr_build_all.ps1` output |
| RAM | 20 KB total. ABS 52%, EPS 47%, Airbag 46% | same |
| CPU | Cortex-M3, **no FPU** | — |
| Clock | HSE 8 MHz → PLL ×9 → 72 MHz SYSCLK, APB1 36 MHz | `boards/sang/ecu_f103/ecu_f103.dts` |
| ADC clock | **≤ 14 MHz** (RM0008 hard limit) → set to 12 MHz via `ADC_PRE_DIV_6` | `apps/eps/boards/ecu_f103.overlay` |
| CAN | bxCAN 500 kbps on PB8/PB9 (AFIO remap 1). Shares packet SRAM with USB → USB stays disabled | `ecu_f103.dts` |
| CAN filters | 28 filter banks total (bxCAN). `ECU_CAN_MAX_SUBSCRIPTIONS` default 4, max 28 | `lib/ecu_can/Kconfig` |
| I2C | STM32F1 erratum: stuck BUSY after error. Recovery = `i2c_recover_bus()` **+** `reset_line_toggle_dt()` (RCC reset). Do not simplify to one step | `apps/airbag/src/mpu6050.c:mpu6050_bus_recover()` |
| Timers | TIM3 used by both ABS (prescaler 0 → 20 kHz PWM) and EPS (prescaler 71 → 1 MHz servo base). They are **different firmware images** — no conflict at runtime | `apps/abs/boards/ecu_f103.overlay`, `apps/eps/boards/ecu_f103.overlay` |
| USART1 | Shared between console (115200 bps) and STM32 ROM bootloader (BOOT0=1, 8E1 parity, 38400 bps default) | `ecu_f103.dts`, `flash_uart.py` |

**No float/double rule:** `common/` and `apps/` use Q8 fixed-point for all ramps and EMA filters (saves ~1 KB flash over soft-float). Do not introduce `float`/`double`. Fixed-point helpers are in `common/drive_math.h` and inline in `common/abs_logic.c`, `common/eps_logic.c`.

**Flash budget rule:** `CONFIG_CBPRINTF_NANO=y` + `CONFIG_CBPRINTF_REDUCED_INTEGRAL=y` in `apps/common/ecu_app.conf` saves 688 B per node (no 64-bit or float printf). Do not remove these. Add new log statements only with `%d`, `%u`, `%s` — not `%f`, `%lld`.

---

## CAN Bus Matrix

All IDs, DLCs, periods, and payload encode/decode are in `common/can_matrix.h`. Do not hardcode CAN IDs or DLC values in app code — use the macros from that file.

| ID | Producer | DLC | Period | Payload (byte index) |
|----|----------|-----|--------|----------------------|
| `0x010` | Airbag | 1 | 500 ms safe / 100 ms crash | `[0]` 0=SAFE 1=CRASH |
| `0x100` | EPS | 3 | 50 ms active / 500 ms idle | `[0]` throttle% `[1]` brake% `[2]` steering 0–255 |
| `0x102` | ABS | 3 | 50 ms | `[0:1]` avg RPM big-endian `[2]` abs_active |

Lower ID = higher CAN arbitration priority. `0x010` (Airbag crash) wins bus over all other nodes.

**Fail-safe chain:** `0x010`=CRASH → ABS and EPS cut all outputs immediately (via `atomic_t`, not waiting for the next control period). ABS also cuts if `0x100` absent > 1200 ms (`k_work_delayable`).

---

## Zephyr Layer Map

Use this to decide **which file to edit** for any task. Reading source is only needed for details within a layer.

```
┌─────────────────────────────────────────────────────────────────────┐
│ LAYER 1 — HARDWARE DESCRIPTION (Device Tree)                        │
│   boards/sang/ecu_f103/ecu_f103.dts     clock, USART1, CAN1, IWDG  │
│   apps/<node>/boards/ecu_f103.overlay   per-app peripherals:        │
│     abs:    TIM3 CH1-4 (PWM 20kHz), EXTI PA4/PA5 (encoders)        │
│     eps:    ADC1+DMA1 (PA0,PA2), TIM3 CH1 (20ms servo)             │
│     airbag: I2C2 PB10/11 (400kHz), TIM2 CH1 (buzzer PA0)           │
│   dts/bindings/  custom compatible strings for drivers              │
├─────────────────────────────────────────────────────────────────────┤
│ LAYER 2 — DRIVERS (Zephyr driver model, reusable across nodes)      │
│   drivers/sensor/wheel_encoder/wheel_encoder.c                      │
│     API: sensor_sample_fetch() + sensor_channel_get(SENSOR_CHAN_RPM)│
│     GPIO interrupt → M/T edge timestamps → RPM, 1ms glitch filter  │
│   drivers/motor/hbridge/hbridge.c                                   │
│     API: hbridge_drive(dev, dir, duty) / hbridge_coast(dev)         │
│     Two PWM channels per motor (forward + reverse), never both high │
│   apps/airbag/src/mpu6050.c  (NOT in drivers/ — not a Zephyr       │
│     sensor driver, STM32F1-specific recovery, only 1 user)          │
│     API: mpu6050_init() / mpu6050_read_accel(xyz) /                 │
│          mpu6050_bus_recover()                                       │
├─────────────────────────────────────────────────────────────────────┤
│ LAYER 3 — ZEPHYR SERVICES (OS primitives, CAN wrapper)              │
│   lib/ecu_can/ecu_can.c                                             │
│     ecu_can_init(mode) / ecu_can_subscribe(id,dlc,handler,ud)       │
│     ecu_can_start() / ecu_can_send(id,data,dlc)                     │
│     ecu_can_rx_timed_out(id,ms) / ecu_can_get_stats(&st)            │
│     ISR → k_msgq → RX thread → DLC check → handler                 │
│     Wrong DLC: frame dropped, timeout NOT refreshed                 │
│     TX: non-blocking, drops frame if no mailbox free                │
│   include/ecu/ecu_can.h      public API for all app code            │
│   include/ecu/drivers/hbridge.h                                     │
├─────────────────────────────────────────────────────────────────────┤
│ LAYER 4 — PURE LOGIC (plain C, no Zephyr, host-testable)            │
│   common/can_matrix.h       CAN IDs, DLCs, encode/decode macros     │
│   common/can_rx_table.c/.h  subscription dispatch, DLC, timeouts   │
│   common/abs_logic.c/.h     abs_ctrl_step(st, in, out)              │
│     soft-start Q8 ramp, ABS stutter (50ms/100ms), fail-safe cut     │
│   common/eps_logic.c/.h     servo EMA + deadband + 30µs slew        │
│   common/eps_mode.c/.h      idle after 3s, ADC averaging            │
│   common/airbag_logic.c/.h  crash threshold |a|² > (5g)²           │
│   common/airbag_state.c/.h  crash latch, buzzer 5s, frame schedule  │
│   common/wheel_speed.c/.h   M/T RPM, 1ms glitch, stall timeout     │
│   common/fixed_rate.h       skip missed steps, no catch-up burst    │
│   common/drive_math.h       Q8 PWM duty helpers                     │
├─────────────────────────────────────────────────────────────────────┤
│ LAYER 5 — GLUE / APPLICATION (Zephyr app per ECU node)              │
│   apps/<node>/src/main.c    only file: wires layers 2-4 together    │
│     reads HW → fills plain input struct                             │
│     calls common/*_step()                                           │
│     applies output struct → HW                                      │
│     inter-thread state: atomic_t only, no mutex                     │
│   apps/<node>/boards/ecu_f103.overlay  (layer 1 addition)           │
│   apps/<node>/prj.conf      Kconfig overrides                       │
│   apps/<node>/Kconfig        node tunables (stack, priority, WDT)   │
└─────────────────────────────────────────────────────────────────────┘
```

**Where to add new code:**
- New control decision / algorithm → `common/` (plain C, add host test in `tests/`)
- New reusable peripheral driver → `drivers/` (implement Zephyr API)
- One-node-only I2C/SPI helper → `apps/<node>/src/` (like mpu6050.c)
- New CAN ID or payload format → `common/can_matrix.h` first
- New peripheral for one node → `apps/<node>/boards/ecu_f103.overlay`
- New shared Kconfig tunable → `apps/common/Kconfig.ecu_app`
- New per-node Kconfig tunable → `apps/<node>/Kconfig`

---

## Thread Model & Timing

| Thread | Node | Period | Priority | Stack | WDT |
|--------|------|--------|----------|-------|-----|
| ecu_can RX | all | event | 2 | 768 B | — |
| control | ABS | 10 ms | 5 | 1024 B | 200 ms |
| control | EPS | 10 ms | 5 | 1024 B | 200 ms |
| control | Airbag | 5 ms | 4 | 1280 B | 300 ms |

CAN RX thread has higher priority than control threads (lower number = higher). It updates `atomic_t` variables read by the control thread each period. Never add a mutex or `k_sem_take` on the data path between CAN RX and control threads.

Task watchdog channels are on the IWDG hardware watchdog. If a control thread hangs for longer than its WDT timeout, the MCU resets. Do not increase WDT timeouts without bench-testing the worst-case loop time.

---

## Kconfig & Config Layering

```
apps/common/ecu_app.conf        loaded FIRST (CMakeLists.txt sets CONF_FILE)
apps/<node>/prj.conf            loaded SECOND, wins on conflict
apps/common/Kconfig.ecu_app     template sourced by apps/<node>/Kconfig
zephyr/Kconfig                  module root: ECU_COMMON, ECU_CAN, WHEEL_ENCODER, HBRIDGE
```

Shared options in `ecu_app.conf` (do not duplicate in prj.conf):
`CONFIG_CAN`, `CONFIG_ECU_CAN`, `CONFIG_WATCHDOG`, `CONFIG_TASK_WDT`, `CONFIG_LOG`,
`CONFIG_CBPRINTF_NANO`, `CONFIG_CBPRINTF_REDUCED_INTEGRAL`

Node-only options (in `apps/<node>/prj.conf`):
- abs: `CONFIG_GPIO`, `CONFIG_PWM`, `CONFIG_SENSOR`, `CONFIG_ECU_CAN_MAX_SUBSCRIPTIONS=2`
- eps: `CONFIG_ADC`, `CONFIG_ADC_STM32_DMA`, `CONFIG_PWM`, `CONFIG_ECU_CAN_MAX_SUBSCRIPTIONS=1`
- airbag: `CONFIG_I2C`, `CONFIG_I2C_STM32_BUS_RECOVERY`, `CONFIG_RESET`, `CONFIG_PWM`, `CONFIG_ECU_CAN_MAX_SUBSCRIPTIONS=2`
