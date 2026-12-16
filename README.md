# STM32 Multi-ECU CAN Network on Zephyr RTOS

Zephyr RTOS **v4.5.0** firmware for **3 ECUs** (**EPS**, **ABS**, **Airbag**) on STM32F103C8 boards, communicating over a **500 kbps CAN 2.0A bus**. The repository is a West manifest repository and a Zephyr module, with an out-of-tree board, two device drivers, a shared CAN layer and tests that run on the PC (host gcc and QEMU).

## Architecture

```mermaid
flowchart TB
    subgraph ECUs["STM32F103C8 nodes, board ecu_f103"]
        direction LR
        EPS["<b>EPS ECU (0x100)</b><br/>ADC1 + DMA · servo PWM"]
        ABS["<b>ABS ECU (0x102)</b><br/>2x sang,wheel-encoder · 2x sang,hbridge-motor"]
        AIRBAG["<b>Airbag ECU (0x010)</b><br/>MPU6050 on I2C2 · buzzer PWM"]
    end

    CAN(["<b>500 kbps CAN 2.0A bus</b><br/>bxCAN + SN65HVD230 · ecu_can layer"])

    EPS -->|"TX 0x100: Throttle, Brake, Steer"| CAN
    CAN -->|"RX 0x010"| EPS

    ABS -->|"TX 0x102: RPM, ABS Flag"| CAN
    CAN -->|"RX 0x100, 0x010"| ABS

    AIRBAG -->|"TX 0x010: Crash Flag"| CAN
    CAN -->|"RX 0x100, 0x102"| AIRBAG
```

- **EPS (`apps/eps`)**: reads the steering and brake potentiometers (ADC1, 8× oversampling by DMA), runs a scripted 30 s throttle profile, drives the steering servo with EMA smoothing, deadband and slew-rate limit, goes idle after 3 s without driver input, and sends `0x100` every 50 ms (500 ms when idle).
- **ABS (`apps/abs`)**: measures both wheel speeds with the M/T method, drives two DC motors through H-bridges at 20 kHz with a soft start, releases a locking wheel (`brake > 30 %` and `< 100 RPM`) for 50 ms of every 100 ms, cuts the motors when `0x100` is missing for 1200 ms or on an Airbag crash frame, and sends `0x102` every 50 ms.
- **Airbag (`apps/airbag`)**: reads the MPU6050 every 5 ms with its 44 Hz low-pass filter, latches a crash above 5 g, sounds the buzzer for 5 s, sends `0x010` (SAFE every 500 ms, CRASH at once and then every 100 ms), recovers the sensor and the I2C bus at run time, and prints the network status on USART1.
- **All nodes**: one control thread at a fixed rate, CAN RX handled in the `ecu_can` thread, task watchdog on the hardware IWDG, Kconfig options shared through `apps/common/`.
- **Shared logic (`common/`)**: CAN matrix and control decisions in plain C with no Zephyr dependency, unit-tested on the PC.

## CAN Bus Matrix (500 kbps, Standard ID)

| CAN ID | Producer | Period | Payload |
| :--- | :--- | :--- | :--- |
| `0x010` | Airbag | 500 ms safe heartbeat (`data[0] = 0`) / 100 ms during a crash (`data[0] = 1`) | `[0]`: `0` = safe, `1` = crash emergency stop (highest arbitration priority) |
| `0x100` | EPS | 50 ms / 500 ms | `[0]`: throttle % (scripted profile), `[1]`: brake %, `[2]`: steering (0–255) |
| `0x102` | ABS | 50 ms | `[0–1]`: average RPM (big-endian), `[2]`: `abs_active` |

## Repository layout

| Path | Content |
| :--- | :--- |
| [`west.yml`](west.yml) | Pins Zephyr `v4.5.0` and pulls only `hal_stm32`, `cmsis`, `cmsis_6` into `<workspace>/deps/` |
| [`zephyr/module.yml`](zephyr/module.yml) | Exposes this repo's `boards/` and `dts/` to the Zephyr build |
| [`boards/sang/ecu_f103/`](boards/sang/ecu_f103/) | Out-of-tree board (HWMv2): STM32F103C8, HSE 8 MHz → 72 MHz, `usart1` console (PA9/PA10), `can1` 500 kbps on PB8/PB9 (remap 1) with SN65HVD230, `iwdg`, PC13 LED |
| [`apps/bringup/`](apps/bringup/) | Board bring-up: LED, logging, bxCAN loopback self-test, then CAN state + `TEC`/`REC` every 5 s |
| [`lib/ecu_can/`](lib/ecu_can/), [`include/ecu/ecu_can.h`](include/ecu/ecu_can.h) | Shared CAN layer on the Zephyr CAN API (`CONFIG_ECU_CAN`) |
| [`zephyr/Kconfig`](zephyr/Kconfig), [`zephyr/CMakeLists.txt`](zephyr/CMakeLists.txt) | Module Kconfig / CMake: `CONFIG_ECU_COMMON` builds `common/` as a Zephyr library |
| [`drivers/sensor/wheel_encoder/`](drivers/sensor/wheel_encoder/wheel_encoder.c) | `sang,wheel-encoder` sensor driver: GPIO-interrupt edge timestamps, `SENSOR_CHAN_RPM` by the M/T method, edge glitch filter ([binding](dts/bindings/sensor/sang,wheel-encoder.yaml)) |
| [`drivers/motor/hbridge/`](drivers/motor/hbridge/hbridge.c) | `sang,hbridge-motor` driver: two PWM inputs per motor, never both driven, starts released ([binding](dts/bindings/motor/sang,hbridge-motor.yaml), [API](include/ecu/drivers/hbridge.h)) |
| [`apps/abs/`](apps/abs/) | ABS ECU on Zephyr (see below) |
| [`apps/eps/`](apps/eps/) | EPS ECU on Zephyr (see below) |
| [`apps/airbag/`](apps/airbag/) | Airbag ECU on Zephyr (see below) |
| [`tests/zephyr/ecu_can/`](tests/zephyr/ecu_can/) | ztest suite for `ecu_can`: QEMU (`qemu_cortex_m3`, software CAN loopback) or the board (bxCAN loopback mode) |
| [`tests/zephyr/drivers/`](tests/zephyr/drivers/) | ztest suite for the wheel encoder (emulated GPIO) and H-bridge (FFF fake PWM) drivers, in QEMU |
| [`common/`](common/) | Plain C logic shared by the nodes and tested on the PC: CAN matrix, ABS/EPS/Airbag decisions, M/T wheel speed, CAN RX table, fixed-rate scheduling |
| [`apps/common/`](apps/common/) | Shared Kconfig fragment, Kconfig template and bench `debug.conf` |
| [`tests/`](tests/) | Host tests (`run_tests.sh`) and ztest suites (`run_qemu_tests.sh`) |
| [`bench/`](bench/) | Hardware bring-up checklist and bench reports |
| [`upstream/`](upstream/) | Patch for upstream Zephyr |
| [`tools/`](tools/) | `zephyr_build_all.ps1` (build the three nodes), `can_logger.py` (Airbag telemetry to CSV) |
| [`flash_uart.py`](flash_uart.py) | Flasher (STM32 USART1 bootloader or ST-Link) and serial monitor |

**Status:** all three nodes build without warnings, and the host tests and the 14 ztests in QEMU pass. **Not yet run on hardware:** the first bench run follows [`bench/zephyr-bringup-checklist.md`](bench/zephyr-bringup-checklist.md).

**Upstream:** this work found that the Zephyr STM32F1 boards which enable ADC1 leave it at 36 MHz (limit 14 MHz). A patch and PR text are ready in [`upstream/`](upstream/README.md), not submitted yet.

## The nodes

### ABS (`apps/abs`)

| Function | Implementation |
| :--- | :--- |
| Wheel speed | 2 × `sang,wheel-encoder` devices from DT: each edge timestamped with the cycle counter, RPM by the M/T method (`common/wheel_speed.c`), read every 10 ms; edges closer than 1 ms rejected (`min-edge-interval-us`) |
| Motors | 2 × `sang,hbridge-motor` devices (`pwm_set_pulse_dt`), **20 kHz PWM** (`PWM_HZ(20000)`, TIM3 at 72 MHz) into an L9110S dual H-bridge module. The rate is one define in the overlay, to be confirmed on the bench (checklist, section 3) |
| `0x100` timeout | `k_work_delayable` re-armed by each valid `0x100`: motors cut at exactly 1200 ms |
| Airbag crash `0x010` | motors cut in the CAN RX thread as soon as the frame is handled |
| Scheduling | one control thread at a fixed 10 ms rate (`K_TIMEOUT_ABS_MS`, no drift). A step that overruns does not cause a burst of catch-up steps: the missed steps are skipped and counted (`OVR=` in the log, `common/fixed_rate.h`) |
| Hang protection | task watchdog on the hardware IWDG: no check-in for 200 ms → reset (bridges start released) |

Control decisions (`abs_ctrl_step`, timeout rule) are in `common/abs_logic.c`.

```powershell
west build -p always -b ecu_f103 -d ecu_stm32/build/abs ecu_stm32/apps/abs
python ecu_stm32/flash_uart.py --node ABS --port COM4 --monitor
```

### EPS (`apps/eps`)

| Function | Implementation |
| :--- | :--- |
| Potentiometers | `zephyr,user` `io-channels` (`steering`, `brake`), one `adc_read_dt()` per 10 ms step with 8 back-to-back rounds (`extra_samplings`) moved by DMA1 channel 1 (`CONFIG_ADC_STM32_DMA`) and averaged (`CONFIG_EPS_ADC_OVERSAMPLING`) |
| ADC clock | `adc_pre` clock in DT: `ADC_PRE(ADC_PRE_DIV_6)` = 12 MHz (the reset value /2 gives 36 MHz, above the 14 MHz limit) |
| Servo | `pwm_set_pulse_dt()` on `pwms = <&pwm3 1 PWM_MSEC(20) …>`; a 0 ns pulse stops the servo |
| Idle / emergency / frame | `common/eps_mode.c` (host-tested); the app only does I/O under one mutex |
| Airbag crash `0x010` | servo stopped in the CAN RX thread as soon as the frame is handled; throttle 0 % / brake 100 % |
| Hang protection | task watchdog on the IWDG (200 ms) |

```powershell
west build -p always -b ecu_f103 -d ecu_stm32/build/eps ecu_stm32/apps/eps
python ecu_stm32/flash_uart.py --node EPS --port COM4 --monitor
```

### Airbag (`apps/airbag`)

| Function | Implementation |
| :--- | :--- |
| MPU6050 | `i2c_dt_spec` from the `sang,mpu6050-accel` node on `&i2c2` (400 kHz), `i2c_burst_read_dt()` every **5 ms**; 10 ms limit per transfer with `zephyr,transfer-timeout-ms`; on-chip low-pass filter at 44 Hz (`CONFIG_AIRBAG_MPU_DLPF_CFG`), gyro PLL clock |
| I2C bus recovery | `i2c_recover_bus()` (`CONFIG_I2C_BUS_RECOVERY`, `scl-gpios` / `sda-gpios` in DT), then `reset_line_toggle_dt()` on I2C2 (stuck BUSY flag) and `i2c_configure()` |
| Crash latch, buzzer, 0x010 schedule, recovery policy | `common/airbag_state.c` (host-tested) |
| Crash frame | at once on the first sample over 5 g, then every 100 ms |
| Buzzer | `pwm_set_pulse_dt()` with `PWM_POLARITY_INVERTED` (active low) |
| Telemetry line | `LOG_INF` with integer centi-g formatting, parsed by `tools/can_logger.py`; includes `EPS=OK/LOST ABS=OK/LOST` and `OVR=` (skipped 5 ms steps, e.g. after an I2C timeout) |
| Hang protection | task watchdog on the IWDG (300 ms) |

`ST=` is Zephyr's `enum can_state` (0 = error-active, 1 = warning, 2 = passive, 3 = bus-off).

The application reads the MPU6050 registers itself instead of using the upstream `invensense,mpu6050` sensor driver, which stays not ready for good when the sensor is missing at boot. The node can then recover the sensor at run time.

```powershell
west build -p always -b ecu_f103 -d ecu_stm32/build/airbag ecu_stm32/apps/airbag
python ecu_stm32/flash_uart.py --node Airbag --port COM4 --monitor
python ecu_stm32/tools/can_logger.py --port COM4
```

### Design choices

Algorithm and hardware choices, each backed by a host test or simulation:

| Node | Choice | Why / measured |
| :--- | :--- | :--- |
| ABS | Wheel speed by the M/T method, read every 10 ms | [`test_abs_sim.c`](tests/test_abs_sim.c) simulates a wheel at 20 PPR. **Lock detection:** in a hard stop, 23 ms after the wheel falls below 100 RPM, against 83 ms for the 50 ms counting window. **Flicker at a steady 110 RPM:** the window method alternates between 60 and 120 RPM and flips the lock decision 18 times in 2.8 s, which is 18 false releases. M/T: 0 |
| ABS | Motor PWM at 20 kHz | At a low rate such as 15 Hz the motor current follows each 33 ms on/off phase (jerky, audible). At 20 kHz the winding inductance smooths it |
| ABS | Encoder edge glitch filter (1 ms) | Opto-interrupter comparators chatter on slow edges and pick up motor PWM noise. One extra edge would add a whole pulse |
| Airbag | MPU6050 DLPF 44 Hz, read every 5 ms | Anti-aliasing (bandwidth below half the read rate), fewer false crashes from short knocks, up to 10 ms earlier detection |
| EPS | 8× ADC averaging through DMA | About 2.8× less random noise on steering and brake for 0.35 ms of ADC time per step, with no CPU load (the thread waits on the DMA) |
| ABS, EPS | Q8 fixed point instead of `float` | No soft-float on the FPU-less Cortex-M3 |

Left as they are on purpose:
- The ABS decision uses an absolute rule (`brake > 30 %` and wheel `< 100 RPM`, released for 50 ms of every 100 ms). A slip-ratio controller (wheel vs. vehicle reference speed) would be the next step, but it changes the demo's behaviour and needs bench tuning.
- The log UART uses polled output. The log thread has the lowest priority, so it only uses otherwise idle time. Async UART with DMA would cost about 3 KB of flash on the nodes that have no DMA driver yet.

## CAN layer (`ecu_can`)

```c
ecu_can_init(CAN_MODE_NORMAL);
ecu_can_subscribe(CAN_ID_AIRBAG, CAN_DLC_AIRBAG, on_airbag, NULL);  /* one exact-match HW filter */
ecu_can_start();
ecu_can_send(CAN_ID_EPS, data, CAN_DLC_EPS);                       /* non-blocking */
if (ecu_can_rx_timed_out(CAN_ID_EPS, ABS_EPS_TIMEOUT_MS)) { /* fail-safe */ }
```

| Feature | Implementation |
| :--- | :--- |
| Acceptance filtering | `can_add_rx_filter_msgq()` with `CAN_STD_ID_MASK` (one exact-match hardware filter per subscribed ID) |
| RX path | the ISR only queues the frame; one RX thread (`CONFIG_ECU_CAN_RX_THREAD_PRIO`) checks the DLC and calls the handler |
| DLC check | expected DLC per subscribed ID; wrong-length frames are dropped and counted, and never refresh the timeout |
| RX timeout | per-ID `seen` flag and `ecu_can_rx_timed_out()` for every subscribed ID |
| TX | non-blocking `can_send()` with a TX-done callback: `tx_ok`, `tx_err`, `tx_dropped` counters |
| Bus-off | automatic recovery (bxCAN `ABOM`), `can_add_state_change_callback()` counts bus-off events, `can_get_state()` for `TEC`/`REC` |

The frame checking (`common/can_rx_table.c`) is plain C and covered by the host tests (`bash tests/run_tests.sh`). The Zephyr glue is covered by a ztest suite. It runs in QEMU on the PC (`bash tests/run_qemu_tests.sh`, see "Testing"). The same suite also runs on the board with bxCAN in loopback mode (no transceiver needed) and prints the result on USART1:
```powershell
west build -p always -b ecu_f103 -d ecu_stm32/build/test_ecu_can ecu_stm32/tests/zephyr/ecu_can
python ecu_stm32/flash_uart.py --build-dir ecu_stm32/build/test_ecu_can --port COM4 --monitor
```

## Build & flash

### Workspace setup
```powershell
mkdir ecu-ws; cd ecu-ws
git clone https://github.com/Sang-HCMUT/stm32-multi-ecu-can-network ecu_stm32
west init -l ecu_stm32
west update --narrow -o=--depth=1
pip install -r deps/zephyr/scripts/requirements-base.txt
west sdk install --version 1.0.1 -t arm-zephyr-eabi
```

### Build and flash
Build directories follow `build/<app>` inside this repo, which is where `flash_uart.py` looks for Zephyr images.
```powershell
west build -p always -b ecu_f103 -d ecu_stm32/build/bringup ecu_stm32/apps/bringup
.\ecu_stm32\tools\zephyr_build_all.ps1          # abs, eps, airbag: sizes, warning count, flash commands
.\ecu_stm32\tools\zephyr_build_all.ps1 -Debug   # build/<app>_debug with debug.conf
```
`flash_uart.py` flashes the image over the STM32 USART1 system bootloader (`BOOT0 = 1`, wiring below) or ST-Link. The flash address is read from the build's `.config`:
```powershell
python ecu_stm32/flash_uart.py --build-dir ecu_stm32/build/bringup --port COM4 --monitor   # USB-UART
python ecu_stm32/flash_uart.py --build-dir ecu_stm32/build/bringup --method swd            # ST-Link
python ecu_stm32/flash_uart.py --node ABS --port COM4                                     # = build/abs
python ecu_stm32/flash_uart.py --build-dir ecu_stm32/build/bringup --dry-run               # print the command only
```
`west flash -d ecu_stm32/build/bringup` (OpenOCD) and `west debug` also work with an ST-Link.

### Configuration (Kconfig)

| File | Role |
| :--- | :--- |
| [`apps/common/ecu_app.conf`](apps/common/ecu_app.conf) | Shared by the three nodes: CAN + `ecu_can`, task watchdog, logging, nano `cbprintf`. Each app's `CMakeLists.txt` puts it first in `CONF_FILE`, so the node's `prj.conf` can override it |
| [`apps/common/Kconfig.ecu_app`](apps/common/Kconfig.ecu_app) | Kconfig template sourced by each app's `Kconfig`: `CONFIG_<APP>_CTRL_STACK_SIZE`, `_CTRL_PRIORITY`, `_WDT_TIMEOUT_MS`, `_LOG_PERIOD_MS` and `_LOG_LEVEL` (Zephyr log template) |
| [`apps/common/debug.conf`](apps/common/debug.conf) | Bench build: thread analyzer (threads + ISR stack every 10 s), `CONFIG_INIT_STACKS`, asserts |
| `lib/ecu_can/Kconfig`, `drivers/*/Kconfig` | Library / driver options (`CONFIG_ECU_CAN_*`, `CONFIG_WHEEL_ENCODER`, `CONFIG_HBRIDGE`) |

Control timing that defines the system behaviour (10 ms steps, 1200 ms EPS timeout, CAN periods) stays in `common/*.h`. Only RTOS tunables are Kconfig options. For example:

```powershell
west build -b ecu_f103 -d ecu_stm32/build/airbag ecu_stm32/apps/airbag -- "-DCONFIG_AIRBAG_LOG_PERIOD_MS=1000"
west build -p always -b ecu_f103 -d ecu_stm32/build/abs_debug ecu_stm32/apps/abs -- "-DEXTRA_CONF_FILE=../common/debug.conf"
west build -d ecu_stm32/build/abs -t menuconfig
```

In Windows PowerShell 5.1, put `-D...=...` arguments in quotes. Otherwise PowerShell splits them at `=` and CMake ignores the value.

### Footprint

| Build | Flash (of 64 KB) | RAM (of 20 KB) |
| :--- | :--- | :--- |
| `apps/bringup` | 32.1 KB (49%) | 6.5 KB (33%) |
| `apps/abs` | 39.7 KB (61%) | 10.6 KB (52%) |
| `apps/eps` | 44.0 KB (67%) | 9.6 KB (47%) |
| `apps/airbag` | 41.9 KB (64%) | 9.5 KB (46%) |
| `apps/abs` + `debug.conf` | 56.6 KB (86%) | 13.7 KB (67%) |
| `apps/eps` + `debug.conf` | 60.8 KB (93%) | 12.7 KB (62%) |

Flash saved, measured one change at a time:

- **Nano `cbprintf` with 32-bit conversions** (`CONFIG_CBPRINTF_NANO`, `CONFIG_CBPRINTF_REDUCED_INTEGRAL`): −688 B in each app. The logs only print integers and strings.
- **ABS soft-start ramp and EPS servo EMA in Q8 fixed point** instead of `float`: about −1 KB each. The Cortex-M3 has no FPU, so `float` pulled in the soft-float add/mul/convert helpers. `test_fixed_point_matches_float` keeps the result within 1 count of a `float` reference.
- **Airbag log**: prints the g values with integer `%s%u.%02u` fields instead of `snprintk()` into stack buffers. Size-neutral, because Zephyr's `log_output.c` still pulls in picolibc's `snprintf`. The main benefit is no formatted copy on the control stack.

Stack sizes are not lowered yet. A `-fstack-usage` build (`CONFIG_STACK_USAGE`) gives the largest control-thread frames as ABS 192 B, EPS 136 B and Airbag 392 B (the Airbag frame holds the 23 log arguments). With the logging chain on top (`z_log_msg_static_create` 136 B, `cbvprintf_package` 104 B), worst cases come to roughly 0.5–0.8 KB against 1024 / 1024 / 1280 B stacks. The 2 KB ISR stack and these stacks will be sized from `debug.conf` measurements on the board (see the bring-up checklist).

## Hardware

![Full 3-ECU CAN Bus Testbench](assets/hw_overview.jpg)

| EPS ECU (`0x100`) | ABS ECU (`0x102`) | Airbag ECU (`0x010`) |
| :---: | :---: | :---: |
| ![EPS ECU](assets/hw_eps.jpg) | ![ABS ECU](assets/hw_abs.jpg) | ![Airbag ECU](assets/hw_airbag.jpg) |
| STM32F103 + Potentiometers + SG90 Servo + SN65HVD230 | STM32F103 + Dual DC Motors + Encoders + SN65HVD230 | STM32F103 + MPU6050 + Buzzer + SN65HVD230 |

Pin assignment (board `ecu_f103` and the app overlays):

| Node | Peripheral | Pins | Function |
| :--- | :--- | :--- | :--- |
| all | `can1` | `PB8` (RX), `PB9` (TX) | 500 kbps CAN, SN65HVD230 transceiver |
| all | `usart1` | `PA9` (TX), `PA10` (RX) | Console / logs at 115200 bps, ROM bootloader for flashing |
| all | SWD | `PA13` (SWDIO), `PA14` (SWCLK) | ST-Link (optional) |
| EPS | `adc1` | `PA0` (IN0), `PA2` (IN2) | Steering and brake potentiometers (DMA) |
| EPS | `pwm3` | `PA6` (TIM3_CH1) | Steering servo, 50 Hz, 1.0–2.0 ms |
| ABS | GPIO interrupts | `PA4`, `PA5` | Left and right wheel encoders |
| ABS | `pwm3` | `PA6`, `PA7`, `PB0`, `PB1` (TIM3_CH1..4) | L9110S module, 20 kHz: `PA6` → A-1A, `PA7` → A-1B (motor A, right wheel), `PB0` → B-1A, `PB1` → B-1B (motor B, left wheel). Module VCC from the motor supply, GND shared with the MCU |
| Airbag | `i2c2` | `PB10` (SCL), `PB11` (SDA) | MPU6050 (±8 g) |
| Airbag | `pwm2` | `PA0` (TIM2_CH1) | Crash buzzer, active low |

## Testing

Everything below runs on the development PC: no board, programmer or CI service is needed.

```bash
bash tests/run_tests.sh        # host gcc + Python (Git Bash on Windows)
bash tests/run_qemu_tests.sh   # Zephyr ztests in qemu-system-arm
```

### Host tests

| Test suite | Code under test | Verified scenarios |
| :--- | :--- | :--- |
| [test_common.c](tests/test_common.c) | `common/` | CAN payload encode/decode and 16-bit RPM saturation, throttle profile bounds and 30 s period, servo slew limit (30 µs per step) and deadband, RPM from pulse count, 1200 ms timeout boundary, soft-start / crash cut / ABS release on a locking wheel, crash threshold exactly at 5 g and at full-scale without overflow, Q8 fixed-point ramp / EMA within 1 count of a `float` reference over 20 000 random steps, fixed-rate scheduler skips missed steps after an overrun instead of bursting |
| [test_can_rx_table.c](tests/test_can_rx_table.c) | `common/can_rx_table.c` | Subscription rules (11-bit ID, DLC ≤ 8, duplicate, table full), dispatch to the handler, wrong DLC rejected without refreshing the timeout, unknown ID counted, `1200 ms` timeout boundary (valid at 1200 ms, timed out at 1201 ms), frame at tick 0 counts as received, tick wrap-around |
| [test_airbag_state.c](tests/test_airbag_state.c) | `common/airbag_state.c` | SAFE frame at boot and every 500 ms, crash latched with its first frame sent at once and then every 100 ms, buzzer for 5 s and no re-trigger, MPU6050 recovery after 10 failed reads or while not ready (at most every 500 ms), integer centi-g text equal to `printf("%.2f")` over the whole raw range |
| [test_eps_mode.c](tests/test_eps_mode.c) | `common/eps_mode.c` | Idle after more than 3 s without driver input (3000 ms boundary), reported once, ADC noise below the threshold ignored, wake-up on brake movement, servo enable and 50 / 500 ms frame period, emergency forces throttle 0 % / brake 100 % but keeps steering, no wake-up from idle during an emergency, recovery restarts the throttle profile, ADC oversampling average (rounding, channels kept apart, noise cancelled) |
| [test_drive_math.c](tests/test_drive_math.c) | `common/drive_math.h` | PWM pulse from duty at 0 / full scale / clamped, 30 % ABS braking duty gives the expected compare value, 20 kHz period |
| [test_wheel_speed.c](tests/test_wheel_speed.c) | `common/wheel_speed.c` | M/T RPM within 1 RPM from 37 to 1000 RPM at 10 ms reads, never below 100 RPM for a wheel at 101–1000 RPM, stop seen below 100 RPM 31 ms after the last edge and 0 after the stall timeout, first edge only sets the reference, 1 ms glitch filter, edge exactly at read time, 32-bit counter wrap, saturation |
| [test_abs_sim.c](tests/test_abs_sim.c) | `common/wheel_speed.c` + `abs_logic.c` | Closed-loop wheel simulation (see "Design choices"): lock detected within 40 ms and sooner than the 50 ms window, no lock-decision flips at 110 RPM |
| [test_flash_uart.py](tests/test_flash_uart.py) | `flash_uart.py` | Image lookup in `build/<node>`, flash address from `.config` (`CONFIG_FLASH_BASE_ADDRESS + CONFIG_FLASH_LOAD_OFFSET`), default when `.config` is missing, UART bootloader command (`br=38400 p=even`) in dry-run |

### Zephyr code in QEMU

The Zephyr libraries and drivers run unmodified on QEMU's Cortex-M3 (`qemu_cortex_m3`, the same core as the STM32F103). Software devices stand in for the peripherals:

```bash
bash tests/run_qemu_tests.sh   # builds both suites, runs them in qemu-system-arm, exit 0 = all passed
```

| Suite | Device under test | Stand-in | Verified scenarios |
| :--- | :--- | :--- | :--- |
| [tests/zephyr/ecu_can](tests/zephyr/ecu_can/src/main.c) | `lib/ecu_can` | `zephyr,can-loopback` | Init / double init, subscribe after start rejected, EPS frame delivered to its handler, wrong DLC dropped and counted, unsubscribed ID filtered, RX timeout, TX counters and error-active state, send argument checks (7 tests) |
| [tests/zephyr/drivers](tests/zephyr/drivers/src/main.c) | `sang,wheel-encoder`, `sang,hbridge-motor` | `zephyr,gpio-emul`, `zephyr,fake-pwm` (FFF) | 300 RPM from edges 10 ms apart (±3 RPM), 1 ms chatter rejected, a locking wheel below 100 RPM 31 ms after its last edge and 0 after the stall timeout, unsupported channels; H-bridge low side released before the other side is driven, exact 20 kHz compare values (3600 / 1800 cycles), coast / brake, invalid direction, PWM error leaves the motor coasting (7 tests) |

Requirements: QEMU for Windows from [qemu.weilnetz.de](https://qemu.weilnetz.de/w64/), with `qemu-system-arm` on `PATH` or in `QEMU_BIN_PATH`, plus the Zephyr build environment.

`qemu_cortex_m3` has a 10 ms kernel tick, so a test that needs exact timing uses `k_busy_wait()`. `k_msleep(10)` can last 20 ms there.
