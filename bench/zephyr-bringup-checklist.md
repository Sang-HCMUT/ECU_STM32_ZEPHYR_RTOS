# Zephyr Bring-up Checklist (3 boards)

Procedure for the first hardware run of the Zephyr firmware (`apps/eps`, `apps/abs`, `apps/airbag`). Each step has a pass criterion. Record the results in a new `bench/<date>/README.md`.

Already verified without a board, before this run:

| Check | Command | Result before this run |
| :--- | :--- | :--- |
| Logic and simulation | `bash tests/run_tests.sh` | all host tests pass |
| `ecu_can`, encoder and H-bridge drivers on a Cortex-M3 | `bash tests/run_qemu_tests.sh` | 14 ztests pass |
| Images build without warnings | `.\tools\zephyr_build_all.ps1` | ABS 39.7 KB, EPS 44.0 KB, Airbag 41.9 KB |

Not covered there: the STM32 peripherals (bxCAN, ADC + DMA, I2C v1, TIM PWM, EXTI, IWDG) and the complete applications. This checklist covers them.

## 0. Preparation

```powershell
.\tools\zephyr_build_all.ps1          # build\abs, build\eps, build\airbag
.\tools\zephyr_build_all.ps1 -Debug   # build\*_debug: thread analyzer, for section 5
```

Physical layer first:
- USB-UART **TX → PA10, RX → PA9**, common GND.
- BOOT0 = 1 and a reset before **every** flashing attempt: the bootloader locks its baud rate on the first `0x7F`.
- CAN: one SN65HVD230 per node, 120 Ω at both ends of the bus, CANH/CANL not swapped.

Flash one board at a time, then set BOOT0 = 0 and reset it:

```powershell
python flash_uart.py --node EPS    --port COMx --monitor
python flash_uart.py --node ABS    --port COMx --monitor
python flash_uart.py --node Airbag --port COMx --monitor
```

Optional board check: `apps/bringup` blinks PC13, runs a bxCAN loopback self-test and prints `TEC`/`REC` every 5 s.

## 1. Each board alone (CAN bus not connected)

| # | Node | Action | Pass criterion |
| :-- | :--- | :--- | :--- |
| 1.1 | all | Reset | Boot banner, then `<Node> ECU (0x...) on ecu_f103/stm32f103x8`. No `<err>` line. The board does not reset by itself (task watchdog) |
| 1.2 | EPS | Turn the steering potentiometer end to end | `Steer=` goes 0 → 4095, smoothly. The servo follows without jitter at rest |
| 1.3 | EPS | Hold the potentiometers still for 10 s | `Steer=` spread at rest ≤ ±2 counts (8× averaging). Note the value |
| 1.4 | EPS | Brake potentiometer 0 → max | `Brake=` 0 → 100 % |
| 1.5 | EPS | No input for > 3 s | `ENTER SLEEP MODE - Servo PWM Stopped`, the servo goes limp. Moving the brake potentiometer gives `WAKE UP` |
| 1.6 | ABS | Reset without EPS on the bus | `EPS: LOST`, motors stay off |
| 1.7 | ABS | Turn each wheel by hand | `RPM_L` / `RPM_R` change smoothly, with no 30 / 60 RPM steps (M/T method). 0 within about 1 s after stopping |
| 1.8 | Airbag | Board flat, at rest | `[BOOT] MPU6050 ready`, `A=(≈0.00,≈0.00,≈1.00)g`, `MPU=1 I2CERR=0` |
| 1.9 | Airbag | Unplug the MPU6050 for 2 s, then plug it back in | `[I2C] MPU6050 recovery #n: FAILED` every 500 ms, then `OK`. Readings come back without a reset |
| 1.10 | Airbag | Power the board with the MPU6050 unplugged, plug it in later | `NOT ready, retrying every 500 ms`, then recovery `OK` |
| 1.11 | all | Run for 2 min | `OVR=0` in every status line (no control step overran) |

## 2. CAN network (3 boards on the bus)

Capture the whole session from the Airbag USART1: `python tools/can_logger.py --port COMx`.

| # | Action | Pass criterion |
| :-- | :--- | :--- |
| 2.1 | Power all three | Airbag line: `EPS=OK ABS=OK`, `TEC=0 REC=0 ST=0` (`ST` is now the Zephyr `can_state`: 0 = error-active) |
| 2.2 | Let the EPS throttle profile run | ABS motors follow throttle with the soft start, and `RPM=` in the Airbag line follows. Both wheels turn forward: the encoders do not sense direction, so a wheel turning backwards still shows a normal RPM. Fix it by swapping that motor's two wires on the L9110S terminal |
| 2.3 | Brake > 30 %, then block one wheel by hand | ABS log `ABS: 1`. The blocked wheel is released 50 ms of every 100 ms. A free-running wheel above 100 RPM is **not** released (no lock-decision flicker) |
| 2.4 | Unplug EPS from the bus | ABS: `[FAILSAFE] no valid 0x100 for 1200 ms`, motors off. Airbag: `EPS=LOST`. Plug it back in: `[RECOVERY]` |
| 2.5 | Tap the Airbag board with a finger / light knock | No crash: the 44 Hz on-chip low-pass filter removes short spikes |
| 2.6 | Real impact (drop test rig) | `[BUZZER] CRASH DETECTED!`, buzzer on for 5 s. EPS: `Ga=0% Phanh=100%`, servo released. ABS: `[EMERGENCY] Airbag crash: motor cut!` |
| 2.7 | Reset the Airbag after a crash | SAFE frame at boot: EPS and ABS resume at once |
| 2.8 | Disconnect the Airbag from the bus for 60 s | Its TEC rises to 128 (error-passive) and stays there, then drops to 0 after reconnecting. `bus_off` stays 0 |

## 3. Tuning decisions (need the hardware)

| Setting | Where | How to decide |
| :--- | :--- | :--- |
| Motor PWM frequency | `ABS_PWM_PERIOD` in `apps/abs/boards/ecu_f103.overlay` | The ABS uses an **L9110S** module. Start at 20 kHz. After 5 min at 50 % duty, touch both L9110S chips, then lower the throttle until the wheels stop: note the lowest duty that still turns them. If the chips run hot or the motors need much more duty than at a lower rate, try `PWM_HZ(10000)`, then `PWM_HZ(4000)`, and keep the highest rate that passes |
| Crash threshold vs. low-pass filter | `CONFIG_AIRBAG_MPU_DLPF_CFG` (3 = 44 Hz), threshold 5 g in `common/airbag_logic.h` | Item 2.5 must not trigger, item 2.6 must. If 2.6 is missed, try `DLPF_CFG=2` (94 Hz) before lowering the threshold |
| Encoder glitch filter | `min-edge-interval-us` in the ABS overlay | Keep it below the shortest real pulse period. At the top motor speed, check that the RPM does not saturate |
| ADC averaging | `CONFIG_EPS_ADC_OVERSAMPLING` | If item 1.3 is still noisy, increase it (max 16) |

To build one variant with a changed option:
`west build -b ecu_f103 -d ecu_stm32/build/airbag ecu_stm32/apps/airbag -- "-DCONFIG_AIRBAG_MPU_DLPF_CFG=2"`

## 4. Timing

| Measurement | How | Expected |
| :--- | :--- | :--- |
| Control loop period | Logic analyser on a spare GPIO toggled each step, or `OVR=` in the logs | 10 ms (ABS, EPS), 5 ms (Airbag), `OVR=0` |
| Motor PWM | Scope on PB0 (TIM3_CH3) | 20 kHz (50 µs), duty follows throttle |
| Servo pulse | Scope on PA6 | 50 Hz, 1.0 to 2.0 ms |
| Crash → motor cut | Scope: MPU6050 tap trigger on one channel, PB0 on the other | A few ms: one CAN frame plus the RX thread. No control period is added, because the motors are cut in the CAN handler |

## 5. Stack sizes (debug builds)

Flash `build\*_debug` (thread analyzer: every 10 s it prints the peak use of each thread and of the ISR stack). Run sections 1 and 2 on it, including a crash and an MPU6050 recovery, then read the highest values:

| Thread | Kconfig | Size now | Peak measured | New size (peak + 25 %, rounded up to 64 B) |
| :--- | :--- | ---: | ---: | ---: |
| ABS control | `CONFIG_ABS_CTRL_STACK_SIZE` | 1024 | | |
| EPS control | `CONFIG_EPS_CTRL_STACK_SIZE` | 1024 | | |
| Airbag control | `CONFIG_AIRBAG_CTRL_STACK_SIZE` | 1280 | | |
| `ecu_can_rx` (each node) | `CONFIG_ECU_CAN_RX_STACK_SIZE` | 768 | | |
| `sysworkq` (ABS: EPS timeout) | `CONFIG_SYSTEM_WORKQUEUE_STACK_SIZE` | 1024 | | |
| `logging` | `CONFIG_LOG_PROCESS_THREAD_STACK_SIZE` | 768 | | |
| `main` (returns after start-up) | `CONFIG_MAIN_STACK_SIZE` | 1024 | | |
| ISR stack | `CONFIG_ISR_STACK_SIZE` | 2048 | | |

Then set the new sizes in `apps/common/ecu_app.conf` (shared) or in the node's `prj.conf`, rebuild, and rerun section 2 on the release builds.

## 6. Result summary (fill in)

| Section | ABS | EPS | Airbag | Notes |
| :--- | :---: | :---: | :---: | :--- |
| 1. Single board | | | | |
| 2. Network | | | | |
| 3. Tuning chosen | | | | |
| 4. Timing | | | | |
| 5. Stacks | | | | |
