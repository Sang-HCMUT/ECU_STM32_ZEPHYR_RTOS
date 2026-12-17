# Tutorial: ECU STM32 Zephyr RTOS — Từ A đến Z

> Tài liệu này giải thích kiến trúc dự án, cách build, và quy trình phát triển
> cho người đã có nền tảng C/embedded nhưng chưa quen Zephyr RTOS.

---

## Mục lục

1. [Tổng quan hệ thống](#1-tổng-quan-hệ-thống)
2. [Cấu trúc workspace](#2-cấu-trúc-workspace)
3. [Zephyr tách phần cứng khỏi phần mềm](#3-zephyr-tách-phần-cứng-khỏi-phần-mềm)
4. [Kiến trúc 5 lớp](#4-kiến-trúc-5-lớp)
5. [Luồng build từ lệnh đến binary](#5-luồng-build-từ-lệnh-đến-binary)
6. [Data flow trong runtime](#6-data-flow-trong-runtime)
7. [Quy trình phát triển từ A đến Z](#7-quy-trình-phát-triển-từ-a-đến-z)
8. [Build và test](#8-build-và-test)
9. [Flash lên board](#9-flash-lên-board)
10. [Debug và monitor](#10-debug-và-monitor)

---

## 1. Tổng quan hệ thống

Dự án mô phỏng 3 ECU node trong xe ô tô, giao tiếp qua CAN bus 500 kbps:

```
┌─────────────┐    CAN 500kbps    ┌─────────────┐    CAN 500kbps    ┌─────────────┐
│  ABS ECU    │ ◄────────────────► │ Airbag ECU  │ ◄────────────────► │  EPS ECU    │
│  0x102      │                   │  0x010      │                   │  0x100      │
│             │                   │             │                   │             │
│ H-bridge    │                   │ MPU6050     │                   │ ADC servo   │
│ 2 encoders  │                   │ buzzer      │                   │ steering    │
└─────────────┘                   └─────────────┘                   └─────────────┘
     STM32F103C8                      STM32F103C8                      STM32F103C8
     "Blue Pill"                      "Blue Pill"                      "Blue Pill"
```

**Fail-safe chain**: Airbag gửi `0x010=CRASH` → ABS và EPS cắt toàn bộ output ngay lập tức (atomic, không đợi chu kỳ tiếp theo). ABS cũng tự cắt nếu không nhận được `0x100` từ EPS quá 1200ms.

**CAN bus matrix** (từ `common/can_matrix.h` — đây là nguồn sự thật duy nhất):

| ID | Node | DLC | Period | Payload |
|----|------|-----|--------|---------|
| `0x010` | Airbag TX | 1 | 500ms safe / 100ms crash | `[0]` 0=SAFE 1=CRASH |
| `0x100` | EPS TX | 3 | 50ms active / 500ms idle | `[0]` throttle% `[1]` brake% `[2]` steering 0–255 |
| `0x102` | ABS TX | 3 | 50ms | `[0:1]` RPM big-endian `[2]` abs_active |

ID thấp hơn = ưu tiên CAN cao hơn. `0x010` (Airbag) thắng bus khi xảy ra collision.

---

## 2. Cấu trúc workspace

### West T2 topology

```
ecu-ws/                        ← workspace root (chạy mọi lệnh west từ đây)
├── ecu_stm32/                 ← manifest repo (toàn bộ code của bạn)
│   ├── west.yml               ← khai báo dependency Zephyr + HAL
│   ├── zephyr/module.yml      ← đăng ký repo này là Zephyr module
│   ├── zephyr/Kconfig         ← khai báo config symbols cho module
│   ├── zephyr/CMakeLists.txt  ← CMake entry cho module
│   │
│   ├── boards/sang/ecu_f103/  ← board definition (HWMv2)
│   ├── dts/bindings/          ← custom DT compatible strings
│   │
│   ├── apps/                  ← một app = một firmware image
│   │   ├── abs/               ← ABS ECU firmware
│   │   ├── eps/               ← EPS ECU firmware
│   │   ├── airbag/            ← Airbag ECU firmware
│   │   ├── bringup/           ← board bringup (LED + CAN loopback)
│   │   └── common/            ← config dùng chung cho mọi app
│   │
│   ├── common/                ← thuật toán điều khiển (plain C, không Zephyr)
│   ├── drivers/               ← custom Zephyr drivers
│   ├── lib/ecu_can/           ← CAN wrapper library
│   ├── include/ecu/           ← public header cho driver/lib API
│   └── tests/                 ← host tests + QEMU tests
│
└── deps/                      ← west tải về, không chỉnh sửa
    ├── zephyr/                ← Zephyr RTOS kernel v4.5.0
    ├── hal_stm32/             ← ST HAL + LL drivers
    └── cmsis/                 ← ARM CMSIS headers
```

### west.yml giải thích

```yaml
manifest:
  projects:
    - name: zephyr
      revision: v4.5.0
      import:
        path-prefix: deps       # đặt vào deps/zephyr thay vì thư mục gốc
        name-allowlist:
          - cmsis
          - hal_stm32           # chỉ kéo HAL cần cho STM32, bỏ qua 50+ HAL khác
```

### module.yml giải thích

```yaml
settings:
  board_root: .    # Zephyr tìm board ở boards/sang/ecu_f103/ của repo này
  dts_root: .      # Zephyr tìm DT bindings ở dts/bindings/ của repo này
```

Nếu thiếu `module.yml`: Zephyr không biết `ecu_f103` board tồn tại, không hiểu
`sang,wheel-encoder` trong overlay là gì.

---

## 3. Zephyr tách phần cứng khỏi phần mềm

Zephyr dùng 3 cơ chế song song để tách hardware khỏi software logic.

### Cơ chế A: Device Tree — phần cứng là data, không phải code

Device Tree (DTS) là ngôn ngữ riêng mô tả phần cứng. Driver và app không hardcode
địa chỉ GPIO hay tốc độ I2C — tất cả đọc từ DTS lúc compile.

**Luồng DTS:**
```
boards/sang/ecu_f103/ecu_f103.dts       ← mô tả board vật lý (clock, USART, CAN, IWDG)
        +
apps/abs/boards/ecu_f103.overlay        ← thêm peripheral cho app ABS
        ↓ DTS compiler (lúc west build)
        devicetree.h (generated)         ← macro C cho driver và app dùng
```

Ví dụ — DTS khai báo encoder, không phải code C:
```dts
/* apps/abs/boards/ecu_f103.overlay */
/ {
    encoder_left: encoder-left {
        compatible = "sang,wheel-encoder";   /* driver nào xử lý node này */
        gpios = <&gpioa 4 GPIO_ACTIVE_HIGH>; /* PA4, driver không cần biết */
        pulses-per-revolution = <20>;
    };
};
```

Driver `wheel_encoder.c` không có `PA4` trong code. Nó gọi:
```c
gpio_pin_configure_dt(&config->gpio, GPIO_INPUT);  /* gpio lấy từ DTS */
```

Thay board khác (PA5 thay vì PA4) → chỉ sửa overlay, driver không đổi.

**Overlay layering**: mỗi app có overlay riêng. ABS dùng TIM3 cho PWM 20kHz;
EPS dùng TIM3 cho servo 1MHz. Chúng là firmware riêng biệt nên không conflict —
mỗi image chỉ nạp overlay của nó.

### Cơ chế B: Kconfig — tính năng bật/tắt tại compile time

```
apps/common/ecu_app.conf   → CONFIG_CAN=y, CONFIG_ECU_CAN=y, CONFIG_LOG=y
apps/abs/prj.conf          → CONFIG_SENSOR=y, CONFIG_PWM=y, CONFIG_GPIO=y
```

ABS không có `CONFIG_I2C=y` → toàn bộ I2C driver bị loại khỏi ABS binary.
Airbag không có `CONFIG_SENSOR=y` → wheel encoder driver không compile vào Airbag.
Mỗi node chỉ mang đúng code nó cần, giúp tiết kiệm Flash tối đa trên 64KB.

**Kconfig layering:**
```
apps/common/ecu_app.conf      ← load TRƯỚC (CMakeLists.txt set CONF_FILE)
apps/<node>/prj.conf          ← load SAU, thắng khi conflict
apps/common/Kconfig.ecu_app   ← template sourced bởi apps/<node>/Kconfig
zephyr/Kconfig                ← module root: ECU_COMMON, ECU_CAN, WHEEL_ENCODER, HBRIDGE
```

### Cơ chế C: Driver model — `compatible` string là "hợp đồng"

```
dts/bindings/sensor/sang,wheel-encoder.yaml  ← định nghĩa interface (hợp đồng)
        ↓
drivers/sensor/wheel_encoder/wheel_encoder.c ← implement hợp đồng (sensor_driver_api)
        ↓ SENSOR_DEVICE_DT_INST_DEFINE(...)
apps/abs/src/main.c                          ← gọi sensor_sample_fetch() / sensor_channel_get()
```

App không gọi `wheel_encoder_read()` trực tiếp. Nó gọi Zephyr sensor API chuẩn —
Zephyr dispatch tới driver đúng qua vtable lúc runtime. Đổi sang encoder loại khác:
viết driver mới với cùng `compatible = "sang,wheel-encoder"`, app không đổi một dòng.

---

## 4. Kiến trúc 5 lớp

```
┌─────────────────────────────────────────────────────────────────────┐
│ LAYER 1 — HARDWARE DESCRIPTION (Device Tree)                        │
│   boards/sang/ecu_f103/ecu_f103.dts     clock, USART1, CAN1, IWDG  │
│   apps/<node>/boards/ecu_f103.overlay   per-app peripherals         │
│   dts/bindings/  custom compatible strings                          │
│                                                                     │
│   Chỉnh khi: đổi board, thêm/bớt peripheral, đổi pin               │
├─────────────────────────────────────────────────────────────────────┤
│ LAYER 2 — DRIVERS (Zephyr driver model, tái sử dụng được)           │
│   drivers/sensor/wheel_encoder/wheel_encoder.c                      │
│     GPIO ISR → edge timestamps → M/T RPM, 1ms glitch filter         │
│   drivers/motor/hbridge/hbridge.c                                   │
│     Two PWM channels, never both high                               │
│   apps/airbag/src/mpu6050.c  (NOT trong drivers/ — xem lý do §4.1) │
│                                                                     │
│   Chỉnh khi: đổi cách đọc sensor, thêm peripheral driver mới       │
├─────────────────────────────────────────────────────────────────────┤
│ LAYER 3 — ZEPHYR SERVICES (OS primitives + CAN wrapper)             │
│   lib/ecu_can/ecu_can.c                                             │
│     ecu_can_init / ecu_can_subscribe / ecu_can_send                 │
│     ISR → k_msgq → RX thread → DLC check → handler                 │
│   include/ecu/ecu_can.h      public API                             │
│                                                                     │
│   Chỉnh khi: đổi cách xử lý CAN bus, thêm CAN statistics           │
├─────────────────────────────────────────────────────────────────────┤
│ LAYER 4 — PURE LOGIC (plain C, không Zephyr, test được trên PC)     │
│   common/can_matrix.h       CAN IDs, DLCs, encode/decode            │
│   common/abs_logic.c/.h     abs_ctrl_step(state, in, out)           │
│   common/eps_logic.c/.h     servo EMA + deadband + 30µs slew        │
│   common/airbag_logic.c/.h  crash threshold |a|² > (5g)²           │
│   common/airbag_state.c/.h  crash latch, buzzer schedule            │
│   common/wheel_speed.c/.h   M/T RPM calculation                     │
│   common/fixed_rate.h       skip missed steps, no catch-up          │
│   common/drive_math.h       Q8 fixed-point helpers                  │
│                                                                     │
│   Chỉnh khi: đổi thuật toán điều khiển, thêm logic mới             │
│   Luôn thêm host test trong tests/ khi sửa layer này               │
├─────────────────────────────────────────────────────────────────────┤
│ LAYER 5 — GLUE / APPLICATION (một file main.c per node)             │
│   apps/<node>/src/main.c                                            │
│     Đọc HW (layer 2) → struct thuần C → gọi logic (layer 4) → HW   │
│     Thread, watchdog, CAN subscribe, logging                        │
│   apps/<node>/prj.conf      Kconfig                                 │
│   apps/<node>/Kconfig        node tunables                          │
│                                                                     │
│   Chỉnh khi: đổi luồng chạy, thêm thread, đổi timing               │
└─────────────────────────────────────────────────────────────────────┘
```

### 4.1 Tại sao MPU6050 không ở `drivers/`?

MPU6050 trong dự án này có workaround 3 bước cho STM32F1 I2C errata (stuck BUSY):
1. `i2c_recover_bus()` — Zephyr standard
2. `reset_line_toggle_dt()` — toggle RCC reset line đặc thù STM32F1
3. `mpu6050_init()` — re-init sau reset

Bước 2 chỉ có trên STM32F1 và không tái sử dụng cho board khác. Nếu đặt vào
`drivers/`, driver sẽ mang STM32F1-specific code vào một API tưởng chừng generic.
Thêm nữa, chỉ Airbag node dùng MPU6050 — không có lý do để share.
→ Đặt tại `apps/airbag/src/mpu6050.c` là quyết định đúng.

### 4.2 Quy tắc "thêm code vào layer nào"

| Muốn thêm | Đặt vào |
|-----------|---------|
| Thuật toán điều khiển mới | `common/` + test trong `tests/` |
| Driver peripheral tái sử dụng | `drivers/` (implement Zephyr API) |
| Helper I2C/SPI chỉ 1 node dùng | `apps/<node>/src/` |
| CAN ID hoặc payload mới | `common/can_matrix.h` trước |
| Peripheral mới cho 1 node | `apps/<node>/boards/ecu_f103.overlay` |
| Config chung mọi node | `apps/common/ecu_app.conf` hoặc `Kconfig.ecu_app` |
| Config riêng 1 node | `apps/<node>/prj.conf` hoặc `Kconfig` |

---

## 5. Luồng build từ lệnh đến binary

```
west build -b ecu_f103 -d ecu_stm32/build/abs ecu_stm32/apps/abs
     │
     ├─① west đọc west.yml
     │       → biết Zephyr ở deps/zephyr/
     │       → biết ecu_stm32 là module (zephyr/module.yml)
     │
     ├─② CMake configure
     │       apps/abs/CMakeLists.txt
     │           CONF_FILE = [ecu_app.conf, prj.conf]   ← shared first
     │           find_package(Zephyr)                   ← loads Zephyr build system
     │           target_sources(app PRIVATE src/main.c)
     │
     ├─③ Kconfig pass → .config → autoconf.h
     │       ecu_app.conf: CAN=y, ECU_CAN=y, LOG=y, CBPRINTF_NANO=y
     │       prj.conf:     SENSOR=y, PWM=y, GPIO=y, ECU_CAN_MAX_SUBSCRIPTIONS=2
     │       zephyr/Kconfig → pulls in lib/ecu_can/Kconfig, drivers/*/Kconfig
     │       → quyết định file nào được compile
     │
     ├─④ DTS pass → devicetree.h
     │       boards/sang/ecu_f103/ecu_f103.dts     (base)
     │     + apps/abs/boards/ecu_f103.overlay       (ABS-specific)
     │       → merge → devicetree.h (GPIO addresses, timer configs, ...)
     │
     └─⑤ Compile + Link
             apps/abs/src/main.c
             lib/ecu_can/ecu_can.c          (CONFIG_ECU_CAN=y)
             drivers/sensor/wheel_encoder/  (CONFIG_SENSOR=y)
             drivers/motor/hbridge/         (CONFIG_HBRIDGE=y)
             common/*.c                     (CONFIG_ECU_COMMON=y)
             zephyr kernel, STM32 HAL, CMSIS
             → zephyr.elf → zephyr.hex / zephyr.bin
```

**Output quan trọng cần nhìn:**
```
Memory region    Used Size  Region Size  %age Used
         FLASH:   39744 B        64 KB     60.64%  ← > 90% thì dừng lại
           RAM:   10560 B        20 KB     51.56%  ← > 85% thì coi chừng stack overflow
```

---

## 6. Data flow trong runtime

### Thread model

| Thread | Node | Period | Priority | Stack | WDT |
|--------|------|--------|----------|-------|-----|
| ecu_can RX | tất cả | event-driven | 2 | 768 B | — |
| control | ABS | 10 ms | 5 | 1024 B | 200 ms |
| control | EPS | 10 ms | 5 | 1024 B | 200 ms |
| control | Airbag | 5 ms | 4 | 1280 B | 300 ms |

Priority thấp hơn số = ưu tiên cao hơn. CAN RX (priority 2) luôn preempt control thread (priority 5).

### Vòng điều khiển ABS 10ms (ví dụ điển hình)

```
[CAN bus]
    ↓ bxCAN hardware nhận frame
    ↓ ISR (ecu_can, priority cao nhất)
      k_msgq_put(&rx_msgq, &frame)        ← ISR kết thúc ngay, không xử lý ở đây

    ↓ ecu_can RX thread (priority 2, unblock khỏi k_msgq_get)
      DLC check → nếu sai DLC: bỏ frame
      on_eps(id, data, dlc, NULL)         ← callback đăng ký từ main.c
        atomic_set(&ext_throttle, data[0])
        atomic_set(&ext_brake, data[1])
        atomic_set(&ext_steering, data[2])

[10ms timer / K_TIMEOUT_ABS_MS]
    ↓ control thread (priority 5) thức dậy
      throttle = atomic_get(&ext_throttle)   ← không cần mutex vì atomic
      brake    = atomic_get(&ext_brake)

      sensor_sample_fetch(encoder_left)      ← gọi Zephyr sensor API
        ↓ wheel_encoder driver
          k_spinlock_lock(&data->lock)       ← lock ISR + thread
          tính RPM từ edge timestamps         ← M/T method: 23ms detect time
          k_spinlock_unlock(&data->lock)

      abs_ctrl_step(&state, &in, &out)       ← Layer 4, plain C, không Zephyr
        Q8 soft-start ramp
        ABS stutter logic (50ms on / 100ms off)
        fail-safe: cut nếu ext_crash=1

      hbridge_drive(motor_left, dir, out.duty_q8 >> 8)
      ecu_can_send(CAN_ID_ABS, &payload, CAN_DLC_ABS)
      task_wdt_feed(wdt_channel)             ← feed watchdog mỗi vòng

      overruns += fixed_rate_next(...)       ← bỏ missed steps, không catch-up
      k_sleep(K_TIMEOUT_ABS_MS(next))
```

### Tại sao dùng `atomic_t` thay vì mutex giữa CAN RX và control thread?

Nếu dùng mutex:
- CAN RX (priority cao) vào mutex → control thread (priority thấp) đang giữ mutex → priority inversion
- Control thread bị block → period 10ms bị jitter → ABS timing không chính xác

`atomic_set/get` là một CPU instruction, không có lock → không bao giờ block.
Nhược điểm: không đảm bảo atomicity cho struct lớn hơn 1 word —
nhưng mỗi trường (throttle, brake, rpm) đều là `uint8_t` / `uint16_t` → phù hợp.

### Tại sao dùng `K_TIMEOUT_ABS_MS` thay vì `k_msleep`?

```c
/* k_msleep — drift theo thời gian */
while (1) {
    do_work();      /* tốn 2ms */
    k_msleep(10);   /* ngủ 10ms nữa → thực tế period = 12ms */
}

/* K_TIMEOUT_ABS_MS — không drift */
int64_t next = k_uptime_get();
while (1) {
    next += 10;
    do_work();
    k_sleep(K_TIMEOUT_ABS_MS(next));  /* thức dậy đúng lúc next, không tích lũy drift */
}
```

Với control loop 10ms trên 1 giờ: `k_msleep` có thể drift vài giây,
`K_TIMEOUT_ABS_MS` chính xác trong phạm vi jitter của scheduler (~10–50µs).

---

## 7. Quy trình phát triển từ A đến Z

### Giai đoạn 1: Board Bringup

Mục tiêu: xác nhận board hoạt động trước khi viết bất kỳ logic nào.

```
apps/bringup/src/main.c
    - Blink LED PC13 mỗi 500ms
    - CAN loopback self-test (CAN_MODE_LOOPBACK): gửi frame → nhận lại
    - Nếu LED blink và log "CAN loopback OK" → board sống
```

Chạy bringup trước khi làm bất cứ thứ gì khác. Nếu bringup fail → vấn đề hardware,
không phải software logic.

```bash
west build -p always -b ecu_f103 -d ecu_stm32/build/bringup ecu_stm32/apps/bringup
python ecu_stm32/flash_uart.py --node bringup --monitor
```

### Giai đoạn 2: Thiết kế phần cứng (Device Tree + Kconfig)

Trước khi viết code C, khai báo phần cứng trong DTS overlay:

1. **Thêm peripheral vào overlay**: `apps/<node>/boards/ecu_f103.overlay`
2. **Viết DT binding nếu dùng custom driver**: `dts/bindings/<category>/<vendor>,<name>.yaml`
3. **Bật Kconfig cho peripheral**: `apps/<node>/prj.conf`

Quy tắc: nếu DTS đúng thì driver tự biết địa chỉ GPIO, timer, clock. Code không cần hardcode.

### Giai đoạn 3: Viết driver (nếu cần)

Chỉ viết driver mới khi Zephyr không có driver sẵn cho hardware của bạn.

Cấu trúc driver Zephyr:
```c
/* drivers/sensor/wheel_encoder/wheel_encoder.c */

/* 1. Struct config (compile-time, từ DTS) */
struct wheel_encoder_config {
    struct gpio_dt_spec gpio;
    uint16_t pulses_per_rev;
    uint32_t min_edge_us;
};

/* 2. Struct data (runtime state) */
struct wheel_encoder_data {
    struct k_spinlock lock;
    uint32_t edge_count;
    uint64_t last_edge_cycles;
};

/* 3. Implement vtable */
static const struct sensor_driver_api wheel_encoder_api = {
    .sample_fetch = wheel_encoder_sample_fetch,
    .channel_get  = wheel_encoder_channel_get,
};

/* 4. Register per DTS instance */
#define WHEEL_ENCODER_DEFINE(inst)                              \
    static struct wheel_encoder_data data_##inst;               \
    static const struct wheel_encoder_config cfg_##inst = {     \
        .gpio = GPIO_DT_SPEC_INST_GET(inst, gpios),             \
        .pulses_per_rev = DT_INST_PROP(inst, pulses_per_revolution), \
    };                                                          \
    SENSOR_DEVICE_DT_INST_DEFINE(inst, wheel_encoder_init,      \
        NULL, &data_##inst, &cfg_##inst, ...);

DT_INST_FOREACH_STATUS_OKAY(WHEEL_ENCODER_DEFINE)
```

Macro `DT_INST_FOREACH_STATUS_OKAY` tự generate code cho mỗi node `sang,wheel-encoder`
trong DTS có `status = "okay"`. Hai encoder trái/phải → macro chạy 2 lần → 2 device instance.

### Giai đoạn 4: Viết logic điều khiển (Layer 4)

Viết thuật toán trong `common/` như plain C, **không include bất kỳ Zephyr header nào**:

```c
/* common/abs_logic.h */
typedef struct { int16_t rpm_l; int16_t rpm_r; uint8_t brake; } abs_input_t;
typedef struct { uint8_t duty_q8; uint8_t stutter; }           abs_output_t;
typedef struct { uint16_t ramp_q8; bool locked; }              abs_state_t;

void abs_ctrl_step(abs_state_t *st, const abs_input_t *in, abs_output_t *out);
```

Viết test host ngay sau khi viết logic:
```bash
gcc -std=c11 -Icommon tests/test_abs_sim.c common/abs_logic.c -o test_abs && ./test_abs
```

Test trên PC nhanh hơn 20 lần so với flash-and-check trên board.

### Giai đoạn 5: Viết glue code (Layer 5 — main.c)

`main.c` chỉ làm một việc: nối layer 2, 3, 4 lại với nhau.

```c
/* Pattern chuẩn của mỗi control thread */
static void control_thread(void *p1, void *p2, void *p3) {
    abs_state_t  state = {0};
    int64_t      next  = k_uptime_get();
    int          wdt   = task_wdt_add(CONFIG_ABS_WDT_TIMEOUT_MS, NULL, NULL);

    while (true) {
        /* 1. Đọc HW → struct thuần C */
        abs_input_t in = {
            .rpm_l = (int16_t)sensor_... ,    /* Layer 2 */
            .brake = (uint8_t)atomic_get(&ext_brake),  /* Layer 3 data */
        };

        /* 2. Chạy logic */
        abs_output_t out;
        abs_ctrl_step(&state, &in, &out);     /* Layer 4 */

        /* 3. Ghi HW */
        hbridge_drive(motor, dir, out.duty_q8 >> 8);  /* Layer 2 */
        ecu_can_send(CAN_ID_ABS, &payload, 3);         /* Layer 3 */

        /* 4. Housekeeping */
        task_wdt_feed(wdt);
        next += CONFIG_ABS_CTRL_PERIOD_MS;
        k_sleep(K_TIMEOUT_ABS_MS(next));
    }
}
```

### Giai đoạn 6: Test

**Host tests** (không cần board, chạy trong giây):
```bash
bash ecu_stm32/tests/run_tests.sh
# test_common, test_abs_sim, test_wheel_speed, test_airbag_state, ...
```

**QEMU tests** (cần qemu-system-arm, test Zephyr driver/lib):
```bash
bash ecu_stm32/tests/run_qemu_tests.sh
# test ecu_can (subscribe, DLC check, timeout), test drivers (encoder, hbridge)
```

QEMU dùng `icount` mode để simulate deterministic timing — test timeout 1200ms
chạy trong vài giây thực tế, không phải đợi 1200ms.

**Thứ tự test:**
```
host tests → QEMU tests → build check (size) → flash → test trên board thật
```

### Giai đoạn 7: Flash và verify

```bash
# BOOT0 = 1, nhấn RESET, rồi:
python ecu_stm32/flash_uart.py --node ABS --port COM4 --monitor

# Sau khi flash: BOOT0 = 0, nhấn RESET
# Log kỳ vọng:
# [00:00:00.010] INF: ABS ECU (0x102) on ecu_f103/stm32f103x8
# [00:00:00.500] INF: RPM_L=0 RPM_R=0 Throttle=0 Brake=0 ABS=0 EPS=LOST
```

`EPS=LOST` là bình thường khi chạy ABS đơn lẻ — chưa có EPS node gửi `0x100`.

---

## 8. Build và test

### Setup môi trường

```powershell
# Windows — set vĩnh viễn (chạy 1 lần):
[Environment]::SetEnvironmentVariable("ZEPHYR_SDK_INSTALL_DIR", "C:\Users\hoang\zephyr-sdk-1.0.1", "User")
# Mở PowerShell mới để pick up biến
```

```bash
# Git Bash — source thủ công nếu cần:
source /c/Users/hoang/.bashrc
```

### Build incremental vs pristine

```bash
# Incremental — dùng khi chỉ sửa .c / .h (nhanh, tái dùng CMake cache)
west build -b ecu_f103 -d ecu_stm32/build/abs ecu_stm32/apps/abs

# Pristine — bắt buộc khi sửa .overlay / prj.conf / Kconfig
west build -p always -b ecu_f103 -d ecu_stm32/build/abs ecu_stm32/apps/abs
```

| Vừa sửa | Dùng |
|---------|------|
| `.c` / `.h` | incremental |
| `.overlay` / `prj.conf` / `Kconfig` | `-p always` |
| `west.yml` hoặc module mới | `west update` → `-p always` |

### Build tất cả 3 node

```bash
# Bash (từ ecu-ws/)
west build -p always -b ecu_f103 -d ecu_stm32/build/abs     ecu_stm32/apps/abs
west build -p always -b ecu_f103 -d ecu_stm32/build/eps     ecu_stm32/apps/eps
west build -p always -b ecu_f103 -d ecu_stm32/build/airbag  ecu_stm32/apps/airbag

# PowerShell (từ ecu_stm32/)
.\tools\zephyr_build_all.ps1
.\tools\zephyr_build_all.ps1 -Debug   # thread analyzer + stacks
```

### Khi build fail

```bash
# Xem 5 dòng lỗi đầu tiên (không phải cuối)
west build ... 2>&1 | grep "error:" | head -5
```

Dòng error đầu tiên là root cause. Các dòng sau thường là cascade.

---

## 9. Flash lên board

### Wiring USB-UART TTL

```
USB-UART TTL      Blue Pill (STM32F103C8)
TX           →    PA10 (USART1_RX)
RX           ←    PA9  (USART1_TX)
GND          →    GND
```

### Quy trình flash

```
1. BOOT0 = 1  (kéo chân BOOT0 lên 3.3V)
2. Nhấn RESET
3. Chạy flash script:
   python ecu_stm32/flash_uart.py --node ABS --port COM4
4. Đợi "Flashed successfully"
5. BOOT0 = 0
6. Nhấn RESET → firmware chạy
```

```bash
# Flash + mở serial monitor luôn
python ecu_stm32/flash_uart.py --node ABS   --port COM4 --monitor
python ecu_stm32/flash_uart.py --node EPS   --port COM4 --monitor
python ecu_stm32/flash_uart.py --node Airbag --port COM4 --monitor

# Chỉ xem log (không flash)
python ecu_stm32/flash_uart.py --monitor-only --port COM4

# Tool tự detect port nếu bỏ --port
python ecu_stm32/flash_uart.py --node ABS
```

### Chỉ cần 1 dây UART để monitor cả 3 node

Cắm UART vào **Airbag node** là đủ theo dõi hệ thống vì Airbag nhận CAN từ ABS và EPS,
log của nó in đủ dữ liệu (mỗi 200ms):

```
[Airbag] A=(+0.01,+0.00,+1.00)g | Ga=45% Phanh=0% Lai=128
         RPM=350 ABS=0 Crash=0 | TEC=0 REC=0 ST=0 | MPU=1 I2CERR=0
         | EPS=OK ABS_NODE=OK OVR=0
```

| Field | Nguồn | Ý nghĩa |
|-------|-------|---------|
| `A=(x,y,z)g` | MPU6050 local | Gia tốc kế |
| `Ga=%` | EPS `0x100[0]` | Throttle |
| `Phanh=%` | EPS `0x100[1]` | Brake |
| `Lai=` | EPS `0x100[2]` | Góc lái 0–255 |
| `RPM=` | ABS `0x102[0:1]` | Tốc độ trung bình |
| `ABS=` | ABS `0x102[2]` | ABS đang can thiệp không |
| `EPS=OK/LOST` | timeout check | Node EPS còn sống không |
| `ABS_NODE=OK/LOST` | timeout check | Node ABS còn sống không |

---

## 10. Debug và monitor

### Debug build (đo stack usage)

```bash
west build -p always -b ecu_f103 -d ecu_stm32/build/abs_debug ecu_stm32/apps/abs \
    -- "-DEXTRA_CONF_FILE=../common/debug.conf"
```

Log thêm mỗi 10s:
```
Thread analyzer:
 abs_ctrl   : STACK: unused 312 / 1024, usage 712 / 1024 (69%)
 ecu_can_rx : STACK: unused 401 / 768,  usage 367 / 768  (47%)
```

Nếu usage > 80% → tăng stack size trong `apps/<node>/Kconfig`.

### Phân tích Flash usage

```bash
west build --target rom_report -d ecu_stm32/build/abs
# Liệt kê symbol theo kích thước — xem thứ gì chiếm flash nhiều nhất
```

### Troubleshoot nhanh

| Triệu chứng | Nguyên nhân | Fix |
|------------|-------------|-----|
| `Zephyr-sdk not found` | Env var chưa set | Set `ZEPHYR_SDK_INSTALL_DIR` hoặc mở terminal mới |
| `source directory does not exist` | Chạy từ sai thư mục | `cd ecu-ws/` trước |
| Flash 0% / build fail | Lỗi code | Đọc dòng `error:` đầu tiên |
| Flash tool "no device" | BOOT0 chưa = 1 hoặc chưa RESET | BOOT0=1 → RESET → thử lại |
| Board không log gì | BOOT0 vẫn = 1 | BOOT0=0 → RESET |
| `EPS=LOST` liên tục | Node EPS chưa chạy | Bình thường khi test đơn lẻ |
| Stack overflow (crash lạ) | Stack nhỏ | Debug build → xem thread analyzer |
| I2C stuck BUSY | STM32F1 errata | `mpu6050_bus_recover()` tự xử lý, nếu không → kiểm tra wiring |
