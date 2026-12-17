# Kế hoạch ôn phỏng vấn Zephyr / Embedded C

**Target:** Job yêu cầu Zephyr RTOS, C, MCU, embedded protocols  
**Background:** 6 tháng Zephyr thực tế (Bonbon Mobility — deployed 200 vehicles) + personal project ECU STM32  
**Codebase tham chiếu:** project này (`ecu_stm32`) — STM32F103C8, 3 node CAN (EPS/ABS/Airbag)

## Phân tích CV — Gap cần lấp + Điểm sẽ bị drill

### Điểm mạnh đã có (không cần học nhiều, chỉ cần trả lời mượt)
- Zephyr DTS overlay/binding, Kconfig, West, out-of-tree HWMv2 board
- CAN 2.0A, ISR→thread dispatch, DLC check, k_work_delayable fail-safe
- DMA ADC oversampling, Q8 fixed-point, QEMU ztest
- Hardware bring-up 200 vehicles thực tế

### Claim trong CV sẽ bị interviewer drill — phải giải thích được con số

| Claim trong CV | Câu hỏi interviewer sẽ hỏi |
|---------------|---------------------------|
| "23 ms wheel lock detection" | Tại sao 23ms? Tính thế nào? So với 83ms window? |
| "spinlock" trong wheel encoder | Spinlock khác mutex thế nào? Dùng khi nào? |
| "QEMU with icount" flaky fix | icount là gì? Tại sao fix được flaky timing test? |
| "out-of-tree HWMv2 board" | HWMv2 khác HWMv1 thế nào? |
| "60-min/30-s wake duty cycle" | Implement thế nào trong Zephyr? Tickless kernel là gì? |
| "task watchdog on IWDG" | 2 lớp watchdog hoạt động thế nào? |
| "per-ID DLC checks and RX timeouts" | Tại sao wrong DLC không refresh timeout? |

### Gap chưa có trong plan cũ (thêm ở cuối)
- **Spinlock** — CV nói rõ "spinlock" nhưng plan chỉ có mutex/atomic
- **HWMv2** — `board.yml` structure, khác HWMv1 thế nào
- **Power management** — tickless kernel, device runtime PM, duty cycle (Tropical Box)
- **BLE GATT** — custom peripheral, service/characteristic model
- **1-Wire protocol** — DS18B20, zephyr,w1-gpio binding
- **QEMU icount** — flaky test fix, instruction counting mode

---

## Tuần 1 — Zephyr Internals

### Ngày 1–2: Build system & Module system

**Đọc theo thứ tự:**
- [ ] `west.yml` — T2 topology, `path-prefix: deps`, `name-allowlist` (tại sao chỉ 3 module)
- [ ] `zephyr/module.yml` — cơ chế Zephyr phát hiện out-of-tree board/DTS/Kconfig
- [ ] `zephyr/CMakeLists.txt` — `zephyr_library()` vs `target_sources(app PRIVATE ...)`
- [ ] `apps/abs/CMakeLists.txt` — `CONF_FILE` 2 file, ai thắng conflict

**Câu hỏi cần trả lời được:**
- Làm sao add một Zephyr module ngoài repo chính?
- Sự khác nhau giữa `zephyr_library()` và `target_sources(app)`?
- Tại sao west dùng T2 topology thay vì đặt app thẳng vào zephyr/samples?

---

### Ngày 3–4: Device Tree

**Đọc theo thứ tự:**
- [ ] `boards/sang/ecu_f103/ecu_f103.dts` — `chosen {}`, clock tree (HSE→PLL→72MHz), `can-transceiver`
- [ ] `apps/abs/boards/ecu_f103.overlay` — tại sao encoder/motor không ở board DTS gốc
- [ ] `dts/bindings/sensor/sang,wheel-encoder.yaml` — binding nối `compatible` với driver
- [ ] `drivers/sensor/wheel_encoder/wheel_encoder.c` — `DEVICE_DT_INST_DEFINE`, `sensor_driver_api` vtable

**Câu hỏi cần trả lời được:**
- DTS overlay khác DTS base thế nào? Khi nào dùng overlay?
- `compatible` string kết nối DTS với driver như thế nào?
- Tại sao ABS và EPS đều dùng TIM3 nhưng không conflict?

---

### Ngày 5–7: RTOS Concepts từ `apps/abs/src/main.c`

**Đọc toàn bộ file, vẽ tay sơ đồ luồng:**

```
main()
 ├─ ecu_can_init() → ecu_can_subscribe(0x100, on_eps)
 │                 → ecu_can_subscribe(0x010, on_airbag)
 │                 → ecu_can_start()
 ├─ k_work_delayable_define(eps_timeout_work)
 └─ k_thread_create(control_thread, 10ms loop)

CAN RX thread (prio 2):
  on_eps()    → atomic_set(&throttle_pct) + k_work_reschedule(1200ms)
  on_airbag() → atomic_set(&emergency)   + motors_off() ngay lập tức

control_thread (prio 5, 10ms):
  read_rpm() → abs_ctrl_in_t → abs_ctrl_step() → abs_ctrl_out_t → drive()
  ticks % 5 → ecu_can_send(0x102)
  task_wdt_feed()
  fixed_rate_next() → k_sleep(K_TIMEOUT_ABS_MS)
```

**3 điểm cốt lõi phải hiểu sâu:**

- [ ] **`atomic_t` thay vì `k_mutex`** — LDREX/STREX trên ARM, không block, ISR-safe
- [ ] **`K_TIMEOUT_ABS_MS(next)` thay vì `k_msleep(10)`** — tránh drift tích lũy theo thời gian
- [ ] **Task WDT 2 lớp** — `task_wdt` per-thread → IWDG hardware reset nếu thread bị deadlock

---

## Tuần 2 — Protocols + C/MCU Concepts

### Ngày 8–9: CAN 2.0A

**Lý thuyết cần thuộc:**
- [ ] Vật lý: differential CANH/CANL, dominant (0V) / recessive (3.5V), 120Ω termination 2 đầu bus
- [ ] Arbitration: bit-wise AND, lower ID wins → `0x010` Airbag ưu tiên cao nhất
- [ ] Frame: SOF | ID 11-bit | RTR | DLC | Data 0-8B | CRC 15-bit | ACK | EOF
- [ ] Error handling: TEC/REC counter, error-active → error-passive → bus-off

**Từ code:**
- [ ] `lib/ecu_can/ecu_can.c` — 1 exact-match hardware filter/ID, ISR→`k_msgq`→RX thread→DLC check→handler
- [ ] `common/can_matrix.h` — tại sao DLC check quan trọng: wrong DLC không refresh timeout
- [ ] TX non-blocking: drop frame nếu không có mailbox, **không bao giờ block control thread**

**Câu hỏi cần trả lời được:**
- Tại sao CAN không cần địa chỉ như I2C?
- Bus-off recovery hoạt động thế nào? (`ecu_can_get_stats()` → TEC/REC)
- `ECU_CAN_MAX_SUBSCRIPTIONS` tối đa 28 — con số này từ đâu? (28 filter banks bxCAN)

---

### Ngày 10–11: I2C Gotchas + Q8 Fixed-point

**I2C stuck BUSY — STM32F1 errata (`apps/airbag/src/mpu6050.c:mpu6050_bus_recover()`):**
- [ ] Hiểu 3 bước: `i2c_recover_bus()` (9 SCL pulses giải phóng slave) → `reset_line_toggle_dt()` (RCC reset, xóa BUSY flag trong controller) → `i2c_configure()` (reprogram)
- [ ] Tại sao chỉ `i2c_recover_bus()` không đủ trên STM32F1?
- [ ] `zephyr,transfer-timeout-ms = <10>` trong overlay — tại sao 10ms (sample period 5ms)

**Q8 Fixed-point (`common/abs_logic.c:58`):**
```c
// EMA ramp không dùng float
st->duty_q8 += (((int32_t)target << ABS_DUTY_FRAC_BITS) - st->duty_q8) / ABS_SOFTSTART_DIV;
uint32_t duty = (uint32_t)(st->duty_q8 >> ABS_DUTY_FRAC_BITS);
```
- [ ] Giải thích: `<< 8` nhân 256 giữ 8 bit phần lẻ, `>> 8` lấy kết quả nguyên
- [ ] Tại sao không dùng `float`? (~1 KB flash cho soft-float lib trên Cortex-M3 không FPU)
- [ ] EMA formula: `y = y + (x - y) / N` — tương đương alpha = 1/N

---

### Ngày 12–13: Tổng hợp câu hỏi phỏng vấn

**Zephyr:**

| Câu hỏi | Trả lời từ project |
|---------|-------------------|
| Zephyr driver model? | `DEVICE_DT_INST_DEFINE` + `sensor_driver_api` vtable + `compatible` nối DTS |
| Out-of-tree board? | `zephyr/module.yml` expose `boards/`, `dts/`, `Kconfig` |
| Kconfig layering? | `ecu_app.conf` → `prj.conf` → `Kconfig.ecu_app` → `zephyr/Kconfig` |
| DTS overlay? | Base: clock/USART/CAN. Overlay: per-app peripheral (timer conflict-free) |

**RTOS:**

| Câu hỏi | Trả lời từ project |
|---------|-------------------|
| Race condition ISR↔thread? | `atomic_t` (LDREX/STREX), `k_msgq` cho frames |
| `volatile` vs `atomic`? | `volatile` ngăn optimize, `atomic` đảm bảo atomicity |
| Real-time scheduling? | `K_TIMEOUT_ABS_MS` fixed-rate, skip missed step, không catch-up |
| Deadlock prevention? | IWDG + task_wdt per-thread, reset nếu thread hang |
| Tại sao CAN TX non-blocking? | Control thread deadline 10ms, không được block |

**MCU/Hardware:**

| Câu hỏi | Trả lời từ project |
|---------|-------------------|
| DMA dùng làm gì? | ADC1 ×8 oversampling EPS: giảm noise 2.8×, zero CPU cost |
| Watchdog 2 lớp? | IWDG hardware + `task_wdt` per-thread channel |
| M/T vs window wheel speed? | M/T đo thời gian pulse → lag <40ms; window đếm 50ms → lag ~83ms |
| I2C bus recovery? | 9 SCL pulses (bit-bang) + RCC peripheral reset (STM32F1 errata) |
| ADC clock limit? | ≤14 MHz (RM0008) → 12 MHz via `ADC_PRE_DIV_6` trong overlay |

**C:**

| Câu hỏi | Trả lời từ project |
|---------|-------------------|
| Fixed-point arithmetic? | Q8: `<< 8` scale up, `>> 8` scale down, tiết kiệm ~1KB so với float |
| Callback pattern trong C? | `sensor_driver_api` vtable, `can_rx_handler_t` function pointer |
| ISR constraints? | Không malloc, không block, chỉ `atomic_set` và `k_msgq_put` |

---

### Ngày 14: Thực hành + Review

```bash
# Chạy tất cả host tests, đọc từng assert
bash ecu_stm32/tests/run_tests.sh

# Build ABS, kiểm tra flash/RAM usage
west build -p always -b ecu_f103 -d ecu_stm32/build/abs ecu_stm32/apps/abs
# Target: FLASH < 65%, RAM < 55%
```

**Đọc lại 2 file quan trọng nhất:**
- [ ] `common/airbag_state.c` — crash latch, buzzer timer, recovery policy
- [ ] `common/abs_logic.c` — soft-start Q8 ramp, ABS stutter logic

---

## Thứ tự ưu tiên nếu chỉ có 3 ngày

```
1. apps/abs/src/main.c              full Zephyr app pattern + RTOS concepts
2. lib/ecu_can/ecu_can.c            CAN protocol + ISR/thread/atomic pattern
3. drivers/sensor/wheel_encoder/    Zephyr driver model (DTS → binding → driver)
4. boards/.../ecu_f103.dts + overlay DTS layering
5. common/abs_logic.c               pure C layer, Q8 fixed-point
```

---

## Kỹ thuật RTOS cốt lõi

### 1. Synchronization primitives — chọn đúng tool

| Primitive | Dùng khi | Zephyr API | Project dùng |
|-----------|----------|-----------|--------------|
| `atomic_t` | 1 word, ISR↔thread, không cần order | `atomic_get/set` | throttle_pct, brake_pct, emergency, eps_lost |
| `k_msgq` | truyền data có size, ISR→thread, bounded buffer | `k_msgq_put/get` | CAN frame ISR → RX thread |
| `k_sem` | signal 1 event, producer/consumer | `k_sem_give/take` | không dùng — thay bằng msgq |
| `k_mutex` | protect shared struct, thread↔thread only | `k_mutex_lock/unlock` | hbridge.c — protect per-motor state |
| `k_condvar` | wait on condition + mutex | `k_condvar_wait/signal` | không dùng trong project |

**Quy tắc chọn:**
- ISR → thread: chỉ dùng `atomic_t` hoặc `k_msgq` (ISR không được block)
- Thread → thread, single value: `atomic_t`
- Thread → thread, struct/data: `k_mutex` + copy, hoặc `k_msgq`
- Bounded producer/consumer queue: `k_msgq` (pre-allocated, no heap)

**Priority inversion:** xảy ra khi low-priority thread giữ mutex mà high-priority thread cần. Zephyr hỗ trợ **priority inheritance** (`CONFIG_MUTEX_PRIORITY_INHERITANCE=y`) — mutex tự động boost priority của owner lên bằng waiter cao nhất. Project này tránh vấn đề này bằng cách không dùng mutex trên data path ISR↔control.

---

### 2. Work queue — deferred processing từ ISR

`k_work` và `k_work_delayable` cho phép ISR/high-priority thread schedule công việc sang system work queue (hoặc custom work queue) thay vì xử lý ngay trong ISR.

```
Trong project: EPS timeout fail-safe
  k_work_reschedule(&eps_timeout_work, K_MSEC(1200))
    → gọi lại mỗi khi nhận 0x100 hợp lệ (re-arm)
    → nếu 1200ms không có frame → eps_timeout_handler() chạy trên work queue
    → motors_off() + atomic_set(&eps_lost, 1)
```

**Tại sao không dùng `k_timer`?**
- `k_timer` callback chạy trong ISR context → không được gọi driver API
- `k_work_delayable` chạy trong thread context → có thể gọi `hbridge_coast()`, log, v.v.

**Tại sao không dùng `k_msleep(1200)` trong control thread?**
- Control thread phải chạy mỗi 10ms → không thể block 1200ms
- `k_work_delayable` chạy độc lập, không chiếm control thread

---

### 3. Memory — không có heap trong embedded RTOS

Zephyr mặc định **không dùng dynamic allocation** (`malloc`/`free`) trong firmware production vì:
- Heap fragmentation không deterministic
- `malloc` có thể fail ở runtime, khó recover
- Stack overflow không detect nếu không có guard

**Các pattern trong project:**

```c
// Static message queue — kích thước cố định lúc compile
CAN_MSGQ_DEFINE(selftest_msgq, 2);           // bringup: 2 frames
// lib/ecu_can: K_MSGQ_DEFINE(rx_msgq, sizeof(struct can_frame), 8, 4)

// Static thread stack — không thể thay đổi runtime
K_THREAD_STACK_DEFINE(control_stack, CONFIG_ABS_CTRL_STACK_SIZE);

// Static struct — zero-init trước khi dùng
abs_ctrl_t ctrl = { 0 };
```

**Stack sizing** — dùng debug build để đo:
```bash
.\tools\zephyr_build_all.ps1 -Debug   # CONFIG_THREAD_ANALYZER=y
# Output mỗi 10s: thread name | used stack | total stack | %
```
Nếu stack usage > 80% → tăng `CONFIG_<APP>_CTRL_STACK_SIZE`.

**`CONFIG_CBPRINTF_NANO=y`** — loại bỏ float/64-bit printf, tiết kiệm 688B mỗi node. Hệ quả: không dùng `%f`, `%lld` trong LOG_*.

---

### 4. Interrupt handling — quy tắc ISR

ISR trong Zephyr (và mọi RTOS) phải:
- **Không block** (`k_mutex_lock`, `k_sem_take`, `k_msleep` → crash hoặc deadlock)
- **Không malloc**
- **Chạy nhanh** — mỗi µs trong ISR = latency cho thread khác

**Chỉ được dùng trong ISR:**
```c
atomic_set(&var, val);           // lock-free
k_msgq_put(&q, &data, K_NO_WAIT); // non-blocking msgq
k_sem_give(&sem);                 // give không block
k_work_submit(&work);             // defer sang work queue
```

**Wheel encoder ISR** (`drivers/sensor/wheel_encoder/wheel_encoder.c`):
```c
// ISR chỉ làm: lưu timestamp + tăng counter
static void encoder_isr(const struct device *dev, ...) {
    uint32_t now = k_cycle_get_32();   // đọc cycle counter, không block
    // glitch filter: bỏ qua nếu < min_edge_interval
    // lưu last_edge_cyc, tăng edge_count
}
// Tính RPM defer sang sensor_sample_fetch() — gọi từ thread
```

**Interrupt latency** = thời gian từ hardware interrupt → đầu ISR. Giảm bằng cách:
- Không disable interrupt quá lâu (`irq_lock()`)
- ISR code ngắn, không loop

---

### 5. Scheduling — preemptive vs cooperative

Zephyr hỗ trợ cả 2 chế độ:

**Preemptive** (default, priority 0–14 trên Cortex-M): thread cao priority sẵn sàng → preempt thread thấp hơn ngay lập tức, không cần thread thấp yield.

**Cooperative** (priority < 0): thread chỉ bị preempt bởi ISR, không bị preempt bởi thread khác → phải tự gọi `k_yield()` hoặc blocking call.

**Project này dùng preemptive:**
```
prio 2: CAN RX thread  → preempt control thread khi có frame
prio 4: Airbag control → preempt EPS/ABS nếu cùng ready
prio 5: EPS/ABS control
```

**Fixed-rate loop không dùng `k_msleep`:**
```c
// SAI: drift tích lũy — mỗi vòng thêm thời gian xử lý
while (true) { do_work(); k_msleep(10); }

// ĐÚNG: absolute deadline — bỏ qua step nếu trễ
int64_t next = k_uptime_get();
while (true) {
    do_work();
    fixed_rate_next(&next, 10, k_uptime_get()); // next += 10, skip nếu đã qua
    k_sleep(K_TIMEOUT_ABS_MS(next));
}
```

---

### 6. Watchdog pattern — production requirement

```
IWDG (hardware, 32kHz LSI) ← feed bởi task_wdt
task_wdt ← mỗi thread tự feed channel riêng
```

```c
// Đăng ký channel — callback NULL = reset toàn MCU nếu không feed
wdt_channel = task_wdt_add(CONFIG_ABS_WDT_TIMEOUT_MS, NULL, NULL);

// Feed trong mỗi vòng loop
task_wdt_feed(wdt_channel);
```

**Nếu control thread bị deadlock** (chờ mutex không được release, loop vô hạn, stack overflow):
- `task_wdt_feed()` không được gọi → `task_wdt` trigger → IWDG không được feed → MCU reset sau timeout

**Tại sao cần 2 lớp?** `task_wdt` có thể bị bug chính nó. IWDG là hardware-only, không phụ thuộc software.

---

### 7. Câu hỏi RTOS phỏng vấn hay gặp

| Câu hỏi | Trả lời |
|---------|---------|
| Priority inversion là gì? Giải pháp? | Low-prio giữ mutex, high-prio block. Fix: priority inheritance (`CONFIG_MUTEX_PRIORITY_INHERITANCE`) hoặc tránh mutex trên hot path |
| Deadlock xảy ra khi nào? | 2 thread chờ mutex của nhau. Phòng: thứ tự lock nhất quán, timeout, hoặc dùng `atomic` |
| `k_msgq` vs `k_fifo`? | `k_msgq`: fixed-size, pre-allocated, copy by value. `k_fifo`: pointer-based, dynamic, zero-copy |
| Tại sao không dùng `malloc` trong ISR? | Non-deterministic latency, có thể fail, heap fragmentation |
| Stack overflow detect thế nào? | `CONFIG_STACK_SENTINEL=y` (guard pattern) hoặc `CONFIG_HW_STACK_PROTECTION` (MPU) |
| Cooperative vs preemptive? | Cooperative: thread tự yield, latency có thể cao. Preemptive: OS quyết định, latency thấp hơn |
| `k_work` chạy ở đâu? | System work queue thread (prio -1 mặc định). Có thể tạo custom work queue với priority riêng |
| Tại sao dùng `k_work_delayable` thay `k_timer`? | Timer callback chạy trong ISR context, không gọi được driver/log. Work callback chạy trong thread |

---

---

## Giải thích các claim trong CV — phải thuộc lòng

### "23 ms wheel lock detection"

Tính từ first principles (phỏng vấn hay hỏi "bạn lấy con số này ở đâu?"):
```
Encoder 20 PPR, wheel lock = 100 RPM threshold
Pulse period tại 100 RPM = 60s / (100 × 20) = 30 ms

M/T method lag = thời gian từ khi wheel thực sự < 100 RPM đến khi detect:
  worst case = 1 pulse period + 1 control period = 30ms + 10ms = 40ms
  average case (simulation) = 23ms  ← con số trong CV

Window method lag = 1 counting window = 50ms + processing = ~83ms
```
Kết quả lấy từ `tests/test_abs_sim.c` — closed-loop simulation, không phải đo thực.

### "Spinlock" trong wheel encoder ISR

**Spinlock vs mutex:**
- `k_mutex`: có thể sleep, chỉ dùng trong thread context
- `k_spinlock`: không sleep, disable preemption (trên single-core = disable IRQ), dùng được trong ISR

```c
// Wheel encoder: ISR và thread cùng đọc/ghi last_edge_cyc
K_SPINLOCK_DEFINE(lock);

// Trong ISR:
k_spinlock_key_t key = k_spin_lock(&lock);
data->last_edge_cyc = k_cycle_get_32();
data->edge_count++;
k_spin_unlock(&lock, key);

// Trong sensor_sample_fetch() (thread context):
k_spinlock_key_t key = k_spin_lock(&lock);
uint32_t cyc = data->last_edge_cyc;
uint32_t cnt = data->edge_count;
k_spin_unlock(&lock, key);
```

Trên STM32F103 (single-core): `k_spin_lock` = `irq_lock()`. Trên SMP multi-core: dùng hardware spin.

### "QEMU with icount" — flaky timing test fix

**Vấn đề:** ztest có assertion về timing (ví dụ: timeout sau đúng 100ms). Trên host PC bận → QEMU chạy chậm hơn → assertion fail không đều (flaky).

**icount = instruction counting mode:**
```bash
qemu-system-arm ... -icount shift=6,align=off,sleep=off -rtc clock=vm
```
- QEMU đếm instructions thay vì dùng wall clock
- `shift=6` = 2^6 = 64 ns per instruction (virtual)
- `clock=vm` = virtual clock theo instruction count, không theo real time
- Kết quả: test chạy deterministic 100% bất kể host busy

Đây là lý do `tests/run_qemu_tests.sh` dùng flag này, không phải `west build -t run` thông thường.

### "Out-of-tree HWMv2 board"

**HWMv1 (cũ, trước Zephyr 3.7):** board định nghĩa qua `CMakeLists.txt` + `board.cmake`

**HWMv2 (project này, Zephyr 4.5):** board định nghĩa qua `board.yml`:
```yaml
board:
  name: ecu_f103
  full_name: ECU node (STM32F103C8 + SN65HVD230 CAN)
  vendor: sang
  socs:
    - name: stm32f103x8
```
Lợi ích HWMv2: 1 board có thể map nhiều SoC variant, chuẩn hóa metadata cho west, hỗ trợ board qualifier (`ecu_f103/stm32f103x8`).

---

## Kiến thức từ Tropical Box (Bonbon Mobility) — cần ôn thêm

### Power Management — tickless kernel + device runtime PM

**Tickless kernel** (`CONFIG_TICKLESS_KERNEL=y`):
- Mặc định Zephyr tick mỗi 1ms (system clock interrupt) → wake CPU dù không có việc
- Tickless: kernel tính thời điểm wakeup tiếp theo → lập trình hardware timer 1 lần → CPU sleep
- Tiết kiệm power vì không có periodic interrupt vô nghĩa

**Device runtime PM** (`CONFIG_PM_DEVICE_RUNTIME=y`):
```c
pm_device_runtime_get(dev);   // wake device, tăng refcount
// ... dùng device ...
pm_device_runtime_put(dev);   // giảm refcount, device tự suspend khi = 0
```
Driver implement `PM_DEVICE_ACTION_SUSPEND` / `PM_DEVICE_ACTION_RESUME`.

**60-min/30-s duty cycle (Tropical Box pattern):**
```c
while (true) {
    // Active: đọc sensor, gửi BLE
    pm_device_runtime_get(sensor_dev);
    read_and_transmit();
    pm_device_runtime_put(sensor_dev);

    // Sleep 30s (tickless → CPU ở low-power state)
    k_sleep(K_SECONDS(30));

    // Sau 60 phút: gửi full report
    if (++cycles >= 120) { send_full_report(); cycles = 0; }
}
```

### BLE GATT Peripheral

**Hierarchy:** GATT Server → Service (UUID) → Characteristic (UUID + properties + value + descriptor)

**Custom GATT peripheral trong Zephyr:**
```c
// Define service + characteristic tĩnh (compile-time)
BT_GATT_SERVICE_DEFINE(my_svc,
    BT_GATT_PRIMARY_SERVICE(MY_SERVICE_UUID),
    BT_GATT_CHARACTERISTIC(MY_CHAR_UUID,
        BT_GATT_CHRC_NOTIFY | BT_GATT_CHRC_READ,
        BT_GATT_PERM_READ, read_cb, NULL, &value),
    BT_GATT_CCC(ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
);

// Notify khi có data mới
bt_gatt_notify(NULL, &my_svc.attrs[1], &value, sizeof(value));
```

**Câu hỏi hay gặp:**
- GATT vs GAP? → GAP: advertising/connection. GATT: data exchange sau khi connected
- Notify vs Indicate? → Notify: no ACK. Indicate: ACK từ client (reliable)
- MTU là gì? → Max Transmission Unit, default 23 bytes, negotiate lên 247 bytes

### 1-Wire (DS18B20)

**Protocol:** single-wire, half-duplex, parasite power có thể dùng
- Reset pulse (480µs) → Presence pulse từ slave
- Write bit: low 1–15µs (1) hoặc 60µs (0)
- Read bit: low 1µs → sample tại 15µs

**Zephyr 1-Wire:**
```dts
w1_bus: w1-gpio {
    compatible = "zephyr,w1-gpio";
    gpios = <&gpio0 PIN GPIO_ACTIVE_HIGH>;
    #address-cells = <2>;
    #size-cells = <0>;

    ds18b20: ds18b20@0 {
        compatible = "maxim,ds18b20";
        reg = <0 0>;
        resolution = <12>;   /* 12-bit = 0.0625°C */
    };
};
```
Truy cập qua `sensor_sample_fetch()` + `sensor_channel_get(SENSOR_CHAN_AMBIENT_TEMP)`.

---

## Điểm khác biệt Nordic SDK → bare Zephyr

| Nordic SDK | Bare Zephyr (project này) |
|------------|--------------------------|
| Board có sẵn (nRF52840dk) | Tự viết board: `boards/sang/ecu_f103/` |
| DTS binding có sẵn | Tự viết binding: `dts/bindings/` |
| nRF-specific HAL ẩn | HAL trực tiếp qua `hal_stm32` |
| `CONFIG_BT_*`, `CONFIG_NRF_*` | Chỉ Zephyr core + STM32 HAL |
| West manifest ẩn | Tự quản lý `west.yml`, T2 topology |

---

## C Language Fundamentals

### Pointers & function pointers

```c
// Pointer to function — vtable pattern trong Zephyr driver
static DEVICE_API(sensor, wheel_encoder_api) = {
    .sample_fetch = wheel_encoder_sample_fetch,   // function pointer
    .channel_get  = wheel_encoder_channel_get,
};
// Gọi qua: dev->api->sample_fetch(dev, chan)

// Pointer arithmetic
uint8_t buf[6];
int16_t x = (int16_t)sys_get_be16(&buf[0]);  // &buf[0] = pointer tới byte đầu

// Const correctness
const struct device *dev;          // pointer tới const device — không sửa *dev
struct device * const dev;         // const pointer — không sửa dev (địa chỉ)
const struct device * const dev;   // cả hai
```

**CONTAINER_OF** — macro quan trọng trong Zephyr driver:
```c
// Lấy pointer tới struct cha từ pointer tới member
struct wheel_encoder_data *data = CONTAINER_OF(cb, struct wheel_encoder_data, cb);
// = (struct wheel_encoder_data *)((char *)cb - offsetof(struct wheel_encoder_data, cb))
```

---

### Bit manipulation — register-level peripheral

```c
// Set bit
REG |= (1 << N);

// Clear bit
REG &= ~(1 << N);

// Toggle bit
REG ^= (1 << N);

// Read bit
if (REG & (1 << N)) { ... }

// Mask + shift — đọc field nhiều bit
uint8_t dlpf = (config_reg >> 0) & 0x07;   // bits [2:0]

// Write field nhiều bit
config_reg = (config_reg & ~(0x07 << 0)) | ((value & 0x07) << 0);

// Endianness — CAN RPM big-endian (can_matrix.h)
data[0] = (uint8_t)((rpm >> 8) & 0xFF);   // MSB first
data[1] = (uint8_t)(rpm & 0xFF);
uint16_t rpm = ((uint16_t)data[0] << 8) | data[1];
```

---

### Memory layout — STM32F103C8

```
Flash 0x08000000 (64 KB)
  .text   — code (const, read-only)
  .rodata — const data (string literals, const arrays)
  .data   — initialized variables (copy từ flash → RAM khi boot)

SRAM 0x20000000 (20 KB)
  .data   — initialized globals/statics (copied từ flash)
  .bss    — zero-initialized globals/statics (zeroed khi boot)
  heap    — dynamic allocation (không dùng trong project này)
  stack   — grows DOWN, mỗi thread có stack riêng
```

**`volatile` đúng nghĩa trong embedded:**
```c
// Compiler KHÔNG được cache giá trị — phải đọc lại từ memory mỗi lần
volatile uint32_t *reg = (volatile uint32_t *)0x40011000;

// Sai khi dùng thay atomic: volatile không ngăn race condition
// volatile int x; x++; // read-modify-write vẫn non-atomic trên ARM
// Đúng: dùng atomic_t cho shared state giữa ISR và thread
```

**`static` trong embedded:**
```c
static uint32_t count;         // file scope: chỉ visible trong file này
void foo(void) {
    static int call_count = 0; // function scope: giữ giá trị giữa các lần gọi
    call_count++;              // không reset về 0 mỗi lần gọi
}
```

---

### Câu hỏi C hay gặp

| Câu hỏi | Trả lời |
|---------|---------|
| `const` vs `#define`? | `const` có type, scope, debug info. `#define` text substitution, không có type |
| Stack overflow xảy ra thế nào? | Local variable quá lớn, recursion sâu, stack size quá nhỏ → ghi đè bss/heap |
| Tại sao không dùng `malloc` trong embedded? | Non-deterministic, fragmentation, có thể fail runtime |
| `sizeof(struct)` với padding? | Compiler align member theo size lớn nhất → dùng `__attribute__((packed))` nếu cần |
| `memcpy` vs `memmove`? | `memcpy`: src/dst không overlap. `memmove`: xử lý được overlap |

---

## ARM Cortex-M / MCU Concepts

### NVIC — Nested Vectored Interrupt Controller

```
Interrupt priority: 0 = highest, 255 = lowest (STM32F1 dùng 4 bit = 0–15)
Preemption: IRQ cao priority có thể ngắt ISR đang chạy của priority thấp hơn
Tail-chaining: CPU không pop/push stack khi ISR kế tiếp đang pending → giảm latency
```

**Zephyr ánh xạ:** Zephyr thread priority (0–14 preemptive) **khác** hardware IRQ priority. Zephyr quản lý thread scheduling; hardware NVIC quản lý ISR preemption.

**Quy tắc thực tế:** ISR của Zephyr driver (GPIO, CAN, DMA) chạy ở hardware IRQ level, không bị Zephyr scheduler kiểm soát. Chỉ `irq_lock()` hoặc `k_spin_lock()` mới disable chúng.

---

### DMA — Direct Memory Access

```
Không cần CPU: peripheral → memory hoặc memory → memory tự động
Giải phóng CPU làm việc khác trong khi transfer

Các mode:
  Single (normal): transfer xong, dừng → cần trigger lại
  Circular: tự restart khi hết → dùng cho ADC liên tục, UART RX ring buffer
  Half-transfer interrupt: callback khi transfer được nửa → double buffering

Trong project: ADC1 DMA (EPS)
  ADC1 trigger → DMA1 channel 1 → buffer[8] (8 samples)
  → HT interrupt (optional) → TC interrupt → average 8 samples
  → CPU nhận kết quả đã smooth, không cần poll ADC
```

**Câu hỏi hay gặp:**
> *"DMA channel conflict?"* — Mỗi DMA channel cố định cho 1 peripheral (STM32 DMA request mapping). Hai peripheral không thể dùng chung 1 channel.
> *"Cache coherency với DMA?"* — Cortex-M3/M4 không có D-cache nên không có vấn đề. Cortex-M7 (STM32H7) phải `SCB_CleanDCache` trước khi DMA đọc.

---

### GPIO modes

| Mode | Dùng khi | Config |
|------|---------|--------|
| Input floating | Không có pull, signal mạnh từ ngoài | `GPIO_INPUT` |
| Input pull-up | Button active-low, encoder open-collector | `GPIO_INPUT \| GPIO_PULL_UP` |
| Input pull-down | Signal active-high, không có external pull | `GPIO_INPUT \| GPIO_PULL_DOWN` |
| Output push-pull | LED, CS, direction pin | `GPIO_OUTPUT` |
| Output open-drain | I2C SDA/SCL, multi-master bus | `GPIO_OPEN_DRAIN` |
| Alternate function | UART TX/RX, SPI, CAN, PWM timer | Zephyr: pinctrl trong DTS |
| Analog | ADC input — disable digital schmitt trigger | `GPIO_DISCONNECTED` hoặc DTS analog channel |

---

### PWM — Timer configuration

```
STM32 timer PWM:
  SYSCLK → Prescaler (PSC) → Timer clock
  Timer clock / (ARR + 1) = PWM frequency
  CCR / (ARR + 1) = Duty cycle

Ví dụ ABS H-bridge 20 kHz:
  SYSCLK = 72 MHz, PSC = 0 (÷1) → Timer clock = 72 MHz
  ARR = 72MHz / 20kHz - 1 = 3599
  CCR = 1800 → 50% duty
  → ABS_PWM_PERIOD = PWM_HZ(20000) trong DTS overlay
```

**Zephyr PWM API:**
```c
// Duty cycle = pulse / period (tính bằng nanoseconds hoặc cycles)
pwm_set_dt(&pwm_spec, period_ns, pulse_ns);
// period = PWM_MSEC(20) = servo 50Hz
// pulse = 1500000ns = 1.5ms = center position
```

---

### Clock tree STM32F103

```
HSE 8 MHz → PLL ×9 → SYSCLK 72 MHz
                       ↓
              AHB prescaler /1 → HCLK 72 MHz (CPU, DMA, Flash)
                       ↓
              APB1 prescaler /2 → PCLK1 36 MHz (CAN, I2C, USART2/3, TIM2-4)
              APB2 prescaler /1 → PCLK2 72 MHz (USART1, ADC, SPI1, TIM1)
              ADC prescaler /6  → ADC clock 12 MHz (max 14 MHz per RM0008)
```

Interviewer hay hỏi: *"Tại sao CAN clock là 36 MHz không phải 72 MHz?"* → APB1 prescaler /2 theo thiết kế STM32F1.

---

## FreeRTOS vs Zephyr — So sánh nhanh

CV liệt kê FreeRTOS trong Skills — interviewer có thể hỏi so sánh.

| Concept | FreeRTOS | Zephyr |
|---------|----------|--------|
| Tạo thread | `xTaskCreate(fn, name, stack, param, prio, &handle)` | `k_thread_create(&t, stack, size, fn, ...)` |
| Delay | `vTaskDelay(pdMS_TO_TICKS(10))` | `k_msleep(10)` |
| Queue | `xQueueSend(q, &data, timeout)` | `k_msgq_put(&q, &data, timeout)` |
| Semaphore | `xSemaphoreGive(sem)` / `xSemaphoreTake` | `k_sem_give(&sem)` / `k_sem_take` |
| Mutex | `xSemaphoreCreateMutex()` | `k_mutex_lock(&m, timeout)` |
| Timer | `xTimerCreate(...)` | `k_timer_start(&t, duration, period)` |
| Suspend | `vTaskSuspend(handle)` | `k_thread_suspend(&t)` |
| Priority | 0 = lowest (ngược Zephyr) | 0 = highest preemptive |
| Config | `FreeRTOSConfig.h` | `Kconfig` + `prj.conf` |
| Memory | `configTOTAL_HEAP_SIZE` + pvPortMalloc | Static by default, `CONFIG_HEAP_MEM_POOL_SIZE` |
| Stack overflow | `configCHECK_FOR_STACK_OVERFLOW` hook | `CONFIG_STACK_SENTINEL` hoặc MPU |

**Điểm Zephyr hơn FreeRTOS:** Device Tree, Kconfig, west, driver model chuẩn hóa, native POSIX target, ztest framework.

---

## Protocols — Lý thuyết còn thiếu

### UART

```
Asynchronous, không có clock line — 2 dây (TX, RX)
Frame: [START bit 0] [D0..D7] [PARITY?] [STOP bit 1]
Baud rate: số bit/giây — cả 2 bên phải config giống nhau
Lỗi: framing error (stop bit sai), parity error, overrun (đọc không kịp)

Trong project: USART1 PA9/PA10 @ 115200 8N1 (8 data, No parity, 1 stop)
  Dùng chung cho: Zephyr console logging + STM32 ROM bootloader (8E1 parity khi BOOT0=1)
```

### SPI

```
Synchronous, full-duplex, 4 dây: MOSI, MISO, SCK, CS(active low)
Master tạo clock, CS kéo low để select slave

4 modes (CPOL × CPHA):
  Mode 0 (0,0): clock idle LOW, sample RISING  — phổ biến nhất (MPU6050, SD card)
  Mode 1 (0,1): clock idle LOW, sample FALLING
  Mode 2 (1,0): clock idle HIGH, sample FALLING
  Mode 3 (1,1): clock idle HIGH, sample RISING — (W25Q flash)

Multi-slave: mỗi slave 1 CS pin riêng, không thể share CS
```

### GNSS / NMEA

```
GPS module output: NMEA 0183 sentences qua UART
$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A
         ↑time  ↑status  ↑lat        ↑lon        ↑speed ↑date

Parse: strtok() theo dấu phẩy, convert lat/lon từ DDMM.MMMM → decimal degrees
Lat: 4807.038N → 48 + 07.038/60 = 48.1173°N
```

### MQTT

```
Publish/Subscribe qua broker (không phải P2P như HTTP)
QoS levels:
  0: At most once  — fire and forget, có thể mất
  1: At least once — ACK từ broker, có thể duplicate
  2: Exactly once  — 4-way handshake, chậm nhất

Topic: hierarchical string "vehicle/123/speed"
Wildcard: + (1 level) và # (multi-level)
  "vehicle/+/speed" → tất cả vehicle
  "vehicle/#"       → tất cả message của tất cả vehicle

Trong CV: OTA update qua MQTT trên ESP32-S3 với 4G/LTE gateway
```

---

## Debugging Tools

### SEGGER RTT vs UART logging

| | SEGGER RTT | UART |
|-|-----------|------|
| Transport | J-Link shared memory (RAM buffer) | Physical TX/RX pins |
| Overhead | ~0 CPU (DMA-like) | Blocking hoặc DMA |
| Speed | ~1 MB/s | 115200 bps = ~11 KB/s |
| Dùng khi | Debug build, J-Link attached | Production logging, không cần debug probe |
| Zephyr | `CONFIG_LOG_BACKEND_RTT=y` | `CONFIG_LOG_BACKEND_UART=y` (default) |

### OpenOCD + SWD

```bash
# Flash qua OpenOCD
openocd -f interface/stlink.cfg -f target/stm32f1x.cfg \
        -c "program zephyr.elf verify reset exit"

# Debug session
openocd -f interface/stlink.cfg -f target/stm32f1x.cfg &
arm-none-eabi-gdb zephyr.elf
(gdb) target remote :3333
(gdb) monitor reset halt
(gdb) load
(gdb) continue
```

**SWD pinout (4 dây tối thiểu):** SWDIO, SWDCLK, GND, VCC(3.3V)
