# Session Log — 2026-12-17

## Những việc đã làm trong session này

### 1. Fix build error vĩnh viễn
- **Vấn đề**: `Could not find Zephyr-sdk` — do `HOME=/d/Documents/Cadence` (Cadence tool override), `~/.bashrc` không được load
- **Fix**: Tạo `/c/Users/hoang/.bashrc` với `export ZEPHYR_SDK_INSTALL_DIR=/c/Users/hoang/zephyr-sdk-1.0.1`
- **Note**: Luôn source bằng đường dẫn tuyệt đối: `source /c/Users/hoang/.bashrc`

### 2. Tạo CLAUDE.md
File `ecu_stm32/CLAUDE.md` chứa toàn bộ context dự án để agent không phải đọc lại codebase:
- Lệnh build/test/flash
- Ràng buộc phần cứng STM32F103C8 (Flash, RAM, ADC clock, I2C errata, v.v.)
- CAN bus matrix (ID, DLC, period, payload)
- Zephyr 5-layer map + hướng dẫn "thêm code vào layer nào"
- Thread model & timing
- Kconfig layering

### 3. Tạo plan_interview.md
File `ecu_stm32/plan_interview.md` — lộ trình 2 tuần ôn phỏng vấn Zephyr:
- Gap analysis từ CV
- Bảng drill các claim kỹ thuật (23ms, spinlock, icount, HWMv2, v.v.)
- Tuần 1: build system, DTS, RTOS từ main.c
- Tuần 2: CAN, I2C, Q8 fixed-point
- RTOS techniques: sync primitives, work queue, memory, ISR rules, watchdog
- C fundamentals, ARM Cortex-M, FreeRTOS vs Zephyr, Protocols
- Tropical Box section (BLE GATT, 1-Wire, PM)

### 4. Chỉnh CV (Hoang_Sang_Nguyen_CV_Zephyr_v2.tex)
- Summary: thêm "completing coursework January 2027, degree April 2027, full-time January"
- ECU project dates: sửa 8/2026 → 10/2026 (đúng thực tế)
- Thêm LinkedIn vào contact line, bỏ GitHub
- LinkedIn hiển thị là chữ "LinkedIn" (href vẫn full URL) để tránh xuống dòng
- Revert Skills về tabularx gốc (user reject itemize)
- Compile PDF sau mỗi thay đổi

### 5. Tutorial build + test + flash
Hướng dẫn tự tay chạy:
- Build 3 node: ABS, EPS, Airbag từ workspace root `/e/ecu-ws`
- Host tests: `bash ecu_stm32/tests/run_tests.sh` (8 suite, không cần board)
- QEMU tests: `bash ecu_stm32/tests/run_qemu_tests.sh`
- Flash qua USB-UART bootloader: `python ecu_stm32/flash_uart.py --node ABS --port COM4 --monitor`

### 6. Airbag UART làm CAN monitor
- **Câu hỏi**: chỉ cắm 1 dây UART vào Airbag có xem được log cả 3 node không?
- **Phát hiện**: log Airbag đã có `Ga=`, `Phanh=`, `RPM=` từ CAN — tôi nói sai ban đầu
- **Fix thêm**: bổ sung `ext_steering` và `ext_abs_active` vào `apps/airbag/src/main.c`
  - `on_eps`: thêm capture `data[2]` → `ext_steering`
  - `on_abs`: thêm capture `data[2]` → `ext_abs_active`
  - Log line thêm `Lai=%u ABS=%u`
- Build: FLASH 64.11% (tăng 0.5%, vẫn ổn)

**Log Airbag sau sửa** (mỗi 200ms, 1 dây UART = monitor được cả 3 node):
```
[Airbag] A=(+0.01,+0.00,+1.00)g | Ga=45% Phanh=0% Lai=128
         RPM=350 ABS=0 Crash=0 | TEC=0 REC=0 ST=0 | MPU=1 I2CERR=0
         | EPS=OK ABS_NODE=OK OVR=0
```

---

## Files đã tạo / sửa

| File | Trạng thái |
|------|-----------|
| `ecu_stm32/CLAUDE.md` | Tạo mới |
| `ecu_stm32/plan_interview.md` | Tạo mới |
| `ecu_stm32/apps/airbag/src/main.c` | Sửa: thêm steering + abs_active vào log |
| `E:\thông tin cá nhân\Hoang_Sang_Nguyen_CV_Zephyr_v2.tex` | Sửa: summary, dates, LinkedIn |
| `/c/Users/hoang/.bashrc` | Tạo mới: ZEPHYR_SDK_INSTALL_DIR |
