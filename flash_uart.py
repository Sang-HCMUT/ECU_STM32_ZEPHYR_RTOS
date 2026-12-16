#!/usr/bin/env python3
"""
STM32F103 USB-UART TTL Flasher & Serial Telemetry Monitor.
Flashes the Zephyr images of the EPS, ABS and Airbag nodes with the
STM32CubeProgrammer CLI and opens a pyserial monitor:
  --node <Node>       build/<node>/zephyr/zephyr.bin from `west build`
  --build-dir <dir>   any Zephyr build directory (e.g. build/bringup,
                      build/test_ecu_can, build/abs_debug)

The flash address of a Zephyr image is read from its .config
(CONFIG_FLASH_BASE_ADDRESS + CONFIG_FLASH_LOAD_OFFSET).
"""

import argparse
import glob
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

# pyserial is imported where it is used, so the image lookup can be tested
# (tests/test_flash_uart.py) on a host without it.

ROOT_DIR = Path(__file__).resolve().parent
NODES = ("EPS", "ABS", "Airbag")
DEFAULT_FLASH_ADDR = 0x08000000

DEFAULT_CLI_PATHS = [
    r"C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe",
]


def find_executable(name: str, fallback_paths: list[str], st_glob: str) -> str | None:
    found = shutil.which(name)
    if found:
        return found
    for path in fallback_paths:
        if Path(path).is_file():
            return path
    for match in glob.glob(st_glob, recursive=True):
        if Path(match).is_file():
            return match
    return None


def zephyr_build_dir(node: str | None, build_dir: str | None) -> Path:
    if build_dir:
        path = Path(build_dir)
        return path if path.is_absolute() else (Path.cwd() / path).resolve()
    # west build -d ecu_stm32/build/<node> ecu_stm32/apps/<node>
    return ROOT_DIR / "build" / node.lower()


def find_zephyr_binary(build_dir: Path) -> tuple[Path | None, int]:
    """Return (zephyr.bin, flash address) of a Zephyr build directory."""
    app_bin = build_dir / "zephyr" / "zephyr.bin"
    if not app_bin.is_file():
        return None, DEFAULT_FLASH_ADDR

    config = build_dir / "zephyr" / ".config"
    values = {"CONFIG_FLASH_BASE_ADDRESS": DEFAULT_FLASH_ADDR, "CONFIG_FLASH_LOAD_OFFSET": 0}
    if config.is_file():
        for line in config.read_text(encoding="utf-8", errors="replace").splitlines():
            m = re.match(r"(CONFIG_FLASH_(?:BASE_ADDRESS|LOAD_OFFSET))=(0x[0-9a-fA-F]+|\d+)$", line)
            if m:
                values[m.group(1)] = int(m.group(2), 0)
    else:
        print(f"[WARN] {config} not found, assuming 0x{DEFAULT_FLASH_ADDR:08X}")

    return app_bin, values["CONFIG_FLASH_BASE_ADDRESS"] + values["CONFIG_FLASH_LOAD_OFFSET"]


def select_com_port(requested_port: str | None) -> str:
    if requested_port:
        return requested_port

    import serial.tools.list_ports

    ports = sorted(serial.tools.list_ports.comports(), key=lambda p: p.device)
    if not ports:
        print("[ERROR] No COM ports detected. Check USB-UART TTL connection.", file=sys.stderr)
        sys.exit(1)
    if len(ports) == 1:
        print(f"[INFO] Auto-selected COM port: {ports[0].device} ({ports[0].description})")
        return ports[0].device

    print("[INFO] Available COM ports:")
    for idx, p in enumerate(ports):
        print(f"  [{idx}] {p.device} - {p.description}")
    choice = input("Select COM port index [0]: ").strip() or "0"
    return ports[int(choice)].device


def run_cli(cmd: list[str], dry_run: bool) -> int:
    if dry_run:
        print("[DRY-RUN] " + " ".join(f'"{c}"' if " " in c else c for c in cmd))
        return 0
    return subprocess.run(cmd).returncode


def flash_swd(cli_path: str, app_bin: Path, node: str, addr: int, dry_run: bool = False) -> int:
    print(f"[INFO] Flashing {node} via ST-Link (SWD) to 0x{addr:08X}...")
    cmd = [cli_path, "-c", "port=SWD", "-w", str(app_bin), f"0x{addr:08X}", "-v", "-rst"]
    rc = run_cli(cmd, dry_run)
    if dry_run:
        return rc
    if rc == 0:
        print(f"\n[OK] Flashed {node} via ST-Link (SWD) successfully.")
    else:
        print(f"\n[FAIL] ST-Link SWD flash failed (ExitCode={rc}).", file=sys.stderr)
    return rc


def flash_uart(cli_path: str, app_bin: Path, node: str, port: str, baud: int,
               addr: int, dry_run: bool = False) -> int:
    print("\n=== USB-UART TTL WIRING & BOOT0 ===")
    print("  USB-UART TX  ---> STM32 PA10 (USART1_RX)")
    print("  USB-UART RX  ---> STM32 PA9  (USART1_TX)")
    print("  USB-UART GND ---> STM32 GND")
    print("  1) Set BOOT0 = 1, BOOT1 = 0")
    print("  2) Press RESET on the STM32 board")
    print("===================================")
    if not dry_run:
        input(f"Press Enter when ready to flash {node} via {port} ({baud} bps)...")

    # STM32 system bootloader on USART1: 8 data bits, even parity
    cmd = [
        cli_path,
        "-c", f"port={port}", f"br={baud}", "p=even",
        "-w", str(app_bin), f"0x{addr:08X}",
        "-v", "-s",
    ]
    rc = run_cli(cmd, dry_run)
    if dry_run:
        return rc
    if rc == 0:
        print(f"\n[OK] Flashed {node} successfully to 0x{addr:08X} via {port}.")
        print("Set BOOT0 = 0 and press RESET to run the application.")
    else:
        print(f"\n[FAIL] UART flash failed (ExitCode={rc}).", file=sys.stderr)
    return rc


def monitor_serial(port: str, baud: int) -> None:
    import serial

    print(f"\n[MONITOR] Listening on {port} @ {baud} bps (Ctrl+C to exit)...")
    try:
        with serial.Serial(port, baudrate=baud, timeout=0.1) as ser:
            while True:
                line = ser.readline()
                if line:
                    text = line.decode("utf-8", errors="replace").rstrip("\r\n")
                    ts = time.strftime("%H:%M:%S")
                    print(f"[{ts}] {text}")
    except KeyboardInterrupt:
        print("\n[MONITOR] Stopped.")


def main() -> int:
    parser = argparse.ArgumentParser(description="STM32F103 Flasher (ST-Link SWD / USB-UART) & Serial Monitor")
    parser.add_argument("--node", choices=NODES, help="Target ECU node to flash (EPS, ABS, Airbag)")
    parser.add_argument("--build-dir",
                        help="Zephyr build directory to flash, e.g. build/bringup; "
                             "default build/<node>")
    parser.add_argument("--dry-run", action="store_true",
                        help="Locate the image and print the programmer command without running it")
    parser.add_argument("--method", choices=("auto", "swd", "uart"), default="uart", help="Flash interface: swd (ST-Link), uart (USB-UART TTL), or auto (try SWD then UART)")
    parser.add_argument("--port", help="Serial COM port for UART flashing or monitor (e.g. COM4)")
    parser.add_argument("--baud", type=int, default=38400, help="UART bootloader baudrate (default: 38400)")
    parser.add_argument("--monitor", action="store_true", help="Open 115200 bps serial monitor after flashing")
    parser.add_argument("--monitor-only", action="store_true", help="Only open 115200 bps serial monitor")
    parser.add_argument("--monitor-baud", type=int, default=115200, help="Serial monitor baudrate (default: 115200)")
    args = parser.parse_args()

    if not args.monitor_only and not args.node and not args.build_dir:
        parser.error("--node or --build-dir is required unless --monitor-only is specified")

    if args.monitor_only:
        port = select_com_port(args.port)
        monitor_serial(port, args.monitor_baud)
        return 0

    cli_path = find_executable(
        "STM32_Programmer_CLI",
        DEFAULT_CLI_PATHS,
        r"C:\ST\**\STM32_Programmer_CLI.exe",
    )
    if not cli_path:
        if not args.dry_run:
            print("[ERROR] STM32_Programmer_CLI.exe not found.", file=sys.stderr)
            return 1
        cli_path = "STM32_Programmer_CLI"

    build_dir = zephyr_build_dir(args.node, args.build_dir)
    app_bin, addr = find_zephyr_binary(build_dir)
    label = args.node or build_dir.name
    if not app_bin:
        hint = f"west build -b ecu_f103 -d {build_dir} <app>"
        print(f"[ERROR] {build_dir / 'zephyr' / 'zephyr.bin'} not found. Build it first: {hint}",
              file=sys.stderr)
        return 1

    size = app_bin.stat().st_size
    print(f"[INFO] Image: {app_bin} ({size} bytes) -> 0x{addr:08X}")

    rc = 1
    if args.method in ("auto", "swd"):
        rc = flash_swd(cli_path, app_bin, label, addr, args.dry_run)
        if rc == 0:
            if args.monitor and not args.dry_run:
                port = select_com_port(args.port)
                monitor_serial(port, args.monitor_baud)
            return 0
        if args.method == "swd":
            return rc
        print("[INFO] Falling back to USB-UART TTL...")

    port = args.port if (args.dry_run and args.port) else (
        "COMx" if args.dry_run else select_com_port(args.port))
    rc = flash_uart(cli_path, app_bin, label, port, args.baud, addr, args.dry_run)
    if rc == 0 and args.monitor and not args.dry_run:
        input("Set BOOT0 = 0, press Enter, then press RESET on STM32 to start logging...")
        monitor_serial(port, args.monitor_baud)
    return rc


if __name__ == "__main__":
    sys.exit(main())
