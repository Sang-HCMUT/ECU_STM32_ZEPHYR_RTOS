#!/usr/bin/env python3
"""
Python CAN/UART Telemetry Logger & Fail-Safe Verifier.
Connects to the Airbag ECU (CAN sniffer over USART1 @ 115200 bps),
parses live CAN bus telemetry (Ga, Phanh, RPM, Crash, TEC, REC),
and exports timestamped CSV and raw log files.
"""

import argparse
import csv
import re
import sys
import time
from datetime import datetime
from pathlib import Path

import serial
import serial.tools.list_ports

TELEMETRY_RE = re.compile(
    r"\[Airbag\]\s+A=\(([-\d.]+),([-\d.]+),([-\d.]+)\)g\s+\|\s+"
    r"Ga=(\d+)%\s+Phanh=(\d+)%\s+RPM=(\d+)\s+Crash=(\d+)\s+\|\s+"
    r"TEC=(\d+)\s+REC=(\d+)\s+ST=(\d+)"
)


def select_port(requested: str | None) -> str:
    if requested:
        return requested
    ports = sorted(serial.tools.list_ports.comports(), key=lambda p: p.device)
    if not ports:
        print("[ERROR] No COM ports found.", file=sys.stderr)
        sys.exit(1)
    if len(ports) == 1:
        print(f"[INFO] Auto-selected {ports[0].device} ({ports[0].description})")
        return ports[0].device
    for idx, p in enumerate(ports):
        print(f"  [{idx}] {p.device} - {p.description}")
    choice = input("Select COM port index [0]: ").strip() or "0"
    return ports[int(choice)].device


def run_logger(port: str, baud: int, out_dir: Path, duration_s: float | None) -> int:
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = out_dir / f"can_log_{stamp}.csv"
    raw_path = out_dir / f"can_raw_{stamp}.log"

    total_frames = 0
    crash_frames = 0
    max_tec = 0
    max_rec = 0
    start_ts = time.monotonic()

    print(f"[LOGGER] Port={port} @ {baud} bps")
    print(f"[LOGGER] CSV={csv_path}")
    print("[LOGGER] Recording CAN telemetry (Ctrl+C to stop)...")

    with (
        serial.Serial(port, baudrate=baud, timeout=0.2) as ser,
        csv_path.open("w", newline="", encoding="utf-8") as csv_file,
        raw_path.open("w", encoding="utf-8") as raw_file,
    ):
        writer = csv.writer(csv_file)
        writer.writerow(["timestamp", "ax_g", "ay_g", "az_g", "throttle_pct", "brake_pct", "rpm", "crash", "tec", "rec", "can_state"])

        try:
            while True:
                if duration_s is not None and (time.monotonic() - start_ts) >= duration_s:
                    break

                raw_line = ser.readline()
                if not raw_line:
                    continue

                line = raw_line.decode("utf-8", errors="replace").strip()
                if not line:
                    continue

                now_str = datetime.now().strftime("%H:%M:%S.%f")[:-3]
                raw_file.write(f"[{now_str}] {line}\n")
                print(f"[{now_str}] {line}")

                m = TELEMETRY_RE.search(line)
                if m:
                    ax, ay, az, ga, phanh, rpm, crash, tec, rec, st = m.groups()
                    writer.writerow([now_str, ax, ay, az, ga, phanh, rpm, crash, tec, rec, st])
                    total_frames += 1
                    if int(crash) == 1:
                        crash_frames += 1
                    max_tec = max(max_tec, int(tec))
                    max_rec = max(max_rec, int(rec))
        except KeyboardInterrupt:
            pass

    elapsed = time.monotonic() - start_ts
    print("\n CAN LOG SUMMARY ")
    print(f"  Duration      : {elapsed:.1f} s")
    print(f"  Frames Logged : {total_frames}")
    print(f"  Crash Frames  : {crash_frames}")
    print(f"  Max TEC / REC : {max_tec} / {max_rec}")
    print(f"  Saved CSV     : {csv_path}")
    print(f"  Saved Raw Log : {raw_path}")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="STM32 CAN Telemetry Logger (via Airbag USART1)")
    parser.add_argument("--port", help="Serial COM port (e.g. COM4)")
    parser.add_argument("--baud", type=int, default=115200, help="UART baudrate (default: 115200)")
    parser.add_argument("--out", default="logs", help="Output directory for CSV/raw logs (default: logs)")
    parser.add_argument("--duration", type=float, default=None, help="Optional capture duration in seconds")
    args = parser.parse_args()

    port = select_port(args.port)
    return run_logger(port, args.baud, Path(args.out), args.duration)


if __name__ == "__main__":
    sys.exit(main())
