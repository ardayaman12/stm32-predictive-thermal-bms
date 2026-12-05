#!/usr/bin/env python3
"""
Serial CSV logger for STM32 Thermal Predictive BMS HIL setup.

Usage:
    python log_serial.py COM5 kalibrasyon.csv
    python log_serial.py COM5 soft.csv --baud 115200
"""

import argparse
import sys
import time
import serial

EXPECTED_HEADER = "t_s,duty,Ts,Tc_hat,Ts_hat,I_sop,I_meas,sop_us,link_us,flag"
EXPECTED_COLS = len(EXPECTED_HEADER.split(","))


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Log CSV telemetry from STM32 USART2 to file."
    )
    parser.add_argument("port", help="Serial port name (e.g. COM5 or /dev/ttyUSB0)")
    parser.add_argument("output", help="Output CSV filename (e.g. kalibrasyon.csv)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    args = parser.parse_args()

    print(f"[INFO] Opening {args.port} at {args.baud} bps -> {args.output}")
    print("[INFO] Press Ctrl+C to stop logging.")

    header_written = False
    row_count = 0
    last_print = 0.0

    try:
        ser = serial.Serial(args.port, args.baud, timeout=1.0)
    except serial.SerialException as exc:
        print(f"[ERROR] Could not open serial port {args.port}: {exc}", file=sys.stderr)
        return 1

    try:
        with ser, open(args.output, "w", encoding="utf-8", newline="\n") as f_out:
            while True:
                raw = ser.readline()
                if not raw:
                    continue

                line = raw.decode("utf-8", errors="replace").strip()
                if not line:
                    continue

                # Print MCU info lines starting with '#' and do not save to CSV
                if line.startswith("#"):
                    print(f"[MCU] {line}")
                    continue

                # Write CSV header only once
                if line.startswith("t_s,"):
                    if not header_written:
                        f_out.write(line + "\n")
                        f_out.flush()
                        header_written = True
                        print(f"[INFO] CSV header written: {line}")
                    else:
                        print("[INFO] Duplicate CSV header skipped.")
                    continue

                # Validate numeric telemetry rows
                parts = line.split(",")
                if len(parts) != EXPECTED_COLS:
                    print(f"[WARN] Ignored malformed line: {line}")
                    continue

                try:
                    t_val = float(parts[0])
                    duty_val = int(parts[1])
                    ts_val = float(parts[2])
                    tc_val = float(parts[3])
                    flag_val = int(parts[9])
                except ValueError:
                    print(f"[WARN] Ignored non-numeric line: {line}")
                    continue

                if not header_written:
                    f_out.write(EXPECTED_HEADER + "\n")
                    header_written = True
                    print("[INFO] Auto-inserted CSV header.")

                f_out.write(line + "\n")
                row_count += 1

                if (row_count % 10) == 0:
                    f_out.flush()

                now = time.monotonic()
                if (now - last_print) >= 1.0:
                    print(
                        f"[DATA] rows={row_count:5d} | t={t_val:6.1f}s | "
                        f"duty={duty_val:4d} | Ts={ts_val:5.2f}C | "
                        f"Tc_hat={tc_val:5.2f}C | flag={flag_val}"
                    )
                    last_print = now

    except KeyboardInterrupt:
        print(f"\n[INFO] Logging stopped by user. Total rows saved: {row_count}")
    except serial.SerialException as exc:
        print(f"\n[ERROR] Serial error: {exc}", file=sys.stderr)
        return 1

    return 0


if __name__ == "__main__":
    sys.exit(main())
