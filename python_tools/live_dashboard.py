#!/usr/bin/env python3
"""
Real-time 2-panel presentation dashboard for STM32 Thermal Predictive BMS HIL.

Usage:
    python live_dashboard.py COM5 --limit 60
    python live_dashboard.py COM5 --limit 60 --window 300 --save demo_run.csv
"""

import argparse
import collections
import sys
import threading
import serial
import matplotlib.pyplot as plt
import matplotlib.animation as animation

EXPECTED_HEADER = "t_s,duty,Ts,Tc_hat,Ts_hat,I_sop,I_meas,sop_us,link_us,flag"
FLAG_DERATE = 0x01
FLAG_NEAR_LIMIT = 0x02
FLAG_LINK_LOST = 0x04
FLAG_FAULT = 0x08


class SerialTelemetryReader:
    """Background serial reader storing recent telemetry in thread-safe deques."""

    def __init__(self, port: str, baud: int, maxlen: int, save_path: str = None):
        self.port = port
        self.baud = baud
        self.save_path = save_path
        self.lock = threading.Lock()
        self.stop_event = threading.Event()

        self.t_s = collections.deque(maxlen=maxlen)
        self.ts = collections.deque(maxlen=maxlen)
        self.tc_hat = collections.deque(maxlen=maxlen)
        self.duty_pct = collections.deque(maxlen=maxlen)

        self.latest = {
            "t_s": 0.0,
            "duty": 0,
            "Ts": 0.0,
            "Tc_hat": 0.0,
            "I_sop": 0.0,
            "sop_us": 0,
            "link_us": 0,
            "flag": 0,
            "has_data": False,
        }
        self._ser = None
        self._thread = None

    def start(self) -> None:
        self._ser = serial.Serial(self.port, self.baud, timeout=0.5)
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self.stop_event.set()
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass

    def _run(self) -> None:
        f_out = None
        header_written = False
        if self.save_path:
            f_out = open(self.save_path, "w", encoding="utf-8", newline="\n")

        try:
            while not self.stop_event.is_set():
                try:
                    raw = self._ser.readline()
                except serial.SerialException:
                    break
                if not raw:
                    continue

                line = raw.decode("utf-8", errors="replace").strip()
                if not line:
                    continue

                if line.startswith("#"):
                    print(f"[MCU] {line}")
                    continue

                if line.startswith("t_s,"):
                    if f_out and not header_written:
                        f_out.write(line + "\n")
                        f_out.flush()
                        header_written = True
                    # Clear rolling buffers on fresh run header
                    with self.lock:
                        self.t_s.clear()
                        self.ts.clear()
                        self.tc_hat.clear()
                        self.duty_pct.clear()
                    continue

                parts = line.split(",")
                if len(parts) != 10:
                    continue

                try:
                    t_val = float(parts[0])
                    duty_val = int(parts[1])
                    ts_val = float(parts[2])
                    tc_val = float(parts[3])
                    i_sop_val = float(parts[5])
                    sop_us_val = int(parts[7])
                    link_us_val = int(parts[8])
                    flag_val = int(parts[9])
                except ValueError:
                    continue

                if f_out:
                    if not header_written:
                        f_out.write(EXPECTED_HEADER + "\n")
                        header_written = True
                    f_out.write(line + "\n")
                    f_out.flush()

                with self.lock:
                    self.t_s.append(t_val)
                    self.ts.append(ts_val)
                    self.tc_hat.append(tc_val)
                    self.duty_pct.append(duty_val / 10.0)
                    self.latest.update(
                        {
                            "t_s": t_val,
                            "duty": duty_val,
                            "Ts": ts_val,
                            "Tc_hat": tc_val,
                            "I_sop": i_sop_val,
                            "sop_us": sop_us_val,
                            "link_us": link_us_val,
                            "flag": flag_val,
                            "has_data": True,
                        }
                    )
        finally:
            if f_out is not None:
                f_out.close()


def classify_status(latest: dict, limit_c: float) -> tuple:
    """Return (status_text, background_color) from live MCU flags and state."""
    if not latest["has_data"]:
        return "VERI BEKLENIYOR", "#555555"

    flag = latest["flag"]
    duty = latest["duty"]
    tc = latest["Tc_hat"]

    if (flag & FLAG_LINK_LOST) != 0:
        return "UART KOPTU - GUVENLI MOD", "#c62828"
    if (flag & FLAG_FAULT) != 0:
        return "ACIL DURDURMA - FAULT", "#8e0000"
    if ((flag & FLAG_NEAR_LIMIT) != 0) or (tc >= (limit_c - 2.0)):
        return "LIMIT YAKIN", "#e65100"
    if ((flag & FLAG_DERATE) != 0) or (duty < 995):
        return "SOFT DERATING", "#ef6c00"
    return "NORMAL", "#2e7d32"


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Live 2-panel presentation dashboard for STM32 Thermal BMS."
    )
    parser.add_argument("port", help="Serial port (e.g. COM5)")
    parser.add_argument("--limit", type=float, default=60.0, help="Tc limit line in degC (default: 60)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument("--window", type=float, default=300.0,
                        help="Rolling X-axis window in seconds (0 = show full run, default: 300)")
    parser.add_argument("--save", default=None, help="Optional CSV file path to record live stream")
    args = parser.parse_args()

    # Keep up to 15000 samples (25 minutes at 10 Hz)
    reader = SerialTelemetryReader(args.port, args.baud, maxlen=15000, save_path=args.save)
    try:
        reader.start()
    except serial.SerialException as exc:
        print(f"[ERROR] Failed to open {args.port}: {exc}", file=sys.stderr)
        return 1

    print(f"[INFO] Live dashboard connected to {args.port} (limit={args.limit:.1f} C)")

    fig, (ax_temp, ax_pwm) = plt.subplots(
        2, 1, figsize=(11, 7.2), sharex=True, gridspec_kw={"height_ratios": [1.8, 1.0]}
    )
    if fig.canvas.manager is not None:
        fig.canvas.manager.set_window_title("Thermal Predictive BMS - Live Dashboard")

    # Top panel: Ts, Tc_hat, limit line
    (line_ts,) = ax_temp.plot([], [], label="Ts (Yuzey NTC)", color="#1f77b4", linewidth=2.0)
    (line_tc,) = ax_temp.plot([], [], label="Tc_hat (Tahmini Cekirdek)", color="#ff7f0e", linewidth=2.2)
    ax_temp.axhline(args.limit, color="#d62728", linestyle="--", linewidth=1.8,
                    label=f"Limit ({args.limit:.0f} C)")
    ax_temp.set_ylabel("Sicaklik (C)", fontsize=11)
    ax_temp.set_ylim(15, max(75, args.limit + 15))
    ax_temp.grid(True, alpha=0.35)
    ax_temp.legend(loc="upper left", fontsize=10)
    title_obj = ax_temp.set_title("Thermal Predictive BMS HIL - Canli Izleme", fontsize=13, fontweight="bold")

    # Bottom panel: PWM Duty (%) + status badge
    (line_pwm,) = ax_pwm.plot([], [], label="PWM Duty (%)", color="#2ca02c", linewidth=2.2)
    ax_pwm.set_ylabel("PWM Duty (%)", fontsize=11)
    ax_pwm.set_xlabel("Zaman (s)", fontsize=11)
    ax_pwm.set_ylim(-5, 108)
    ax_pwm.grid(True, alpha=0.35)
    ax_pwm.legend(loc="upper left", fontsize=10)

    status_badge = ax_pwm.text(
        0.985,
        0.90,
        "VERI BEKLENIYOR",
        transform=ax_pwm.transAxes,
        ha="right",
        va="top",
        fontsize=12,
        fontweight="bold",
        color="white",
        bbox=dict(boxstyle="round,pad=0.45", facecolor="#555555", edgecolor="none", alpha=0.92),
    )

    def update(_frame):
        with reader.lock:
            t_data = list(reader.t_s)
            ts_data = list(reader.ts)
            tc_data = list(reader.tc_hat)
            pwm_data = list(reader.duty_pct)
            latest = dict(reader.latest)

        if t_data:
            line_ts.set_data(t_data, ts_data)
            line_tc.set_data(t_data, tc_data)
            line_pwm.set_data(t_data, pwm_data)

            t_now = t_data[-1]
            if args.window > 0 and t_now > args.window:
                ax_pwm.set_xlim(t_now - args.window, t_now + 2.0)
            else:
                ax_pwm.set_xlim(0.0, max(30.0, t_now + 2.0))

            t_min = min(min(ts_data[-300:]), min(tc_data[-300:]), 20.0)
            t_max = max(max(ts_data[-300:]), max(tc_data[-300:]), args.limit + 5.0)
            ax_temp.set_ylim(max(0.0, t_min - 3.0), t_max + 5.0)

            title_obj.set_text(
                f"Ts={latest['Ts']:.2f} C | Tc_hat={latest['Tc_hat']:.2f} C | "
                f"Duty={latest['duty'] / 10.0:.1f}% | I_sop={latest['I_sop'] * 1000.0:.1f} mA | "
                f"SoP={latest['sop_us']} us | Link={latest['link_us']} us"
            )

        st_text, st_color = classify_status(latest, args.limit)
        status_badge.set_text(st_text)
        status_badge.get_bbox_patch().set_facecolor(st_color)

        return line_ts, line_tc, line_pwm, status_badge, title_obj

    _ani = animation.FuncAnimation(
        fig, update, interval=150, blit=False, cache_frame_data=False
    )

    fig.tight_layout()
    try:
        plt.show()
    finally:
        reader.stop()

    return 0


if __name__ == "__main__":
    sys.exit(main())
