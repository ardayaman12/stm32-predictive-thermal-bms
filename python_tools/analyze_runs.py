#!/usr/bin/env python3
"""
Compare experimental Hard vs Soft BMS HIL runs and compute performance metrics.

Usage:
    python analyze_runs.py hard.csv soft.csv
    python analyze_runs.py hard.csv soft.csv --limit 60.0 --v 11.9 --r 67.5
"""

import argparse
import os
import sys
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt


def compute_metrics(df: pd.DataFrame, label: str, tc_limit: float, p_max: float) -> dict:
    """Compute thermal safety, availability, energy, and timing metrics for one run."""
    t = df["t_s"].to_numpy(dtype=float)
    duty = df["duty"].to_numpy(dtype=float)
    ts = df["Ts"].to_numpy(dtype=float)
    tc_hat = df["Tc_hat"].to_numpy(dtype=float)
    sop_us = df["sop_us"].to_numpy(dtype=float) if "sop_us" in df.columns else np.zeros_like(t)
    link_us = df["link_us"].to_numpy(dtype=float) if "link_us" in df.columns else np.zeros_like(t)

    if len(t) > 1:
        dt = np.diff(t)
        dt = np.append(dt, float(np.median(dt)))
        dt = np.clip(dt, 0.0, 2.0)
    else:
        dt = np.array([0.1])

    # Cutoff mask (duty == 0)
    is_cut = duty <= 0.5
    cutoff_duration_s = float(np.sum(dt[is_cut]))

    # Count rising edges into cutoff state
    cut_edges = np.diff(is_cut.astype(int), prepend=0)
    cutoff_count = int(np.sum(cut_edges == 1))

    # Delivered thermal energy (Joules)
    power_w = (duty / 1000.0) * p_max
    energy_j = float(np.sum(power_w * dt))

    # Temperature safety metrics
    max_tc_hat = float(np.max(tc_hat))
    max_ts = float(np.max(ts))
    over_limit_mask = tc_hat > tc_limit
    over_limit_s = float(np.sum(dt[over_limit_mask]))

    # Timing metrics (consider non-zero entries where active, fallback to 0)
    sop_active = sop_us[sop_us > 0]
    link_active = link_us[link_us > 0]
    sop_mean = float(np.mean(sop_active)) if len(sop_active) > 0 else 0.0
    sop_max = float(np.max(sop_active)) if len(sop_active) > 0 else 0.0
    link_mean = float(np.mean(link_active)) if len(link_active) > 0 else 0.0
    link_max = float(np.max(link_active)) if len(link_active) > 0 else 0.0

    return {
        "mode": label,
        "duration_s": float(t[-1] - t[0]) if len(t) > 1 else 0.0,
        "cutoff_duration_s": cutoff_duration_s,
        "cutoff_count": cutoff_count,
        "energy_J": energy_j,
        "max_Tc_hat_C": max_tc_hat,
        "max_Ts_C": max_ts,
        "time_over_limit_s": over_limit_s,
        "mean_sop_us": sop_mean,
        "max_sop_us": sop_max,
        "mean_link_us": link_mean,
        "max_link_us": link_max,
    }


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Analyze and compare Hard vs Soft thermal BMS test logs."
    )
    parser.add_argument("hard_csv", help="CSV log from MODE_HARD run")
    parser.add_argument("soft_csv", help="CSV log from MODE_SOFT run")
    parser.add_argument("--limit", type=float, default=60.0, help="Tc limit in degC (default: 60.0)")
    parser.add_argument("--v", type=float, default=11.9, help="Supply voltage V (default: 11.9)")
    parser.add_argument("--r", type=float, default=67.5, help="Load resistance Ohm (default: 67.5)")
    parser.add_argument("--out-dir", default=".", help="Output directory (default: current dir)")
    args = parser.parse_args()

    df_hard = pd.read_csv(args.hard_csv, comment="#")
    df_soft = pd.read_csv(args.soft_csv, comment="#")

    p_max = (args.v ** 2) / args.r
    m_hard = compute_metrics(df_hard, "HARD", args.limit, p_max)
    m_soft = compute_metrics(df_soft, "SOFT", args.limit, p_max)

    df_metrics = pd.DataFrame([m_hard, m_soft])
    os.makedirs(args.out_dir, exist_ok=True)
    csv_out = os.path.join(args.out_dir, "metrikler.csv")
    df_metrics.to_csv(csv_out, index=False, float_format="%.3f")

    print("=== Hard vs Soft Benchmark Metrics ===")
    print(df_metrics.to_string(index=False))
    print(f"\n[INFO] Saved metrics table to {csv_out}")

    # 1. Time-series comparison plot (karsilastirma.png)
    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(11, 9), sharex=True,
                                        gridspec_kw={"height_ratios": [1.8, 1.1, 1.0]})

    ax1.plot(df_hard["t_s"], df_hard["Tc_hat"], label="Hard: Tc_hat", color="#d62728", linewidth=1.7)
    ax1.plot(df_hard["t_s"], df_hard["Ts"], label="Hard: Ts", color="#ff9896", linestyle="--", linewidth=1.2)
    ax1.plot(df_soft["t_s"], df_soft["Tc_hat"], label="Soft: Tc_hat", color="#1f77b4", linewidth=1.8)
    ax1.plot(df_soft["t_s"], df_soft["Ts"], label="Soft: Ts", color="#9edae5", linestyle="--", linewidth=1.2)
    ax1.axhline(args.limit, color="black", linestyle="--", linewidth=1.3, label=f"Tc Limit ({args.limit:.0f} C)")
    ax1.set_ylabel("Temperature (degC)")
    ax1.set_title("Experimental Hard Cutoff vs Predictive Soft Derating")
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="best", ncol=3)

    ax2.plot(df_hard["t_s"], df_hard["duty"] / 10.0, label="Hard PWM Duty (%)", color="#d62728", linewidth=1.5, alpha=0.85)
    ax2.plot(df_soft["t_s"], df_soft["duty"] / 10.0, label="Soft PWM Duty (%)", color="#1f77b4", linewidth=1.8)
    ax2.set_ylabel("PWM Duty (%)")
    ax2.set_ylim(-5, 108)
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="best")

    if "I_sop" in df_soft.columns:
        ax3.plot(df_soft["t_s"], df_soft["I_sop"] * 1000.0, label="Soft I_sop (mA)", color="#2ca02c", linewidth=1.6)
    if "I_meas" in df_soft.columns:
        ax3.plot(df_soft["t_s"], df_soft["I_meas"] * 1000.0, label="Soft I_meas (mA)", color="#1f77b4", linestyle="--", linewidth=1.2)
    if "I_meas" in df_hard.columns:
        ax3.plot(df_hard["t_s"], df_hard["I_meas"] * 1000.0, label="Hard I_meas (mA)", color="#d62728", alpha=0.6, linewidth=1.2)
    ax3.set_ylabel("Current (mA)")
    ax3.set_xlabel("Time (s)")
    ax3.grid(True, alpha=0.3)
    ax3.legend(loc="best")

    fig.tight_layout()
    comp_path = os.path.join(args.out_dir, "karsilastirma.png")
    fig.savefig(comp_path, dpi=150)
    plt.close(fig)
    print(f"[INFO] Saved comparison plot to {comp_path}")

    # 2. Bar chart summary plot (metrikler.png)
    fig, axes = plt.subplots(1, 4, figsize=(13, 4.2))
    bar_specs = [
        ("energy_J", "Delivered Energy (J)"),
        ("cutoff_duration_s", "Cutoff Duration (s)"),
        ("max_Tc_hat_C", "Max Tc_hat (degC)"),
        ("time_over_limit_s", "Time Over Limit (s)"),
    ]
    colors = ["#d62728", "#1f77b4"]
    labels = ["HARD", "SOFT"]

    for ax, (key, title) in zip(axes, bar_specs):
        vals = [m_hard[key], m_soft[key]]
        bars = ax.bar(labels, vals, color=colors, width=0.55)
        ax.set_title(title, fontsize=10)
        ax.grid(True, axis="y", alpha=0.3)
        if key == "max_Tc_hat_C":
            ax.axhline(args.limit, color="black", linestyle="--", linewidth=1.1)
        ymax = max(vals) if max(vals) > 0 else 1.0
        ax.set_ylim(0, ymax * 1.22)
        for bar, val in zip(bars, vals):
            ax.text(
                bar.get_x() + bar.get_width() / 2.0,
                val + ymax * 0.03,
                f"{val:.1f}",
                ha="center",
                va="bottom",
                fontsize=9,
                fontweight="bold",
            )

    fig.suptitle("Hard vs Soft Key Performance Metrics", fontsize=12, fontweight="bold")
    fig.tight_layout()
    met_path = os.path.join(args.out_dir, "metrikler.png")
    fig.savefig(met_path, dpi=150)
    plt.close(fig)
    print(f"[INFO] Saved metrics bar chart to {met_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
