#!/usr/bin/env python3
"""
Two-node thermal RC parameter identification using ZOH discretization and least squares.

Model:
    Cc * dTc/dt = P - (Tc - Ts) / Rcs
    Cs * dTs/dt = (Tc - Ts) / Rcs - (Ts - Tamb) / Rsa

Usage:
    python fit_model.py kalibrasyon.csv --v 11.9 --r 67.5
"""

import argparse
import json
import sys
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from scipy.linalg import expm
from scipy.optimize import least_squares


def build_continuous_matrices(cc: float, cs: float, rcs: float, rsa: float):
    """Build continuous-time state-space matrices for x = [Tc - Tamb, Ts - Tamb]^T."""
    a_mat = np.array(
        [
            [-1.0 / (cc * rcs), 1.0 / (cc * rcs)],
            [1.0 / (cs * rcs), -(1.0 / rcs + 1.0 / rsa) / cs],
        ],
        dtype=float,
    )
    b_vec = np.array([[1.0 / cc], [0.0]], dtype=float)
    return a_mat, b_vec


def zoh_discretize(a_mat: np.ndarray, b_vec: np.ndarray, dt: float):
    """Exact Zero-Order Hold (ZOH) discretization via matrix exponential."""
    n = a_mat.shape[0]
    m = b_vec.shape[1]
    aug = np.zeros((n + m, n + m), dtype=float)
    aug[:n, :n] = a_mat * dt
    aug[:n, n:] = b_vec * dt
    em = expm(aug)
    return em[:n, :n], em[:n, n:].ravel()


def simulate_zoh(params: np.ndarray, t_arr: np.ndarray, p_arr: np.ndarray, tamb: float, ts0: float):
    """Simulate two-node thermal model over t_arr with ZOH discretization."""
    cc, cs, rcs, rsa = params
    a_mat, b_vec = build_continuous_matrices(cc, cs, rcs, rsa)

    n_pts = len(t_arr)
    tc_out = np.empty(n_pts, dtype=float)
    ts_out = np.empty(n_pts, dtype=float)

    x = np.array([ts0 - tamb, ts0 - tamb], dtype=float)
    tc_out[0] = tamb + x[0]
    ts_out[0] = tamb + x[1]

    dt_arr = np.diff(t_arr)
    dt_mean = float(np.median(dt_arr))
    uniform_dt = np.all(np.abs(dt_arr - dt_mean) < 0.02)

    if uniform_dt and dt_mean > 0.0:
        ad, bd = zoh_discretize(a_mat, b_vec, dt_mean)
        for k in range(n_pts - 1):
            x = ad @ x + bd * p_arr[k]
            tc_out[k + 1] = tamb + x[0]
            ts_out[k + 1] = tamb + x[1]
    else:
        for k in range(n_pts - 1):
            dt = float(dt_arr[k])
            if dt <= 0.0:
                dt = 0.1
            ad, bd = zoh_discretize(a_mat, b_vec, dt)
            x = ad @ x + bd * p_arr[k]
            tc_out[k + 1] = tamb + x[0]
            ts_out[k + 1] = tamb + x[1]

    return tc_out, ts_out


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Fit 2-node thermal RC model from calibration CSV."
    )
    parser.add_argument("csv_file", help="Calibration CSV file (e.g. kalibrasyon.csv)")
    parser.add_argument("--v", type=float, required=True, help="Measured supply voltage (V)")
    parser.add_argument("--r", type=float, required=True, help="Measured load resistance (Ohm)")
    parser.add_argument("--tamb", type=float, default=None, help="Override ambient temp (degC)")
    parser.add_argument("--out", default="params.json", help="Output JSON file (default: params.json)")
    parser.add_argument("--plot", default="fit.png", help="Output plot file (default: fit.png)")
    args = parser.parse_args()

    df = pd.read_csv(args.csv_file, comment="#")
    required_cols = {"t_s", "duty", "Ts"}
    if not required_cols.issubset(df.columns):
        print(f"[ERROR] CSV missing required columns: {required_cols - set(df.columns)}", file=sys.stderr)
        return 1

    t_arr = df["t_s"].to_numpy(dtype=float)
    duty_arr = df["duty"].to_numpy(dtype=float)
    ts_meas = df["Ts"].to_numpy(dtype=float)

    p_max = (args.v ** 2) / args.r
    i_max = args.v / args.r
    p_arr = (duty_arr / 1000.0) * p_max

    if args.tamb is not None:
        tamb = float(args.tamb)
    else:
        n_init = min(10, len(ts_meas))
        tamb = float(np.mean(ts_meas[:n_init]))
    ts0 = float(ts_meas[0])

    # Estimate rough initial Rsa from peak temperature rise
    delta_t_max = max(float(np.max(ts_meas) - tamb), 5.0)
    rsa_guess = max(delta_t_max / max(p_max, 0.1), 5.0)

    # Multi-start initial guesses to avoid local minima
    init_guesses = [
        np.array([9.0, 3.0, 2.0, rsa_guess], dtype=float),
        np.array([5.0, 2.0, 1.0, rsa_guess * 1.1], dtype=float),
        np.array([15.0, 5.0, 4.0, rsa_guess * 0.9], dtype=float),
    ]
    lb = np.array([0.2, 0.1, 0.05, 1.0], dtype=float)
    ub = np.array([500.0, 500.0, 100.0, 200.0], dtype=float)

    def residuals(theta):
        _, ts_sim = simulate_zoh(theta, t_arr, p_arr, tamb, ts0)
        return ts_sim - ts_meas

    best_res = None
    for x0 in init_guesses:
        x0_clipped = np.clip(x0, lb + 1e-3, ub - 1e-3)
        res = least_squares(
            residuals,
            x0_clipped,
            bounds=(lb, ub),
            method="trf",
            ftol=1e-10,
            xtol=1e-10,
            gtol=1e-10,
            max_nfev=600,
        )
        if best_res is None or res.cost < best_res.cost:
            best_res = res

    cc, cs, rcs, rsa = [float(v) for v in best_res.x]
    tc_fit, ts_fit = simulate_zoh(best_res.x, t_arr, p_arr, tamb, ts0)

    err = ts_meas - ts_fit
    rmse = float(np.sqrt(np.mean(err ** 2)))
    mae = float(np.mean(np.abs(err)))
    ss_res = float(np.sum(err ** 2))
    ss_tot = float(np.sum((ts_meas - np.mean(ts_meas)) ** 2))
    r2 = 1.0 - (ss_res / ss_tot) if ss_tot > 0.0 else 1.0

    # Compute continuous eigenvalues and thermal time constants
    a_mat, _ = build_continuous_matrices(cc, cs, rcs, rsa)
    eigs = np.sort(np.real(np.linalg.eigvals(a_mat)))  # Most negative first
    tau_fast = float(-1.0 / eigs[0])
    tau_slow = float(-1.0 / eigs[1])

    print("=== Two-Node Thermal Model Identification ===")
    print(f"V_SUPPLY   = {args.v:.4f} V")
    print(f"R_LOAD     = {args.r:.4f} Ohm")
    print(f"P_MAX_W    = {p_max:.4f} W  (I_MAX = {i_max:.4f} A)")
    print(f"T_amb      = {tamb:.2f} degC")
    print(f"Cc         = {cc:.4f} J/K")
    print(f"Cs         = {cs:.4f} J/K")
    print(f"Rcs        = {rcs:.4f} K/W")
    print(f"Rsa        = {rsa:.4f} K/W")
    print(f"tau_fast   = {tau_fast:.2f} s")
    print(f"tau_slow   = {tau_slow:.2f} s")
    print(f"RMSE       = {rmse:.4f} degC | MAE = {mae:.4f} degC | R^2 = {r2:.6f}")

    out_data = {
        "V_SUPPLY": args.v,
        "R_LOAD": args.r,
        "P_MAX_W": p_max,
        "I_MAX": i_max,
        "CC": cc,
        "CS": cs,
        "RCS": rcs,
        "RSA": rsa,
        "TAMB_C": tamb,
        "TAU_FAST_S": tau_fast,
        "TAU_SLOW_S": tau_slow,
        "RMSE_C": rmse,
        "MAE_C": mae,
        "R2": r2,
    }
    with open(args.out, "w", encoding="utf-8") as f_json:
        json.dump(out_data, f_json, indent=2)
    print(f"[INFO] Saved parameters to {args.out}")

    # Plot fit results
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 7), sharex=True,
                                   gridspec_kw={"height_ratios": [2.2, 1.0]})

    ax1.plot(t_arr, ts_meas, label="Measured Ts (NTC)", color="#1f77b4", linewidth=1.6, alpha=0.85)
    ax1.plot(t_arr, ts_fit, label="Model Ts_hat (ZOH)", color="#d62728", linestyle="--", linewidth=1.6)
    ax1.plot(t_arr, tc_fit, label="Model Tc_hat (Core)", color="#ff7f0e", linestyle="-.", linewidth=1.4)
    ax1.set_ylabel("Temperature (degC)")
    ax1.set_title(
        f"Thermal Model Fit (RMSE={rmse:.3f} C, Cc={cc:.2f}, Cs={cs:.2f}, "
        f"Rcs={rcs:.2f}, Rsa={rsa:.2f})"
    )
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="best")

    ax2.plot(t_arr, err, label="Residual (Ts - Ts_hat)", color="#2ca02c", linewidth=1.2)
    ax2.axhline(0.0, color="black", linewidth=0.8, linestyle=":")
    ax2.set_ylabel("Error (degC)")
    ax2.set_xlabel("Time (s)")
    ax2.grid(True, alpha=0.3)
    ax2_r = ax2.twinx()
    ax2_r.plot(t_arr, duty_arr / 10.0, label="PWM Duty (%)", color="#7f7f7f", alpha=0.5, linewidth=1.0)
    ax2_r.set_ylabel("Duty (%)")
    ax2_r.set_ylim(-5, 110)

    lines1, labels1 = ax2.get_legend_handles_labels()
    lines2, labels2 = ax2_r.get_legend_handles_labels()
    ax2.legend(lines1 + lines2, labels1 + labels2, loc="upper right")

    fig.tight_layout()
    fig.savefig(args.plot, dpi=150)
    plt.close(fig)
    print(f"[INFO] Saved fit plot to {args.plot}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
