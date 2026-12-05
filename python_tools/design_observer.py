#!/usr/bin/env python3
"""
Luenberger observer design, stable SoP step sizing, C header generation,
and mismatched closed-loop Hard vs Soft simulation.

Usage:
    python design_observer.py params.json
    python design_observer.py params.json --limit 60.0 --header ../Core/Inc/model_params.h
"""

import argparse
import json
import os
import sys
import numpy as np
import matplotlib.pyplot as plt
from scipy.signal import place_poles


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


def select_stable_sop_dt(a_mat: np.ndarray, horizon_s: float) -> tuple:
    """Choose a clean Euler step size well below the stability limit 2/|lambda_max|."""
    eigs = np.linalg.eigvals(a_mat)
    max_abs_eig = float(np.max(np.abs(eigs)))
    dt_crit = 2.0 / max_abs_eig
    dt_safe_max = 0.35 * dt_crit

    candidates = [1.0, 0.5, 0.25, 0.2, 0.1, 0.05]
    sop_dt = candidates[-1]
    for cand in candidates:
        if cand <= dt_safe_max:
            sop_dt = cand
            break

    sop_steps = int(round(horizon_s / sop_dt))
    return sop_dt, sop_steps, dt_crit


def design_luenberger_gains(a_mat: np.ndarray, obs_dt: float, speedup: float = 3.0):
    """Design discrete Euler Luenberger gains L=[L1, L2]^T via pole placement."""
    a_euler = np.eye(2) + obs_dt * a_mat
    c_mat = np.array([[0.0, 1.0]], dtype=float)

    cont_eigs = np.sort(np.real(np.linalg.eigvals(a_mat)))
    desired_cont = speedup * cont_eigs
    desired_disc = np.exp(desired_cont * obs_dt)
    desired_disc = np.clip(desired_disc, 0.45, 0.9995)

    # Ensure strictly distinct poles for place_poles
    if abs(desired_disc[0] - desired_disc[1]) < 1e-4:
        desired_disc[0] = max(0.45, desired_disc[1] - 0.02)

    placed = place_poles(a_euler.T, c_mat.T, desired_disc)
    l_vec = placed.gain_matrix.ravel()
    cl_eigs = np.linalg.eigvals(a_euler - np.outer(l_vec, c_mat.ravel()))
    return float(l_vec[0]), float(l_vec[1]), cl_eigs


def sop_bisection(tc0: float, ts0: float, tamb: float, cc: float, cs: float,
                  rcs: float, rsa: float, i_max: float, r_ic: float,
                  tc_limit: float, sop_dt: float, sop_steps: int, sop_iter: int = 10) -> float:
    """MCU-identical forward Euler bisection SoP algorithm."""
    inv_cc = 1.0 / cc
    inv_cs = 1.0 / cs
    inv_rcs = 1.0 / rcs
    inv_rsa = 1.0 / rsa

    def is_safe(curr: float) -> bool:
        tc = tc0
        ts = ts0
        if tc > tc_limit:
            return False
        p = curr * curr * r_ic
        for _ in range(sop_steps):
            q_cs = (tc - ts) * inv_rcs
            q_sa = (ts - tamb) * inv_rsa
            tc += sop_dt * (p - q_cs) * inv_cc
            ts += sop_dt * (q_cs - q_sa) * inv_cs
            if tc > tc_limit:
                return False
        return True

    if is_safe(i_max):
        return i_max
    if not is_safe(0.0):
        return 0.0

    lo = 0.0
    hi = i_max
    for _ in range(sop_iter):
        mid = 0.5 * (lo + hi)
        if is_safe(mid):
            lo = mid
        else:
            hi = mid
    return lo


def simulate_closed_loop(mode: str, model_p: dict, plant_p: dict, l1: float, l2: float,
                         obs_dt: float, sop_dt: float, sop_steps: int,
                         tc_limit: float, hard_hyst: float = 2.0,
                         total_s: float = 840.0, tamb: float = 25.0,
                         noise_std: float = 0.15, seed: int = 42) -> dict:
    """Closed-loop Hard vs Soft simulation with plant-model mismatch and NTC noise."""
    rng = np.random.default_rng(seed)
    n_steps = int(round(total_s / obs_dt))

    t_arr = np.arange(n_steps, dtype=float) * obs_dt
    tc_true = np.zeros(n_steps)
    ts_true = np.zeros(n_steps)
    ts_meas = np.zeros(n_steps)
    tc_hat = np.zeros(n_steps)
    ts_hat = np.zeros(n_steps)
    duty_arr = np.zeros(n_steps)

    # Plant state (mismatched true thermal system)
    tc_p = tamb
    ts_p = tamb

    # Observer state (nominal identified model)
    tc_o = tamb
    ts_o = tamb
    ts_f = tamb

    p_max = (model_p["V_SUPPLY"] ** 2) / model_p["R_LOAD"]
    i_max = model_p["V_SUPPLY"] / model_p["R_LOAD"]
    r_ic = model_p["R_LOAD"]

    prev_duty = 0.0
    hard_cut = False

    # Sub-step plant integration for numerical accuracy
    sub_n = 10
    sub_dt = obs_dt / sub_n

    for k in range(n_steps):
        # 1. Advance true plant with previous step power
        p_prev = (prev_duty / 1000.0) * p_max
        for _ in range(sub_n):
            q_cs = (tc_p - ts_p) / plant_p["RCS"]
            q_sa = (ts_p - tamb) / plant_p["RSA"]
            tc_p += sub_dt * (p_prev - q_cs) / plant_p["CC"]
            ts_p += sub_dt * (q_cs - q_sa) / plant_p["CS"]

        # 2. Sensor measurement with Gaussian noise + 0.8/0.2 IIR filter
        y_raw = ts_p + float(rng.normal(0.0, noise_std))
        ts_f = 0.8 * ts_f + 0.2 * y_raw if k > 0 else y_raw

        # 3. Luenberger observer update (nominal model)
        q_cs_o = (tc_o - ts_o) / model_p["RCS"]
        q_sa_o = (ts_o - tamb) / model_p["RSA"]
        dtc_o = (p_prev - q_cs_o) / model_p["CC"]
        dts_o = (q_cs_o - q_sa_o) / model_p["CS"]
        err = ts_f - ts_o
        tc_o += obs_dt * dtc_o + l1 * err
        ts_o += obs_dt * dts_o + l2 * err

        # 4. Control law
        if mode == "hard":
            if (not hard_cut) and (ts_f >= tc_limit):
                hard_cut = True
            elif hard_cut and (ts_f <= (tc_limit - hard_hyst)):
                hard_cut = False
            duty = 0.0 if hard_cut else 1000.0
        else:
            i_sop = sop_bisection(
                tc_o, ts_o, tamb,
                model_p["CC"], model_p["CS"], model_p["RCS"], model_p["RSA"],
                i_max, r_ic, tc_limit, sop_dt, sop_steps, sop_iter=10
            )
            r = min(1.0, max(0.0, i_sop / i_max))
            duty = min(1000.0, round(r * r * 1000.0))

        tc_true[k] = tc_p
        ts_true[k] = ts_p
        ts_meas[k] = ts_f
        tc_hat[k] = tc_o
        ts_hat[k] = ts_o
        duty_arr[k] = duty
        prev_duty = duty

    return {
        "t": t_arr,
        "tc_true": tc_true,
        "ts_true": ts_true,
        "ts_meas": ts_meas,
        "tc_hat": tc_hat,
        "ts_hat": ts_hat,
        "duty": duty_arr,
    }


def write_model_params_header(header_path: str, params: dict, l1: float, l2: float,
                              obs_dt: float, horizon_s: float, sop_dt: float,
                              sop_steps: int, sop_iter: int, tc_limit: float) -> None:
    """Write updated Core/Inc/model_params.h with ASCII comments only."""
    content = f"""#ifndef MODEL_PARAMS_H
#define MODEL_PARAMS_H

/* Auto-generated by python_tools/design_observer.py */

/* Power stage parameters (measured desktop HIL setup) */
#define V_SUPPLY        {params['V_SUPPLY']:.4f}f
#define R_LOAD          {params['R_LOAD']:.4f}f
#define P_MAX_W         ((V_SUPPLY * V_SUPPLY) / R_LOAD)
#define I_MAX           (V_SUPPLY / R_LOAD)
#define R_IC            R_LOAD

/* Two-node thermal RC model parameters */
#define CC              {params['CC']:.4f}f   /* Core thermal capacitance (J/K) */
#define CS              {params['CS']:.4f}f   /* Surface thermal capacitance (J/K) */
#define RCS             {params['RCS']:.4f}f   /* Core-to-surface thermal resistance (K/W) */
#define RSA             {params['RSA']:.4f}f  /* Surface-to-ambient thermal resistance (K/W) */

/* Luenberger observer parameters (Euler discretization, 10 Hz) */
#define OBS_DT          {obs_dt:.4f}f      /* Observer step period (s) */
#define OBS_L1          {l1:.6f}f /* Core state observer gain */
#define OBS_L2          {l2:.6f}f  /* Surface state observer gain */

/* Predictive State-of-Power (SoP) bisection parameters */
#define SOP_HORIZON_S   {horizon_s:.1f}f    /* Prediction horizon (s) */
#define SOP_DT          {sop_dt:.4f}f      /* Forward simulation time step (s) */
#define SOP_STEPS       {sop_steps}       /* Number of forward simulation steps */
#define SOP_ITER        {sop_iter}        /* Bisection iterations */
#define TC_LIMIT_C      {tc_limit:.1f}f     /* Core temperature limit (degC) */

#endif /* MODEL_PARAMS_H */
"""
    os.makedirs(os.path.dirname(os.path.abspath(header_path)), exist_ok=True)
    with open(header_path, "w", encoding="utf-8", newline="\n") as f_hdr:
        f_hdr.write(content)


def print_scenario_table(v_supply: float, r_load: float, rcs: float, rsa: float,
                         tamb: float, tc_limit: float) -> None:
    """Print steady-state thermal scenarios for different resistors and Tc limits."""
    print("\n=== Resistor Scenario Table (V={:.2f}V, Tamb={:.1f}C, Tc_lim={:.1f}C) ===".format(
        v_supply, tamb, tc_limit))
    print(f"{'R_load(Ohm)':>11} | {'P_max(W)':>8} | {'Ts_ss(C)':>8} | {'Tc_ss(C)':>8} | {'Duty_ss(%)':>10}")
    print("-" * 57)

    r_list = sorted(set([47.0, 56.0, round(r_load, 2), 68.0, 82.0, 100.0]))
    for r_val in r_list:
        p_max = (v_supply ** 2) / r_val
        ts_ss = tamb + p_max * rsa
        tc_ss = tamb + p_max * (rcs + rsa)
        p_lim = max(0.0, (tc_limit - tamb) / (rcs + rsa))
        duty_ss = min(100.0, 100.0 * p_lim / p_max)
        mark = " *" if abs(r_val - r_load) < 0.05 else ""
        print(f"{r_val:11.2f} | {p_max:8.3f} | {ts_ss:8.2f} | {tc_ss:8.2f} | {duty_ss:9.1f}%{mark}")

    print("\n=== Core Limit Scenario Table (R={:.2f}Ohm, P_max={:.3f}W) ===".format(
        r_load, (v_supply ** 2) / r_load))
    print(f"{'Tc_lim(C)':>9} | {'P_ss(W)':>8} | {'I_ss(A)':>8} | {'Duty_ss(%)':>10} | {'Margin_100%':>11}")
    print("-" * 57)

    p_max = (v_supply ** 2) / r_load
    tc_100 = tamb + p_max * (rcs + rsa)
    for lim in [50.0, 55.0, 60.0, 65.0, 70.0]:
        p_ss = max(0.0, (lim - tamb) / (rcs + rsa))
        i_ss = np.sqrt(p_ss / r_load)
        duty_ss = min(100.0, 100.0 * p_ss / p_max)
        margin = lim - tc_100
        print(f"{lim:9.1f} | {p_ss:8.3f} | {i_ss:8.4f} | {duty_ss:9.1f}% | {margin:+10.2f}C")


def main() -> int:
    script_dir = os.path.dirname(os.path.abspath(__file__))
    default_header = os.path.normpath(os.path.join(script_dir, "..", "Core", "Inc", "model_params.h"))

    parser = argparse.ArgumentParser(
        description="Design Luenberger observer, update model_params.h, and simulate Hard vs Soft."
    )
    parser.add_argument("params_json", nargs="?", default="params.json",
                        help="Path to params.json from fit_model.py (default: params.json)")
    parser.add_argument("--header", default=default_header,
                        help="Target model_params.h path (default: ../Core/Inc/model_params.h)")
    parser.add_argument("--no-update", action="store_true",
                        help="Do not overwrite model_params.h")
    parser.add_argument("--limit", type=float, default=60.0, help="Tc limit in degC (default: 60.0)")
    parser.add_argument("--dt", type=float, default=0.1, help="Observer dt in s (default: 0.1)")
    parser.add_argument("--horizon", type=float, default=300.0, help="SoP horizon in s (default: 300.0)")
    parser.add_argument("--speedup", type=float, default=3.0, help="Observer pole speedup factor (default: 3.0)")
    parser.add_argument("--plot", default="simulasyon.png", help="Output simulation plot (default: simulasyon.png)")
    args = parser.parse_args()

    with open(args.params_json, "r", encoding="utf-8") as f_in:
        params = json.load(f_in)

    cc = float(params["CC"])
    cs = float(params["CS"])
    rcs = float(params["RCS"])
    rsa = float(params["RSA"])
    v_supply = float(params["V_SUPPLY"])
    r_load = float(params["R_LOAD"])
    tamb = float(params.get("TAMB_C", 25.0))

    a_mat, _ = build_continuous_matrices(cc, cs, rcs, rsa)
    l1, l2, cl_eigs = design_luenberger_gains(a_mat, args.dt, speedup=args.speedup)
    sop_dt, sop_steps, dt_crit = select_stable_sop_dt(a_mat, args.horizon)

    print("=== Luenberger Observer & SoP Design ===")
    print(f"OBS_DT     = {args.dt:.4f} s")
    print(f"OBS_L1     = {l1:.6f}")
    print(f"OBS_L2     = {l2:.6f}")
    print(f"CL eigs    = {np.round(np.real(cl_eigs), 6)} (|z| < 1: {np.all(np.abs(cl_eigs) < 1.0)})")
    print(f"Euler crit = {dt_crit:.3f} s -> selected SOP_DT = {sop_dt:.4f} s, SOP_STEPS = {sop_steps}")

    print_scenario_table(v_supply, r_load, rcs, rsa, tamb, args.limit)

    if not args.no_update:
        write_model_params_header(
            args.header, params, l1, l2, args.dt, args.horizon, sop_dt, sop_steps, 10, args.limit
        )
        print(f"\n[INFO] Updated STM32 header: {args.header}")

    # Closed-loop robustness test: +/-10-15% plant-model mismatch + NTC noise
    plant_mismatch = {
        "CC": cc * 1.12,    # +12% core capacitance
        "CS": cs * 0.90,    # -10% surface capacitance
        "RCS": rcs * 1.15,  # +15% internal thermal resistance
        "RSA": rsa * 0.90,  # -10% ambient resistance
    }
    print("\n=== Closed-Loop Mismatch Simulation (+12% Cc, -10% Cs, +15% Rcs, -10% Rsa, sigma=0.15C) ===")
    sim_hard = simulate_closed_loop(
        "hard", params, plant_mismatch, l1, l2, args.dt, sop_dt, sop_steps,
        tc_limit=args.limit, tamb=tamb, noise_std=0.15, seed=42
    )
    sim_soft = simulate_closed_loop(
        "soft", params, plant_mismatch, l1, l2, args.dt, sop_dt, sop_steps,
        tc_limit=args.limit, tamb=tamb, noise_std=0.15, seed=42
    )

    p_max = (v_supply ** 2) / r_load
    for name, sim in [("HARD", sim_hard), ("SOFT", sim_soft)]:
        e_j = float(np.sum((sim["duty"] / 1000.0) * p_max * args.dt))
        cut_s = float(np.sum(sim["duty"] == 0.0) * args.dt)
        over_s = float(np.sum(sim["tc_true"] > args.limit) * args.dt)
        max_tc = float(np.max(sim["tc_true"]))
        obs_rmse = float(np.sqrt(np.mean((sim["tc_true"] - sim["tc_hat"]) ** 2)))
        print(
            f"  {name:4s}: max_Tc_true={max_tc:5.2f}C | over_limit={over_s:5.1f}s | "
            f"cutoff={cut_s:5.1f}s | energy={e_j:7.1f}J | Tc_obs_RMSE={obs_rmse:.3f}C"
        )

    # Save Hard vs Soft simulation comparison plot
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 7.5), sharex=True,
                                   gridspec_kw={"height_ratios": [1.8, 1.0]})

    ax1.plot(sim_hard["t"], sim_hard["tc_true"], label="Hard: Tc_true", color="#d62728", linewidth=1.7)
    ax1.plot(sim_hard["t"], sim_hard["ts_true"], label="Hard: Ts_true", color="#ff9896", linestyle="--", linewidth=1.2)
    ax1.plot(sim_soft["t"], sim_soft["tc_true"], label="Soft: Tc_true", color="#1f77b4", linewidth=1.8)
    ax1.plot(sim_soft["t"], sim_soft["tc_hat"], label="Soft: Tc_hat (Observer)", color="#2ca02c", linestyle=":", linewidth=1.5)
    ax1.axhline(args.limit, color="black", linestyle="--", linewidth=1.3, label=f"Tc Limit ({args.limit:.0f} C)")
    ax1.set_ylabel("Temperature (degC)")
    ax1.set_title("Closed-Loop Simulation with +/-10-15% Plant Mismatch & NTC Noise")
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="best", ncol=2)

    ax2.plot(sim_hard["t"], sim_hard["duty"] / 10.0, label="Hard PWM Duty (%)", color="#d62728", linewidth=1.5, alpha=0.85)
    ax2.plot(sim_soft["t"], sim_soft["duty"] / 10.0, label="Soft PWM Duty (%)", color="#1f77b4", linewidth=1.8)
    ax2.set_ylabel("PWM Duty (%)")
    ax2.set_xlabel("Time (s)")
    ax2.set_ylim(-5, 108)
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="best")

    fig.tight_layout()
    fig.savefig(args.plot, dpi=150)
    plt.close(fig)
    print(f"[INFO] Saved simulation plot to {args.plot}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
