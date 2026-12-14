#!/usr/bin/env python3
"""
Offline System Identification + Digital Twin Global Controller Optimizer for 4xCR Servo Turret.
1. Identifies (kS, kV, kA, L) from TurretSysIdOpMode CSV via derivative warm-start + output-error least_squares.
2. Builds a discrete digital twin including [-1, 1] saturation, delay L, friction kS, backlash, ADC noise,
   the mandatory 0.20s C1 NonlinearJumpRamp, and the 2-state delay-aware Kalman observer.
3. Optimizes PID + Feedforward via fixed-seed Differential Evolution + Nelder-Mead polish across 5/45/180 deg steps & sine tracking.
4. Computes Delay-Augmented Discrete LQR (DLQR) via scipy.linalg.solve_discrete_are as a comparison benchmark.
5. Exports robot-ready turret_servo_calib.json + diagnostic plots (sysid_fit.png, step_comparison.png).
"""

import argparse
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.linalg import expm, solve_discrete_are
from scipy.optimize import differential_evolution, least_squares, minimize
from scipy.signal import savgol_filter


@dataclass
class PlantModel:
    ks_pos: float
    kv_pos: float
    ka_pos: float
    ks_neg: float
    kv_neg: float
    ka_neg: float
    delay_sec: float

    @property
    def ks(self) -> float:
        return 0.5 * (self.ks_pos + self.ks_neg)

    @property
    def kv(self) -> float:
        return 0.5 * (self.kv_pos + self.kv_neg)

    @property
    def ka(self) -> float:
        return 0.5 * (self.ka_pos + self.ka_neg)


@dataclass
class CostWeights:
    itae: float = 2.0
    overshoot: float = 8.0
    du: float = 0.35
    settle: float = 1.5
    steady: float = 4.0


def extract_segments(df: pd.DataFrame) -> List[Tuple[str, np.ndarray, np.ndarray, np.ndarray]]:
    """Splits CSV into contiguous phase segments without cross-segment smoothing artifacts."""
    phases = df["phase"].astype(str).to_numpy()
    t = df["timestamp_s"].to_numpy(dtype=float)
    u = df["cmd_u"].to_numpy(dtype=float)
    ang = df["fused_angle_rad"].to_numpy(dtype=float)

    segments = []
    start = 0
    for i in range(1, len(df) + 1):
        if i == len(df) or phases[i] != phases[start] or (t[i] - t[i - 1]) > 0.12:
            if i - start >= 12:
                segments.append((phases[start], t[start:i], u[start:i], ang[start:i]))
            start = i
    return segments


def delayed_interp(t_seg: np.ndarray, u_seg: np.ndarray, delay: float) -> np.ndarray:
    return np.interp(t_seg - delay, t_seg, u_seg, left=u_seg[0], right=u_seg[-1])


def simulate_velocity_segment(
    t_seg: np.ndarray,
    u_seg: np.ndarray,
    omega0: float,
    ks_pos: float,
    kv_pos: float,
    ka_pos: float,
    ks_neg: float,
    kv_neg: float,
    ka_neg: float,
    delay: float,
) -> np.ndarray:
    """Forward-integrates velocity over a contiguous segment for output-error SysId."""
    u_del = delayed_interp(t_seg, u_seg, delay)
    omega = float(omega0)
    out = np.empty_like(t_seg)
    out[0] = omega
    for k in range(len(t_seg) - 1):
        dt = float(np.clip(t_seg[k + 1] - t_seg[k], 1e-4, 0.08))
        uk = float(u_del[k])
        sub = 2
        h = dt / sub
        for _ in range(sub):
            if abs(omega) < 0.03:
                ks = ks_pos if uk >= 0 else ks_neg
                kv = kv_pos if uk >= 0 else kv_neg
                ka = ka_pos if uk >= 0 else ka_neg
                if abs(uk) <= ks:
                    drive = 0.0
                    omega = 0.0
                else:
                    drive = uk - np.sign(uk) * ks
            else:
                ks = ks_pos if omega >= 0 else ks_neg
                kv = kv_pos if omega >= 0 else kv_neg
                ka = ka_pos if omega >= 0 else ka_neg
                drive = uk - np.sign(omega) * ks
            alpha = (drive - kv * omega) / max(1e-4, ka)
            omega += alpha * h
        out[k + 1] = omega
    return out


def identify_plant(df: pd.DataFrame, dt_nominal: float) -> Tuple[PlantModel, Dict[str, np.ndarray]]:
    """
    Two-stage SysId:
      Stage A: Savitzky-Golay derivative regression over delay grid L in [0, 0.08]s for warm start.
      Stage B: Output-error simulation least_squares directly on velocity trajectories.
    """
    segments = extract_segments(df)
    if not segments:
        raise ValueError("No valid contiguous segments >= 12 samples found in CSV.")

    # Compute smooth Savitzky-Golay velocity & acceleration per segment
    seg_data = []
    for name, t_s, u_s, a_s in segments:
        dt_seg = float(np.median(np.diff(t_s)))
        win = min(11, len(t_s) if len(t_s) % 2 == 1 else len(t_s) - 1)
        win = max(5, win)
        vel = savgol_filter(a_s, window_length=win, polyorder=3, deriv=1, delta=dt_seg)
        acc = savgol_filter(a_s, window_length=win, polyorder=3, deriv=2, delta=dt_seg)
        seg_data.append((name, t_s, u_s, a_s, vel, acc))

    # Stage A: Derivative regression warm-start across delay grid
    best_a_cost = np.inf
    best_a_params = np.array([0.06, 0.14, 0.025])
    best_delay = 0.02

    delays = np.arange(0.0, 0.081, 0.004)
    vel_all = np.concatenate([s[4] for s in seg_data])
    acc_all = np.concatenate([s[5] for s in seg_data])
    active_mask = (np.abs(vel_all) > 0.08) | (np.abs(acc_all) > 0.4)
    if np.sum(active_mask) < 20:
        active_mask = np.ones_like(vel_all, dtype=bool)

    for L in delays:
        u_del = np.concatenate([delayed_interp(s[1], s[2], L) for s in seg_data])
        v_m = vel_all[active_mask]
        a_m = acc_all[active_mask]
        u_m = u_del[active_mask]

        def res_a(p):
            ks, kv, ka = p
            pred_u = ks * np.tanh(v_m / 0.06) + kv * v_m + ka * a_m
            return pred_u - u_m

        sol = least_squares(
            res_a,
            x0=[0.06, 0.14, 0.025],
            bounds=([0.0, 0.01, 0.002], [0.40, 1.5, 0.50]),
            loss="soft_l1",
            f_scale=0.05,
        )
        cost = float(np.mean(sol.fun ** 2))
        if cost < best_a_cost:
            best_a_cost = cost
            best_a_params = sol.x
            best_delay = float(L)

    # Stage B: Output-error velocity simulation fit (jointly optimizing directional params & delay L)
    # Use grid over L around warm start (since delay is discrete/non-smooth w.r.t. step alignment) + continuous least_squares
    l_candidates = np.clip(
        np.unique(np.round(np.arange(max(0.0, best_delay - 0.024), min(0.085, best_delay + 0.025), 0.002), 4)),
        0.0,
        0.085,
    )
    x0_b = np.array([
        best_a_params[0], best_a_params[1], best_a_params[2],
        best_a_params[0], best_a_params[1], best_a_params[2],
    ])

    best_b_cost = np.inf
    best_b_sol = x0_b
    best_b_delay = best_delay

    for L in l_candidates:
        def res_b(p):
            errs = []
            for _, t_s, u_s, _, v_s, _ in seg_data:
                v_pred = simulate_velocity_segment(t_s, u_s, v_s[0], p[0], p[1], p[2], p[3], p[4], p[5], float(L))
                errs.append(v_pred - v_s)
            return np.concatenate(errs)

        sol_b = least_squares(
            res_b,
            x0=x0_b,
            bounds=([0.0, 0.01, 0.002, 0.0, 0.01, 0.002], [0.45, 1.5, 0.50, 0.45, 1.5, 0.50]),
            loss="soft_l1",
            f_scale=0.15,
            max_nfev=80,
        )
        rmse = float(np.sqrt(np.mean(sol_b.fun ** 2)))
        if rmse < best_b_cost:
            best_b_cost = rmse
            best_b_sol = sol_b.x
            best_b_delay = float(L)

    p = best_b_sol
    plant = PlantModel(
        ks_pos=float(p[0]), kv_pos=float(p[1]), ka_pos=float(p[2]),
        ks_neg=float(p[3]), kv_neg=float(p[4]), ka_neg=float(p[5]),
        delay_sec=float(best_b_delay),
    )

    # Compute predicted velocity traces for diagnostics
    t_all = np.concatenate([s[1] for s in seg_data])
    u_all = np.concatenate([s[2] for s in seg_data])
    v_pred_all = np.concatenate([
        simulate_velocity_segment(
            s[1], s[2], s[4][0],
            plant.ks_pos, plant.kv_pos, plant.ka_pos,
            plant.ks_neg, plant.kv_neg, plant.ka_neg,
            plant.delay_sec,
        )
        for s in seg_data
    ])

    diag = {
        "t": t_all,
        "u": u_all,
        "vel_meas": vel_all,
        "vel_pred": v_pred_all,
        "vel_rmse": float(np.sqrt(np.mean((v_pred_all - vel_all) ** 2))),
    }
    return plant, diag


class DigitalTwin:
    """Discrete-time turret digital twin mirroring Java Turret.java + NonlinearJumpRamp + Observer."""

    def __init__(self, plant: PlantModel, dt: float = 0.015, ramp_sec: float = 0.20,
                 backlash_rad: float = 0.015, noise_std: float = 0.004, seed: int = 27570):
        self.plant = plant
        self.dt = dt
        self.ramp_sec = ramp_sec
        self.backlash_rad = backlash_rad
        self.noise_std = noise_std
        self.rng = np.random.default_rng(seed)

    def simulate(
        self,
        ref_fn,
        total_sec: float,
        kp: float,
        ki: float,
        kd: float,
        k_dlqr: Optional[np.ndarray] = None,
        add_noise: bool = False,
    ) -> Dict[str, np.ndarray]:
        n = int(round(total_sec / self.dt))
        t_arr = np.arange(n) * self.dt
        theta_arr = np.zeros(n)
        ref_arr = np.zeros(n)
        ramp_arr = np.zeros(n)
        u_arr = np.zeros(n)
        vel_arr = np.zeros(n)

        delay_steps = max(1, int(round(self.plant.delay_sec / self.dt)))
        u_queue = [0.0] * delay_steps

        theta_motor = 0.0
        theta_out = 0.0
        omega = 0.0

        # Observer state matching TurretModels.Observer
        obs_ang = 0.0
        obs_vel = 0.0
        cov = np.diag([0.004 ** 2, 0.15])
        obs_cmd_hist = [0.0] * delay_steps

        # NonlinearJumpRamp state
        jump_thresh = np.deg2rad(5.0)
        ramp_active = False
        ramp_init = False
        ramp_start_ang = 0.0
        prev_raw_ref = 0.0
        ramp_elapsed = 0.0
        ramped_target = 0.0

        integral = 0.0
        prev_u = 0.0
        prev_ref_rate = 0.0
        int_limit = 0.20

        noise_seq = self.rng.normal(0.0, self.noise_std, size=n) if add_noise else np.zeros(n)

        for k in range(n):
            tk = t_arr[k]
            raw_ref, raw_rate = ref_fn(tk)
            ref_arr[k] = raw_ref

            meas_ang = theta_out + noise_seq[k]
            theta_arr[k] = theta_out
            vel_arr[k] = omega

            # Observer update (starting k > 0)
            if k > 0:
                u_obs_del = obs_cmd_hist[0]
                d_sign = 1 if abs(obs_vel) > 0.13 and obs_vel >= 0 or (abs(obs_vel) <= 0.13 and prev_u >= 0) else -1
                ks = self.plant.ks_pos if d_sign > 0 else self.plant.ks_neg
                kv = self.plant.kv_pos if d_sign > 0 else self.plant.kv_neg
                ka = self.plant.ka_pos if d_sign > 0 else self.plant.ka_neg
                tau = max(0.01, ka / max(1e-3, kv))
                drag = d_sign * (ks if abs(obs_vel) > 0.13 else min(ks, abs(prev_u)))

                decay = np.exp(-self.dt / tau)
                travel = tau * (1.0 - decay)
                ang_gain = (self.dt - travel) / max(1e-3, kv)
                rate_gain = (1.0 - decay) / max(1e-3, kv)

                obs_ang += travel * obs_vel + ang_gain * (u_obs_del - drag)
                obs_vel = decay * obs_vel + rate_gain * (u_obs_del - drag)

                F = np.array([[1.0, travel], [0.0, decay]])
                P_pred = F @ cov @ F.T + np.diag([0.00004 * self.dt, 0.65 * self.dt])
                r_var = max(0.002, self.noise_std) ** 2
                s_var = P_pred[0, 0] + r_var
                k0, k1 = P_pred[0, 0] / s_var, P_pred[1, 0] / s_var
                innov = np.clip(meas_ang - obs_ang, -0.25, 0.25)
                obs_ang += k0 * innov
                obs_vel += k1 * innov
                cov = P_pred - np.outer([k0, k1], P_pred[0, :])

            # Forced 0.20s NonlinearJumpRamp
            if not ramp_init:
                if abs(raw_ref - meas_ang) > jump_thresh:
                    ramp_active = True
                    ramp_start_ang = meas_ang
                    ramp_elapsed = 0.0
                prev_raw_ref = raw_ref
                ramp_init = True
            elif abs(raw_ref - prev_raw_ref) > jump_thresh:
                ramp_active = True
                ramp_start_ang = ramped_target
                ramp_elapsed = 0.0
            prev_raw_ref = raw_ref

            if ramp_active:
                ramp_elapsed += self.dt
                if ramp_elapsed >= self.ramp_sec:
                    ramp_active = False
                    ramped_target = raw_ref
                    ramped_rate = raw_rate
                else:
                    s = np.clip(ramp_elapsed / self.ramp_sec, 0.0, 1.0)
                    alpha = 0.5 * (1.0 - np.cos(np.pi * s))
                    d_alpha = (np.pi / (2.0 * self.ramp_sec)) * np.sin(np.pi * s)
                    delta = raw_ref - ramp_start_ang
                    ramped_target = ramp_start_ang + alpha * delta
                    ramped_rate = np.clip(d_alpha * delta + alpha * raw_rate, -10.0, 10.0)
            else:
                ramped_target = raw_ref
                ramped_rate = raw_rate

            ramp_arr[k] = ramped_target
            err = ramped_target - obs_ang
            ref_accel = np.clip((ramped_rate - prev_ref_rate) / self.dt, -40.0, 40.0)
            prev_ref_rate = ramped_rate

            ks_dir = self.plant.ks_pos if (ramped_rate + 3.3 * err) >= 0 else self.plant.ks_neg
            kv_dir = self.plant.kv_pos if (ramped_rate + 3.3 * err) >= 0 else self.plant.kv_neg
            ka_dir = self.plant.ka_pos if (ramped_rate + 3.3 * err) >= 0 else self.plant.ka_neg

            ff_fric = np.sign(ramped_rate + 3.3 * err) * ks_dir * np.clip(abs(ramped_rate + 3.3 * err) / 0.11, 0.0, 1.0)
            ff = ff_fric + kv_dir * ramped_rate + ka_dir * ref_accel

            if k_dlqr is not None:
                # Delay-augmented DLQR state error: [err_ang, err_vel, u_{k-1}, ..., u_{k-d}]
                state_vec = np.concatenate(([-err, obs_vel - ramped_rate], obs_cmd_hist[::-1]))
                u_raw = ff - float(np.dot(k_dlqr, state_vec))
            else:
                rate_err = obs_vel - ramped_rate
                base = kp * err - kd * rate_err + ff
                trial_i = np.clip(integral + ki * err * self.dt, -int_limit, int_limit)
                req = base + trial_i
                if (req <= 1.0 or trial_i <= integral) and (req >= -1.0 or trial_i >= integral):
                    integral = trial_i
                u_raw = base + integral

            max_step = (self.dt / self.ramp_sec) if ramp_active else (12.0 * self.dt)
            u_cmd = float(np.clip(u_raw, np.clip(prev_u - max_step, -1.0, 1.0), np.clip(prev_u + max_step, -1.0, 1.0)))
            prev_u = u_cmd
            u_arr[k] = u_cmd

            obs_cmd_hist.append(u_cmd)
            obs_cmd_hist.pop(0)

            # True plant update with sub-stepping
            u_queue.append(u_cmd)
            u_del = u_queue.pop(0)
            sub = 4
            h = self.dt / sub
            for _ in range(sub):
                if abs(omega) < 0.03:
                    ks = self.plant.ks_pos if u_del >= 0 else self.plant.ks_neg
                    kv = self.plant.kv_pos if u_del >= 0 else self.plant.kv_neg
                    ka = self.plant.ka_pos if u_del >= 0 else self.plant.ka_neg
                    if abs(u_del) <= ks:
                        drive = 0.0
                        omega = 0.0
                    else:
                        drive = u_del - np.sign(u_del) * ks
                else:
                    ks = self.plant.ks_pos if omega >= 0 else self.plant.ks_neg
                    kv = self.plant.kv_pos if omega >= 0 else self.plant.kv_neg
                    ka = self.plant.ka_pos if omega >= 0 else self.plant.ka_neg
                    drive = u_del - np.sign(omega) * ks
                omega += ((drive - kv * omega) / max(1e-4, ka)) * h
                theta_motor += omega * h

            half_bl = 0.5 * self.backlash_rad
            if theta_motor - theta_out > half_bl:
                theta_out = theta_motor - half_bl
            elif theta_motor - theta_out < -half_bl:
                theta_out = theta_motor + half_bl

        return {"t": t_arr, "theta": theta_arr, "ref": ref_arr, "ramp": ramp_arr, "u": u_arr, "vel": vel_arr}


def compute_dlqr(plant: PlantModel, dt: float) -> np.ndarray:
    """Computes Delay-Augmented Discrete LQR gain K using scipy.linalg.solve_discrete_are."""
    kv = plant.kv
    ka = plant.ka
    d = max(1, int(round(plant.delay_sec / dt)))

    Ac = np.array([[0.0, 1.0], [0.0, -kv / ka]])
    Bc = np.array([[0.0], [1.0 / ka]])
    M = np.zeros((3, 3))
    M[:2, :2] = Ac * dt
    M[:2, 2:3] = Bc * dt
    EM = expm(M)
    Ad = EM[:2, :2]
    Bd = EM[:2, 2:3]

    # Augmented state x_k = [theta_k, omega_k, u_{k-1}, ..., u_{k-d}]^T
    n_aug = 2 + d
    A_aug = np.zeros((n_aug, n_aug))
    B_aug = np.zeros((n_aug, 1))
    A_aug[:2, :2] = Ad
    A_aug[:2, 2 + d - 1] = Bd[:, 0]
    for i in range(1, d):
        A_aug[2 + i, 2 + i - 1] = 1.0
    B_aug[2, 0] = 1.0

    Q = np.zeros((n_aug, n_aug))
    Q[0, 0] = 45.0
    Q[1, 1] = 0.65
    for i in range(d):
        Q[2 + i, 2 + i] = 0.02
    R = np.array([[0.80]])

    P = solve_discrete_are(A_aug, B_aug, Q, R)
    K = np.linalg.solve(R + B_aug.T @ P @ B_aug, B_aug.T @ P @ A_aug)
    return K[0]


def evaluate_controller(twin: DigitalTwin, kp: float, ki: float, kd: float, weights: CostWeights,
                        k_dlqr: Optional[np.ndarray] = None, noisy: bool = False) -> Tuple[float, float]:
    """Evaluates controller across 5 deg, 45 deg, 180 deg steps and 0.5 Hz sine tracking."""
    step_degs = [5.0, 45.0, 180.0]
    total_cost = 0.0
    worst_steady = 0.0

    for deg in step_degs:
        target = np.deg2rad(deg)
        sim = twin.simulate(lambda t, tg=target: (tg, 0.0) if t >= 0.05 else (0.0, 0.0),
                            2.2, kp, ki, kd, k_dlqr=k_dlqr, add_noise=noisy)
        t = sim["t"]
        err = sim["ref"] - sim["theta"]
        active = t >= 0.05
        t_rel = t[active] - 0.05
        e_rel = err[active]

        itae = float(np.trapezoid(t_rel * np.abs(e_rel), t_rel) / max(0.05, target))
        overshoot = float(max(0.0, np.max(-e_rel)) / max(0.05, target))
        du_rms = float(np.sqrt(np.mean(np.diff(sim["u"]) ** 2)))
        steady = float(np.mean(np.abs(e_rel[-int(0.25 / twin.dt):])))
        worst_steady = max(worst_steady, steady)

        tol = max(np.deg2rad(1.5), 0.03 * target)
        outside = np.where(np.abs(e_rel) > tol)[0]
        settle = float(t_rel[outside[-1]]) if len(outside) > 0 and outside[-1] < len(t_rel) - 3 else (
            2.2 if len(outside) >= len(t_rel) - 3 else 0.0
        )

        total_cost += (
            weights.itae * itae
            + weights.overshoot * (overshoot + 4.0 * max(0.0, overshoot - 0.12) ** 2)
            + weights.du * du_rms
            + weights.settle * (settle / 2.2)
            + weights.steady * (steady / np.deg2rad(2.0))
        )

    # Smooth continuous tracking test (0.5 Hz, +-30 deg) -> checks phase lag / smoothness
    amp = np.deg2rad(30.0)
    freq = 2.0 * np.pi * 0.5
    sim_track = twin.simulate(
        lambda t: (amp * np.sin(freq * t), amp * freq * np.cos(freq * t)),
        2.5, kp, ki, kd, k_dlqr=k_dlqr, add_noise=noisy,
    )
    track_err = float(np.sqrt(np.mean((sim_track["ref"] - sim_track["theta"])[20:] ** 2)))
    total_cost += 2.5 * (track_err / np.deg2rad(3.0))

    return float(total_cost / 4.0), float(worst_steady)


def optimize_pid(twin: DigitalTwin, weights: CostWeights, seed: int) -> Tuple[np.ndarray, float, float]:
    bounds = [(0.15, 6.0), (0.0, 2.0), (0.0, 0.45)]

    def obj(x):
        cost, _ = evaluate_controller(twin, float(x[0]), float(x[1]), float(x[2]), weights, noisy=False)
        return cost

    de_res = differential_evolution(obj, bounds=bounds, seed=seed, maxiter=35, popsize=10, tol=1e-3, polish=False)
    nm_res = minimize(
        lambda x: obj(np.clip(x, [b[0] for b in bounds], [b[1] for b in bounds])),
        x0=de_res.x,
        method="Nelder-Mead",
        options={"maxiter": 120, "xatol": 1e-3, "fatol": 1e-4},
    )
    best_x = np.clip(nm_res.x, [b[0] for b in bounds], [b[1] for b in bounds])
    noisy_cost, steady_rad = evaluate_controller(
        twin, float(best_x[0]), float(best_x[1]), float(best_x[2]), weights, noisy=True
    )
    return best_x, float(noisy_cost), float(steady_rad)


def build_calib_json(plant: PlantModel, pid: np.ndarray, steady_rad: float, k_dlqr: np.ndarray,
                     base_json_path: Optional[str]) -> dict:
    if base_json_path and Path(base_json_path).is_file():
        doc = json.loads(Path(base_json_path).read_text(encoding="utf-8"))
    else:
        doc = {
            "version": 1,
            "kind": "biobuzz-turret-servo-calib",
            "hardwareCalibrated": False,
            "spanRad": float(np.deg2rad(352.0)),
            "forwardRad": float(np.deg2rad(176.0)),
            "sensorGearRatio": 230.0 / 58.0,
            "rightStopPhaseRad": 0.0,
            "sensors": [
                {
                    "name": f"ST{i+1}_A",
                    "vMin": 0.08,
                    "vMax": 3.22,
                    "activeSpanRad": float(2.0 * np.pi),
                    "deadzoneLowFrac": 0.03,
                    "deadzoneHighFrac": 0.97,
                    "polarity": 1,
                    "phaseOffsetRad": float(-i * np.pi / 2.0),
                    "noiseStdRad": 0.006,
                    "enabled": True,
                }
                for i in range(4)
            ],
            "servos": [
                {
                    "name": f"ST{i+1}",
                    "polarity": 1,
                    "neutralPos": 0.50,
                    "deadbandPos": 0.025,
                    "deadbandNeg": 0.025,
                    "gainScale": 1.0,
                    "backlashRad": 0.015,
                    "enabled": True,
                }
                for i in range(4)
            ],
        }

    doc["plant"] = {
        "kSPos": plant.ks_pos,
        "kVPos": plant.kv_pos,
        "kAPos": plant.ka_pos,
        "kSNeg": plant.ks_neg,
        "kVNeg": plant.kv_neg,
        "kANeg": plant.ka_neg,
        "delaySec": plant.delay_sec,
        "baselineScale": 0.85,
        "identified": True,
        "source": "python_sysid",
    }
    doc["controller"] = {
        "kP": float(pid[0]),
        "kI": float(pid[1]),
        "kD": float(pid[2]),
        "kFFS": plant.ks,
        "kFFV": plant.kv,
        "kFFA": plant.ka,
        "steadyErrorRad": float(steady_rad),
        "calibrated": True,
        "source": "python_de_opt",
        "dlqrGainK": [float(v) for v in k_dlqr],
    }
    return doc


def save_plots(out_dir: Path, diag: Dict[str, np.ndarray], twin: DigitalTwin,
               pid: np.ndarray, k_dlqr: np.ndarray) -> None:
    # 1. SysId fit plot
    fig, axes = plt.subplots(2, 1, figsize=(10, 6.5), sharex=False)
    t = diag["t"]
    axes[0].plot(t, diag["vel_meas"], label="Measured vel (rad/s)", alpha=0.75, lw=1.2)
    axes[0].plot(t, diag["vel_pred"], label="SysId model vel (rad/s)", lw=1.4, ls="--")
    axes[0].set_ylabel("Angular Velocity (rad/s)")
    axes[0].set_title(f"Turret Open-Loop SysId Fit (RMSE = {diag['vel_rmse']:.3f} rad/s)")
    axes[0].legend()
    axes[0].grid(True, alpha=0.3)

    resid = diag["vel_meas"] - diag["vel_pred"]
    axes[1].hist(resid, bins=40, color="#2a7fff", alpha=0.8)
    axes[1].set_xlabel("Velocity Residual (rad/s)")
    axes[1].set_ylabel("Count")
    axes[1].grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(out_dir / "sysid_fit.png", dpi=150)
    plt.close(fig)

    # 2. Step comparison plot (PID+FF vs Delay-Augmented DLQR)
    fig, axes = plt.subplots(3, 1, figsize=(10, 8.5), sharex=True)
    for ax, deg in zip(axes, [5.0, 45.0, 180.0]):
        target = np.deg2rad(deg)
        sim_pid = twin.simulate(lambda tk, tg=target: (tg, 0.0) if tk >= 0.05 else (0.0, 0.0),
                                2.0, float(pid[0]), float(pid[1]), float(pid[2]), add_noise=True)
        sim_lqr = twin.simulate(lambda tk, tg=target: (tg, 0.0) if tk >= 0.05 else (0.0, 0.0),
                                2.0, 0.0, 0.0, 0.0, k_dlqr=k_dlqr, add_noise=True)
        ax.plot(sim_pid["t"], np.rad2deg(sim_pid["ref"]), "k:", label="Raw Target")
        ax.plot(sim_pid["t"], np.rad2deg(sim_pid["ramp"]), "g--", alpha=0.7, label="0.2s C1 Ramp Ref")
        ax.plot(sim_pid["t"], np.rad2deg(sim_pid["theta"]), lw=1.8, label="Optimal PID+FF")
        ax.plot(sim_lqr["t"], np.rad2deg(sim_lqr["theta"]), lw=1.5, ls="-.", label="Delay-Aug DLQR")
        ax.set_ylabel(f"{deg:.0f} deg Step")
        ax.grid(True, alpha=0.3)
        ax.legend(loc="lower right", fontsize=8)
    axes[-1].set_xlabel("Time (s)")
    axes[0].set_title("Digital Twin Step Validation (with 0.20s Nonlinear Jump Ramp + Backlash + Delay + Noise)")
    fig.tight_layout()
    fig.savefig(out_dir / "step_comparison.png", dpi=150)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="Turret SysId + Digital Twin Optimal PID & DLQR")
    parser.add_argument("--csv", required=True, help="Path to TurretSysIdOpMode CSV")
    parser.add_argument("--out-dir", default="sysid_output", help="Output directory")
    parser.add_argument("--calib-json", default=None, help="Optional existing turret_servo_calib.json to merge")
    parser.add_argument("--dt", type=float, default=0.015, help="Control loop period (s)")
    parser.add_argument("--ramp-sec", type=float, default=0.20, help="Forced nonlinear jump ramp duration (s)")
    parser.add_argument("--backlash-rad", type=float, default=0.015, help="Gear backlash (rad)")
    parser.add_argument("--noise-std", type=float, default=0.004, help="Fused sensor noise std (rad)")
    parser.add_argument("--seed", type=int, default=27570, help="Deterministic optimizer seed")
    parser.add_argument("--w-itae", type=float, default=2.0)
    parser.add_argument("--w-overshoot", type=float, default=8.0)
    parser.add_argument("--w-du", type=float, default=0.35)
    parser.add_argument("--w-settle", type=float, default=1.5)
    parser.add_argument("--w-steady", type=float, default=4.0)
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    df = pd.read_csv(args.csv)
    plant, diag = identify_plant(df, args.dt)
    print(
        f"[SysId] kS+={plant.ks_pos:.4f}, kV+={plant.kv_pos:.4f}, kA+={plant.ka_pos:.4f} | "
        f"kS-={plant.ks_neg:.4f}, kV-={plant.kv_neg:.4f}, kA-={plant.ka_neg:.4f} | "
        f"L={plant.delay_sec*1000:.1f} ms | vel_RMSE={diag['vel_rmse']:.3f} rad/s"
    )

    weights = CostWeights(args.w_itae, args.w_overshoot, args.w_du, args.w_settle, args.w_steady)
    twin = DigitalTwin(plant, dt=args.dt, ramp_sec=args.ramp_sec,
                       backlash_rad=args.backlash_rad, noise_std=args.noise_std, seed=args.seed)

    pid, pid_cost, steady_rad = optimize_pid(twin, weights, args.seed)
    k_dlqr = compute_dlqr(plant, args.dt)
    dlqr_cost, dlqr_steady = evaluate_controller(twin, 0.0, 0.0, 0.0, weights, k_dlqr=k_dlqr, noisy=True)

    print(
        f"[Opt PID+FF] kP={pid[0]:.4f}, kI={pid[1]:.4f}, kD={pid[2]:.4f} | "
        f"cost={pid_cost:.4f}, max_steady={np.rad2deg(steady_rad):.2f} deg"
    )
    print(
        f"[DLQR Bench] K={np.round(k_dlqr, 4).tolist()} | "
        f"cost={dlqr_cost:.4f}, max_steady={np.rad2deg(dlqr_steady):.2f} deg"
    )

    calib_doc = build_calib_json(plant, pid, steady_rad, k_dlqr, args.calib_json)
    calib_path = out_dir / "turret_servo_calib.json"
    calib_path.write_text(json.dumps(calib_doc, indent=2), encoding="utf-8")

    report = {
        "sysid": {
            "kSPos": plant.ks_pos, "kVPos": plant.kv_pos, "kAPos": plant.ka_pos,
            "kSNeg": plant.ks_neg, "kVNeg": plant.kv_neg, "kANeg": plant.ka_neg,
            "delaySec": plant.delay_sec, "velRmseRadPerSec": diag["vel_rmse"],
        },
        "optimalPid": {
            "kP": float(pid[0]), "kI": float(pid[1]), "kD": float(pid[2]),
            "cost": pid_cost, "worstSteadyDeg": float(np.rad2deg(steady_rad)),
        },
        "dlqrBenchmark": {
            "gainK": [float(v) for v in k_dlqr],
            "cost": dlqr_cost, "worstSteadyDeg": float(np.rad2deg(dlqr_steady)),
        },
    }
    (out_dir / "optimization_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    save_plots(out_dir, diag, twin, pid, k_dlqr)
    print(f"[Saved] {calib_path}, sysid_fit.png, step_comparison.png")


if __name__ == "__main__":
    main()
