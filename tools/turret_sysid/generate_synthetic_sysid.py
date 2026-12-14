#!/usr/bin/env python3
"""
Generates a realistic synthetic SysId CSV matching TurretSysIdOpMode output format,
including quasi-static ramps, multi-amplitude dynamic steps, and a frequency chirp,
with known ground-truth (kS, kV, kA, L), 4 staggered analog pots, gear backlash, and ADC noise.
"""

import argparse
from pathlib import Path
import numpy as np
import pandas as pd


def simulate_pot_voltages(angle_rad: np.ndarray, gear_ratio: float, rng: np.random.Generator) -> np.ndarray:
    """Simulates 4 staggered 3.3V potentiometers spaced 90 deg apart on the servo shaft."""
    v_min, v_max = 0.08, 3.22
    dz_low, dz_high = 0.03, 0.97
    active_span = 2.0 * np.pi
    offsets = np.array([0.0, np.pi / 2.0, np.pi, 1.5 * np.pi])
    phases = angle_rad[:, None] * gear_ratio + offsets[None, :]
    wrapped = np.mod(phases, 2.0 * np.pi)
    u = wrapped / active_span
    volts = v_min + u * (v_max - v_min) + rng.normal(0.0, 0.005, size=u.shape)
    # Force deadzone edge near wrap seam
    in_dz = (u < dz_low) | (u > dz_high)
    volts[in_dz] = np.where(u[in_dz] < dz_low, v_min, v_max)
    return np.clip(volts, 0.0, 3.3)


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate synthetic turret SysId CSV")
    parser.add_argument("--out", default="sample_sysid.csv", help="Output CSV path")
    parser.add_argument("--dt", type=float, default=0.015, help="Sample period in seconds")
    parser.add_argument("--seed", type=int, default=42, help="RNG seed")
    args = parser.parse_args()

    rng = np.random.default_rng(args.seed)
    dt = args.dt

    # Ground-truth nonlinear delayed plant
    ks_true = 0.065
    kv_true = 0.145
    ka_true = 0.028
    delay_true = 0.030  # 2 ticks at 15 ms
    backlash = 0.014
    gear_ratio = 230.0 / 58.0

    # Build excitation schedule matching TurretSysIdOpMode
    segments = []
    # 1. Quasi-static ramps
    t_r = np.arange(0.0, 3.0, dt)
    segments.append(("ramp_pos", np.minimum(0.55, 0.18 * t_r)))
    segments.append(("ramp_neg", -np.minimum(0.55, 0.18 * t_r)))

    # 2. Dynamic step pulses
    for amp in [0.25, -0.25, 0.45, -0.45, 0.70, -0.70]:
        t_s = np.arange(0.0, 0.60, dt)
        cmd = np.where(t_s < 0.08, 0.0, amp)
        segments.append(("step_pos" if amp > 0 else "step_neg", cmd))
        segments.append(("step_settle", np.zeros(int(round(0.25 / dt)))))

    # 3. Sine chirp 0.35 Hz -> 3.8 Hz
    t_c = np.arange(0.0, 5.0, dt)
    f_c = 0.35 + 0.69 * t_c
    segments.append(("chirp", 0.42 * np.sin(2.0 * np.pi * f_c * t_c)))

    delay_steps = int(round(delay_true / dt))
    cmd_queue = [0.0] * max(1, delay_steps)

    theta_motor = np.deg2rad(175.0)
    theta_out = theta_motor
    omega = 0.0

    rows = []
    t_global = 0.0
    substeps = 5
    h = dt / substeps

    for phase_name, cmds in segments:
        # Reset near center before each major test block
        if phase_name in ("ramp_neg", "chirp") or phase_name.startswith("step_"):
            if phase_name == "step_pos" or phase_name == "ramp_neg" or phase_name == "chirp":
                theta_motor = np.deg2rad(175.0)
                theta_out = theta_motor
                omega = 0.0
                cmd_queue = [0.0] * max(1, delay_steps)

        for u in cmds:
            u = float(np.clip(u, -1.0, 1.0))
            cmd_queue.append(u)
            u_del = cmd_queue.pop(0)

            for _ in range(substeps):
                if abs(omega) < 0.03:
                    if abs(u_del) <= ks_true:
                        drive_net = 0.0
                        omega = 0.0
                    else:
                        drive_net = u_del - np.sign(u_del) * ks_true
                else:
                    drive_net = u_del - np.sign(omega) * ks_true
                alpha = (drive_net - kv_true * omega) / ka_true
                omega += alpha * h
                theta_motor += omega * h

            # Gear backlash hysteresis on output angle
            half_bl = 0.5 * backlash
            if theta_motor - theta_out > half_bl:
                theta_out = theta_motor - half_bl
            elif theta_motor - theta_out < -half_bl:
                theta_out = theta_motor + half_bl

            noisy_angle = theta_out + rng.normal(0.0, 0.0025)
            noisy_vel = omega + rng.normal(0.0, 0.03)
            rows.append((t_global, phase_name, u, noisy_angle, noisy_vel))
            t_global += dt

    df = pd.DataFrame(rows, columns=["timestamp_s", "phase", "cmd_u", "fused_angle_rad", "fused_vel_rad_s"])
    pot_v = simulate_pot_voltages(df["fused_angle_rad"].to_numpy(), gear_ratio, rng)
    for idx in range(4):
        df[f"raw_v{idx}"] = np.round(pot_v[:, idx], 4)
    df["active_sensors"] = 4
    df["battery_v"] = 12.6

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    df.to_csv(out_path, index=False, float_format="%.6f")
    print(
        f"Generated {len(df)} samples -> {out_path} | "
        f"Ground truth: kS={ks_true:.4f}, kV={kv_true:.4f}, kA={ka_true:.4f}, L={delay_true*1000:.1f} ms"
    )


if __name__ == "__main__":
    main()
