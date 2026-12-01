#!/usr/bin/env python3
"""Trajectory analysis and benchmarking tool for sml_arm.

Records live trajectories from ROS 2 (/joint_states or MoveIt /display_planned_path),
evaluates saved CSV/JSON trajectories offline, computes stepper motor RPM, acceleration,
jerk, and Jacobian singularity metrics (sigma_min, condition number), and exports
CSV time-series, JSON summaries, and matplotlib plots.
"""

import argparse
import csv
import json
import math
import os
import sys
import time
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

# Use non-interactive backend so headless/WSL2 runs always succeed.
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from arm_kinematics import (  # noqa: E402
    ARM_JOINTS,
    POSES,
    compute_jacobian,
    compute_segment_duration,
    find_calibration_profile,
)

# Default fallback hardware parameters (overridden by calibration_profile.json if found)
DEFAULT_GEAR_RATIOS: List[float] = [100.0, 80.0, 100.0, 50.0, 50.0, 50.0]
DEFAULT_PPR: List[int] = [1600, 1600, 1600, 1600, 1600, 1600]
DEFAULT_MAX_JERK: List[float] = [1.5, 1.2, 1.5, 2.5, 2.5, 2.5]


def load_hardware_specs(
    gear_override: Optional[Sequence[float]] = None,
) -> Dict[str, List[float]]:
    """Load gear ratios, PPR, max vel (rad/s), and max accel (rad/s^2) from calibration_profile.json."""
    gears = list(DEFAULT_GEAR_RATIOS)
    pprs = list(DEFAULT_PPR)
    max_vel = [math.radians(v) for v in (25.0, 20.0, 25.0, 40.0, 40.0, 40.0)]
    max_acc = [math.radians(a) for a in (17.75, 15.0, 17.75, 30.0, 30.0, 30.0)]
    max_jerk = list(DEFAULT_MAX_JERK)

    cal_path = find_calibration_profile()
    if cal_path and os.path.isfile(cal_path):
        try:
            with open(cal_path, 'r', encoding='utf-8') as f:
                joints = json.load(f).get('joints', {})
            for idx in range(6):
                entry = joints.get(str(idx + 1), {})
                if 'GEAR' in entry:
                    gears[idx] = float(entry['GEAR'])
                if 'PPR' in entry:
                    pprs[idx] = int(round(float(entry['PPR'])))
                if 'SPEED' in entry:
                    max_vel[idx] = math.radians(float(entry['SPEED']))
                if 'ACCEL' in entry:
                    max_acc[idx] = math.radians(float(entry['ACCEL']))
        except Exception:
            pass

    if gear_override is not None:
        if len(gear_override) != 6:
            raise ValueError('--gear-ratios requires exactly 6 values')
        gears = [float(g) for g in gear_override]

    return {
        'gear_ratios': gears,
        'ppr': [float(p) for p in pprs],
        'max_vel_rad_s': max_vel,
        'max_acc_rad_s2': max_acc,
        'max_jerk_rad_s3': max_jerk,
    }


def _smooth_series(data: np.ndarray, window: int) -> np.ndarray:
    """Apply zero-phase centered moving average along axis 0 to reduce finite-diff noise."""
    if window <= 1 or data.shape[0] < window:
        return data.copy()
    if window % 2 == 0:
        window += 1
    pad = window // 2
    kernel = np.ones(window, dtype=float) / float(window)
    out = np.empty_like(data, dtype=float)
    for col in range(data.shape[1]):
        padded = np.pad(data[:, col], (pad, pad), mode='edge')
        out[:, col] = np.convolve(padded, kernel, mode='valid')
    return out


def _deduplicate_samples(
    t: np.ndarray,
    q: np.ndarray,
    dq: Optional[np.ndarray],
    ddq: Optional[np.ndarray],
    min_dt: float = 1e-4,
) -> Tuple[np.ndarray, np.ndarray, Optional[np.ndarray], Optional[np.ndarray]]:
    """Ensure strictly increasing timestamps so numerical differentiation is well-conditioned."""
    if len(t) <= 1:
        return t, q, dq, ddq
    keep = [0]
    for i in range(1, len(t)):
        if t[i] - t[keep[-1]] >= min_dt:
            keep.append(i)
    idx = np.asarray(keep, dtype=int)
    t_out = t[idx] - t[idx[0]]
    q_out = q[idx]
    dq_out = dq[idx] if dq is not None else None
    ddq_out = ddq[idx] if ddq is not None else None
    return t_out, q_out, dq_out, ddq_out


def analyze_trajectory_data(
    timestamps: Sequence[float],
    positions: np.ndarray,
    velocities: Optional[np.ndarray] = None,
    accelerations: Optional[np.ndarray] = None,
    specs: Optional[Dict[str, List[float]]] = None,
    smooth_window: int = 5,
    label: str = 'trajectory',
    source: str = 'unknown',
    singularity_cond_thresh: float = 50.0,
    singularity_sigma_thresh: float = 0.02,
    motion_vel_thresh: float = 0.01,
) -> Tuple[Dict[str, object], Dict[str, np.ndarray]]:
    """Compute full kinematic, dynamic, motor-RPM, and Jacobian singularity metrics."""
    if specs is None:
        specs = load_hardware_specs()

    t_raw = np.asarray(timestamps, dtype=float)
    q_raw = np.asarray(positions, dtype=float)
    if q_raw.ndim != 2 or q_raw.shape[1] != 6:
        raise ValueError(f'Expected positions shape (N, 6), got {q_raw.shape}')
    if len(t_raw) < 3:
        raise ValueError(f'Need at least 3 trajectory samples to analyze, got {len(t_raw)}')

    dq_raw = np.asarray(velocities, dtype=float) if velocities is not None else None
    ddq_raw = np.asarray(accelerations, dtype=float) if accelerations is not None else None

    t, q, dq_in, ddq_in = _deduplicate_samples(t_raw, q_raw, dq_raw, ddq_raw)
    n = len(t)
    if n < 3:
        raise ValueError(f'Need at least 3 unique-timestamp samples, got {n}')

    edge_order = 2 if n >= 3 else 1

    # Velocities
    if dq_in is not None and dq_in.shape == q.shape and float(np.max(np.abs(dq_in))) > 1e-9:
        dq = _smooth_series(dq_in, smooth_window) if smooth_window > 1 else dq_in.copy()
    else:
        q_for_diff = _smooth_series(q, smooth_window) if smooth_window > 1 else q
        dq = np.gradient(q_for_diff, t, axis=0, edge_order=edge_order)

    # Accelerations
    if ddq_in is not None and ddq_in.shape == q.shape and float(np.max(np.abs(ddq_in))) > 1e-9:
        ddq = _smooth_series(ddq_in, smooth_window) if smooth_window > 1 else ddq_in.copy()
    else:
        ddq = np.gradient(dq, t, axis=0, edge_order=edge_order)
        if smooth_window > 1:
            ddq = _smooth_series(ddq, smooth_window)

    # Jerk
    jrk = np.gradient(ddq, t, axis=0, edge_order=edge_order)
    if smooth_window > 1:
        jrk = _smooth_series(jrk, smooth_window)

    gears = np.asarray(specs['gear_ratios'], dtype=float)
    pprs = np.asarray(specs['ppr'], dtype=float)
    max_vel_lim = np.asarray(specs['max_vel_rad_s'], dtype=float)
    max_acc_lim = np.asarray(specs['max_acc_rad_s2'], dtype=float)
    max_jerk_lim = np.asarray(specs['max_jerk_rad_s3'], dtype=float)

    # Motor RPM = (|dq| / (2*pi)) * 60 * gear_ratio
    motor_rpm = np.abs(dq) * (60.0 / (2.0 * math.pi)) * gears[None, :]
    step_hz = motor_rpm * (pprs[None, :] / 60.0)

    # Jacobian SVD along the trajectory
    sigma_min = np.zeros(n, dtype=float)
    sigma_max = np.zeros(n, dtype=float)
    cond_num = np.zeros(n, dtype=float)
    manip = np.zeros(n, dtype=float)

    for k in range(n):
        J = compute_jacobian(q[k], frame='world')
        sv = np.linalg.svd(J, compute_uv=False)
        s_min = float(sv[-1])
        s_max = float(sv[0])
        sigma_min[k] = s_min
        sigma_max[k] = s_max
        cond_num[k] = s_max / max(s_min, 1e-12)
        manip[k] = float(np.prod(sv))

    dt_arr = np.diff(t)
    active_mask = np.max(np.abs(dq), axis=1) > motion_vel_thresh
    active_time = float(np.sum(dt_arr[active_mask[:-1]])) if n > 1 else 0.0
    total_time = float(t[-1] - t[0])

    near_sing_mask = (cond_num > singularity_cond_thresh) | (sigma_min < singularity_sigma_thresh)
    active_sing_mask = near_sing_mask & active_mask
    active_count = int(np.sum(active_mask))
    near_sing_pct = (
        100.0 * float(np.sum(active_sing_mask)) / float(active_count)
        if active_count > 0
        else 0.0
    )

    worst_cond_idx = int(np.argmax(cond_num))
    min_sigma_idx = int(np.argmin(sigma_min))
    abs_j5_deg = np.degrees(np.abs(q[:, 4]))
    min_j5_idx = int(np.argmin(abs_j5_deg))

    per_joint: Dict[str, Dict[str, float]] = {}
    for i, name in enumerate(ARM_JOINTS):
        pk_vel = float(np.max(np.abs(dq[:, i])))
        pk_rpm = float(np.max(motor_rpm[:, i]))
        pk_hz = float(np.max(step_hz[:, i]))
        pk_acc = float(np.max(np.abs(ddq[:, i])))
        pk_jrk = float(np.max(np.abs(jrk[:, i])))
        per_joint[name] = {
            'gear_ratio': float(gears[i]),
            'ppr': float(pprs[i]),
            'peak_vel_rad_s': pk_vel,
            'peak_vel_deg_s': math.degrees(pk_vel),
            'vel_limit_pct': 100.0 * pk_vel / max(float(max_vel_lim[i]), 1e-9),
            'peak_motor_rpm': pk_rpm,
            'peak_step_khz': pk_hz / 1000.0,
            'peak_acc_rad_s2': pk_acc,
            'acc_limit_pct': 100.0 * pk_acc / max(float(max_acc_lim[i]), 1e-9),
            'peak_jerk_rad_s3': pk_jrk,
            'jerk_limit_pct': 100.0 * pk_jrk / max(float(max_jerk_lim[i]), 1e-9),
            'rms_jerk_rad_s3': float(np.sqrt(np.mean(jrk[:, i] ** 2))),
        }

    summary: Dict[str, object] = {
        'label': label,
        'source': source,
        'sample_count': n,
        'mean_dt_ms': float(np.mean(dt_arr) * 1000.0) if len(dt_arr) > 0 else 0.0,
        'smooth_window': int(smooth_window),
        'total_cycle_time_s': total_time,
        'active_motion_time_s': active_time,
        'overall_peak_vel_rad_s': float(np.max(np.abs(dq))),
        'overall_peak_motor_rpm': float(np.max(motor_rpm)),
        'overall_peak_acc_rad_s2': float(np.max(np.abs(ddq))),
        'overall_peak_jerk_rad_s3': float(np.max(np.abs(jrk))),
        'min_sigma_min': float(sigma_min[min_sigma_idx]),
        'min_sigma_min_time_s': float(t[min_sigma_idx]),
        'max_condition_number': float(cond_num[worst_cond_idx]),
        'max_condition_number_time_s': float(t[worst_cond_idx]),
        'max_condition_number_joints_deg': [round(math.degrees(float(v)), 2) for v in q[worst_cond_idx]],
        'min_abs_j5_deg': float(abs_j5_deg[min_j5_idx]),
        'min_abs_j5_time_s': float(t[min_j5_idx]),
        'near_singularity_active_pct': near_sing_pct,
        'singularity_thresholds': {
            'cond_num': singularity_cond_thresh,
            'sigma_min': singularity_sigma_thresh,
        },
        'per_joint': per_joint,
    }

    series: Dict[str, np.ndarray] = {
        't': t,
        'q': q,
        'dq': dq,
        'ddq': ddq,
        'jrk': jrk,
        'motor_rpm': motor_rpm,
        'step_hz': step_hz,
        'sigma_min': sigma_min,
        'sigma_max': sigma_max,
        'cond_num': cond_num,
        'manip': manip,
    }
    return summary, series


def print_summary(summary: Dict[str, object]) -> None:
    """Print a clean, readable benchmark report to stdout."""
    print('=' * 96)
    print(f"TRAJECTORY ANALYSIS REPORT: {summary['label']}  (source: {summary['source']})")
    print('=' * 96)
    print(
        f"Samples: {summary['sample_count']}  |  Mean dt: {summary['mean_dt_ms']:.2f} ms  |  "
        f"Smooth window: {summary['smooth_window']}"
    )
    print(
        f"Total cycle time: {summary['total_cycle_time_s']:.3f} s  |  "
        f"Active motion time: {summary['active_motion_time_s']:.3f} s"
    )
    print(
        f"Overall Peaks -> Vel: {summary['overall_peak_vel_rad_s']:.3f} rad/s  |  "
        f"Motor: {summary['overall_peak_motor_rpm']:.1f} RPM  |  "
        f"Accel: {summary['overall_peak_acc_rad_s2']:.3f} rad/s^2  |  "
        f"Jerk: {summary['overall_peak_jerk_rad_s3']:.2f} rad/s^3"
    )
    print('-' * 96)
    header = (
        f"{'Joint':<11} {'Gear':>5} {'PeakVel':>9} {'MotorRPM':>9} {'StepkHz':>8} "
        f"{'PeakAcc':>9} {'PeakJerk':>10} {'RMSJerk':>9} {'Vel%':>6} {'Acc%':>6}"
    )
    print(header)
    print('-' * 96)
    per_joint: Dict[str, Dict[str, float]] = summary['per_joint']  # type: ignore[assignment]
    for name in ARM_JOINTS:
        m = per_joint[name]
        print(
            f"{name:<11} {m['gear_ratio']:5.0f} {m['peak_vel_rad_s']:9.4f} "
            f"{m['peak_motor_rpm']:9.1f} {m['peak_step_khz']:8.2f} "
            f"{m['peak_acc_rad_s2']:9.4f} {m['peak_jerk_rad_s3']:10.2f} "
            f"{m['rms_jerk_rad_s3']:9.2f} {m['vel_limit_pct']:5.1f}% {m['acc_limit_pct']:5.1f}%"
        )
    print('-' * 96)
    print(
        f"Singularity Analysis -> min(sigma_min): {summary['min_sigma_min']:.5f} "
        f"(at t={summary['min_sigma_min_time_s']:.2f}s)  |  "
        f"max(kappa): {summary['max_condition_number']:.1f} "
        f"(at t={summary['max_condition_number_time_s']:.2f}s)"
    )
    print(
        f"  Min |J5|: {summary['min_abs_j5_deg']:.2f} deg (at t={summary['min_abs_j5_time_s']:.2f}s)  |  "
        f"Active time near singularity: {summary['near_singularity_active_pct']:.1f}%"
    )
    print(f"  Joints at max(kappa) [deg]: {summary['max_condition_number_joints_deg']}")
    print('=' * 96)


def export_csv(csv_path: str, series: Dict[str, np.ndarray]) -> None:
    """Export full time-series metrics to CSV."""
    os.makedirs(os.path.dirname(os.path.abspath(csv_path)), exist_ok=True)
    header = (
        ['t']
        + [f'q{i}' for i in range(1, 7)]
        + [f'dq{i}' for i in range(1, 7)]
        + [f'ddq{i}' for i in range(1, 7)]
        + [f'jrk{i}' for i in range(1, 7)]
        + [f'rpm{i}' for i in range(1, 7)]
        + ['sigma_min', 'sigma_max', 'cond_num', 'j5_deg']
    )
    n = len(series['t'])
    with open(csv_path, 'w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(header)
        for k in range(n):
            row = (
                [f"{series['t'][k]:.6f}"]
                + [f"{v:.6f}" for v in series['q'][k]]
                + [f"{v:.6f}" for v in series['dq'][k]]
                + [f"{v:.6f}" for v in series['ddq'][k]]
                + [f"{v:.6f}" for v in series['jrk'][k]]
                + [f"{v:.3f}" for v in series['motor_rpm'][k]]
                + [
                    f"{series['sigma_min'][k]:.6f}",
                    f"{series['sigma_max'][k]:.6f}",
                    f"{series['cond_num'][k]:.3f}",
                    f"{math.degrees(series['q'][k, 4]):.3f}",
                ]
            )
            writer.writerow(row)


def export_plots(png_path: str, summary: Dict[str, object], series: Dict[str, np.ndarray]) -> None:
    """Generate a 5-panel matplotlib diagnostic figure."""
    os.makedirs(os.path.dirname(os.path.abspath(png_path)), exist_ok=True)
    t = series['t']
    colors = ['#1f77b4', '#ff7f0e', '#2ca02c', '#d62728', '#9467bd', '#8c564b']

    fig, axes = plt.subplots(5, 1, figsize=(12, 14), sharex=True)
    fig.suptitle(
        f"SML-Arm Trajectory Benchmark: {summary['label']}  "
        f"(T={summary['total_cycle_time_s']:.2f}s, Peak={summary['overall_peak_motor_rpm']:.0f} RPM, "
        f"PeakJerk={summary['overall_peak_jerk_rad_s3']:.1f} rad/s³, max κ={summary['max_condition_number']:.1f})",
        fontsize=11,
        fontweight='bold',
    )

    # 1. Joint Positions (deg)
    ax = axes[0]
    for i in range(6):
        ax.plot(t, np.degrees(series['q'][:, i]), label=f'J{i+1}', color=colors[i], linewidth=1.2)
    ax.set_ylabel('Position (deg)')
    ax.grid(True, alpha=0.3)
    ax.legend(loc='upper right', ncol=6, fontsize=8)

    # 2. Motor Shaft RPM
    ax = axes[1]
    for i in range(6):
        ax.plot(t, series['motor_rpm'][:, i], label=f'J{i+1}', color=colors[i], linewidth=1.2)
    ax.axhline(300.0, color='green', linestyle='--', linewidth=0.9, alpha=0.7, label='300 RPM')
    ax.axhline(600.0, color='red', linestyle='--', linewidth=0.9, alpha=0.7, label='600 RPM')
    ax.set_ylabel('Motor RPM')
    ax.grid(True, alpha=0.3)
    ax.legend(loc='upper right', ncol=4, fontsize=8)

    # 3. Joint Acceleration (rad/s^2)
    ax = axes[2]
    for i in range(6):
        ax.plot(t, series['ddq'][:, i], label=f'J{i+1}', color=colors[i], linewidth=1.1)
    ax.set_ylabel('Accel (rad/s²)')
    ax.grid(True, alpha=0.3)

    # 4. Joint Jerk (rad/s^3)
    ax = axes[3]
    for i in range(6):
        ax.plot(t, series['jrk'][:, i], label=f'J{i+1}', color=colors[i], linewidth=1.0)
    ax.set_ylabel('Jerk (rad/s³)')
    ax.grid(True, alpha=0.3)

    # 5. Singularity: Condition Number (log) & sigma_min
    ax = axes[4]
    ax.semilogy(t, np.maximum(series['cond_num'], 1.0), color='#d62728', linewidth=1.3, label='κ (cond num)')
    ax.axhline(50.0, color='#d62728', linestyle=':', linewidth=0.9, alpha=0.7, label='κ=50 warn')
    ax.set_ylabel('Cond. Num (κ)', color='#d62728')
    ax.set_xlabel('Time (s)')
    ax.grid(True, which='both', alpha=0.3)

    ax2 = ax.twinx()
    ax2.plot(t, series['sigma_min'], color='#1f77b4', linewidth=1.2, alpha=0.85, label='σ_min')
    ax2.set_ylabel('σ_min', color='#1f77b4')

    lines1, labels1 = ax.get_legend_handles_labels()
    lines2, labels2 = ax2.get_legend_handles_labels()
    ax.legend(lines1 + lines2, labels1 + labels2, loc='upper right', fontsize=8)

    plt.tight_layout(rect=[0, 0, 1, 0.96])
    fig.savefig(png_path, dpi=150)
    plt.close(fig)


def load_csv_trajectory(csv_path: str) -> Tuple[np.ndarray, np.ndarray, Optional[np.ndarray], Optional[np.ndarray]]:
    """Load time-series CSV produced by analyze_trajectory.py."""
    ts: List[float] = []
    qs: List[List[float]] = []
    dqs: List[List[float]] = []
    ddqs: List[List[float]] = []
    has_dq = False
    has_ddq = False

    with open(csv_path, 'r', encoding='utf-8') as f:
        reader = csv.DictReader(f)
        fields = reader.fieldnames or []
        has_dq = all(f'dq{i}' in fields for i in range(1, 7))
        has_ddq = all(f'ddq{i}' in fields for i in range(1, 7))
        for row in reader:
            ts.append(float(row['t']))
            qs.append([float(row[f'q{i}']) for i in range(1, 7)])
            if has_dq:
                dqs.append([float(row[f'dq{i}']) for i in range(1, 7)])
            if has_ddq:
                ddqs.append([float(row[f'ddq{i}']) for i in range(1, 7)])

    return (
        np.asarray(ts, dtype=float),
        np.asarray(qs, dtype=float),
        np.asarray(dqs, dtype=float) if has_dq else None,
        np.asarray(ddqs, dtype=float) if has_ddq else None,
    )


def compare_summaries(json_paths: Sequence[str]) -> int:
    """Print an objective side-by-side comparison table of multiple summary JSON files."""
    summaries = []
    for path in json_paths:
        with open(path, 'r', encoding='utf-8') as f:
            summaries.append(json.load(f))

    print('=' * 108)
    print('TRAJECTORY BENCHMARK COMPARISON')
    print('=' * 108)
    print(
        f"{'Label':<24} {'Cycle(s)':>9} {'Active(s)':>9} {'PeakRPM':>9} "
        f"{'PeakAcc':>9} {'PeakJerk':>10} {'min(σ)':>9} {'max(κ)':>9} {'Sing%':>7}"
    )
    print('-' * 108)
    for s in summaries:
        print(
            f"{str(s['label']):<24} {s['total_cycle_time_s']:9.2f} {s['active_motion_time_s']:9.2f} "
            f"{s['overall_peak_motor_rpm']:9.1f} {s['overall_peak_acc_rad_s2']:9.3f} "
            f"{s['overall_peak_jerk_rad_s3']:10.2f} {s['min_sigma_min']:9.5f} "
            f"{s['max_condition_number']:9.1f} {s['near_singularity_active_pct']:6.1f}%"
        )
    print('=' * 108)
    return 0


def record_ros2_trajectory(
    source: str,
    topic: Optional[str],
    duration: Optional[float],
    auto_stop_idle: Optional[float],
    wait_motion: bool,
    use_sim_time: bool,
    ros_args: List[str],
) -> Tuple[np.ndarray, np.ndarray, Optional[np.ndarray], Optional[np.ndarray]]:
    """Subscribe to /joint_states or /display_planned_path and collect trajectory samples."""
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter

    rclpy.init(args=ros_args)

    if source == 'joint_states':
        from sensor_msgs.msg import JointState

        sub_topic = topic or '/joint_states'

        class JointStateRecorder(Node):
            def __init__(self) -> None:
                super().__init__(
                    'sml_arm_trajectory_analyzer',
                    parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, use_sim_time)],
                )
                self.ts: List[float] = []
                self.qs: List[List[float]] = []
                self.dqs: List[List[float]] = []
                self.has_vel = True
                self.motion_started = not wait_motion
                self.start_wall: Optional[float] = None
                self.last_motion_wall: Optional[float] = None
                self.prev_q: Optional[np.ndarray] = None
                self.done = False
                self._sub = self.create_subscription(JointState, sub_topic, self._cb, 100)
                self.get_logger().info(f'Listening on {sub_topic} (wait_motion={wait_motion})...')

            def _cb(self, msg: JointState) -> None:
                if self.done:
                    return
                name_to_idx = {name: i for i, name in enumerate(msg.name)}
                if not all(j in name_to_idx for j in ARM_JOINTS):
                    return
                q_now = [float(msg.position[name_to_idx[j]]) for j in ARM_JOINTS]
                if len(msg.velocity) >= len(msg.name):
                    dq_now = [float(msg.velocity[name_to_idx[j]]) for j in ARM_JOINTS]
                else:
                    dq_now = [0.0] * 6
                    self.has_vel = False

                q_arr = np.asarray(q_now, dtype=float)
                now_wall = time.monotonic()

                moving = False
                if self.has_vel and float(np.max(np.abs(dq_now))) > 0.01:
                    moving = True
                elif self.prev_q is not None and float(np.max(np.abs(q_arr - self.prev_q))) > 5e-4:
                    moving = True
                self.prev_q = q_arr

                if not self.motion_started:
                    if moving:
                        self.motion_started = True
                        self.start_wall = now_wall
                        self.last_motion_wall = now_wall
                        self.get_logger().info('Motion detected — recording started.')
                    else:
                        return

                if self.start_wall is None:
                    self.start_wall = now_wall
                if moving:
                    self.last_motion_wall = now_wall

                stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
                if stamp <= 0.0:
                    stamp = now_wall
                self.ts.append(stamp)
                self.qs.append(q_now)
                self.dqs.append(dq_now)

                if duration is not None and (now_wall - self.start_wall) >= duration:
                    self.done = True
                if (
                    auto_stop_idle is not None
                    and self.last_motion_wall is not None
                    and (now_wall - self.last_motion_wall) >= auto_stop_idle
                ):
                    self.get_logger().info(f'Idle for {auto_stop_idle:.1f}s — stopping recording.')
                    self.done = True

        node = JointStateRecorder()
        try:
            while rclpy.ok() and not node.done:
                rclpy.spin_once(node, timeout_sec=0.05)
        except KeyboardInterrupt:
            pass
        finally:
            ts = np.asarray(node.ts, dtype=float)
            qs = np.asarray(node.qs, dtype=float)
            dqs = np.asarray(node.dqs, dtype=float) if node.has_vel and len(node.dqs) == len(node.qs) else None
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        return ts, qs, dqs, None

    elif source == 'planned_path':
        from moveit_msgs.msg import DisplayTrajectory

        sub_topic = topic or '/display_planned_path'

        class PlannedPathRecorder(Node):
            def __init__(self) -> None:
                super().__init__(
                    'sml_arm_planned_path_analyzer',
                    parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, use_sim_time)],
                )
                self.ts: List[float] = []
                self.qs: List[List[float]] = []
                self.dqs: List[List[float]] = []
                self.ddqs: List[List[float]] = []
                self.has_dq = True
                self.has_ddq = True
                self.done = False
                self._sub = self.create_subscription(DisplayTrajectory, sub_topic, self._cb, 10)
                self.get_logger().info(f'Waiting for DisplayTrajectory on {sub_topic}...')

            def _cb(self, msg: DisplayTrajectory) -> None:
                if self.done or not msg.trajectory:
                    return
                t_offset = 0.0
                for robot_traj in msg.trajectory:
                    jt = robot_traj.joint_trajectory
                    name_to_idx = {name: i for i, name in enumerate(jt.joint_names)}
                    if not all(j in name_to_idx for j in ARM_JOINTS):
                        continue
                    last_t = 0.0
                    for pt in jt.points:
                        t_pt = float(pt.time_from_start.sec) + float(pt.time_from_start.nanosec) * 1e-9
                        last_t = t_pt
                        self.ts.append(t_offset + t_pt)
                        self.qs.append([float(pt.positions[name_to_idx[j]]) for j in ARM_JOINTS])
                        if len(pt.velocities) >= len(jt.joint_names):
                            self.dqs.append([float(pt.velocities[name_to_idx[j]]) for j in ARM_JOINTS])
                        else:
                            self.has_dq = False
                        if len(pt.accelerations) >= len(jt.joint_names):
                            self.ddqs.append([float(pt.accelerations[name_to_idx[j]]) for j in ARM_JOINTS])
                        else:
                            self.has_ddq = False
                    t_offset += last_t + 1e-3
                if len(self.ts) >= 3:
                    self.get_logger().info(f'Captured MoveIt planned trajectory ({len(self.ts)} points).')
                    self.done = True

        node = PlannedPathRecorder()
        start_wall = time.monotonic()
        try:
            while rclpy.ok() and not node.done:
                rclpy.spin_once(node, timeout_sec=0.05)
                if duration is not None and (time.monotonic() - start_wall) >= duration:
                    break
        except KeyboardInterrupt:
            pass
        finally:
            ts = np.asarray(node.ts, dtype=float)
            qs = np.asarray(node.qs, dtype=float)
            dqs = np.asarray(node.dqs, dtype=float) if node.has_dq and len(node.dqs) == len(node.qs) else None
            ddqs = np.asarray(node.ddqs, dtype=float) if node.has_ddq and len(node.ddqs) == len(node.qs) else None
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        return ts, qs, dqs, ddqs

    else:
        raise ValueError(f'Unknown recording source: {source}')


def _run_self_test(output_dir: Optional[str]) -> int:
    """Run an offline self-test simulating the pick-and-place cubic-spline sequence."""
    seq = ['home', 'ready', 'pre_pick', 'pick', 'pre_pick', 'pre_place', 'place', 'pre_place', 'ready']
    dt = 0.01
    ts: List[float] = []
    qs: List[np.ndarray] = []
    dqs: List[np.ndarray] = []
    ddqs: List[np.ndarray] = []
    t_cur = 0.0

    for a, b in zip(seq[:-1], seq[1:]):
        q0 = np.asarray(POSES[a], dtype=float)
        q1 = np.asarray(POSES[b], dtype=float)
        T = compute_segment_duration(q0, q1, speed_scale=1.0)
        steps = max(10, int(round(T / dt)))
        for k in range(steps):
            tau = k / float(steps)
            # Zero-endpoint-velocity cubic Hermite spline
            s = 3.0 * tau ** 2 - 2.0 * tau ** 3
            ds = (6.0 * tau - 6.0 * tau ** 2) / T
            dds = (6.0 - 12.0 * tau) / (T ** 2)
            ts.append(t_cur + tau * T)
            qs.append(q0 + s * (q1 - q0))
            dqs.append(ds * (q1 - q0))
            ddqs.append(dds * (q1 - q0))
        t_cur += T

    specs = load_hardware_specs()
    summary, series = analyze_trajectory_data(
        ts,
        np.vstack(qs),
        velocities=np.vstack(dqs),
        accelerations=np.vstack(ddqs),
        specs=specs,
        smooth_window=0,
        label='self_test_cubic_pick_place',
        source='synthetic_cubic',
    )
    print_summary(summary)

    if output_dir:
        os.makedirs(output_dir, exist_ok=True)
        export_csv(os.path.join(output_dir, 'self_test_timeseries.csv'), series)
        with open(os.path.join(output_dir, 'self_test_summary.json'), 'w', encoding='utf-8') as f:
            json.dump(summary, f, indent=2)
        export_plots(os.path.join(output_dir, 'self_test_plots.png'), summary, series)
        print(f'Self-test artifacts written to {output_dir}')

    # Basic sanity assertions
    assert summary['total_cycle_time_s'] > 5.0
    assert summary['max_condition_number'] > 50.0, 'Expected wrist singularity crossing (J5=0) to be detected'
    print('Self-test PASSED.')
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='Analyze and benchmark sml_arm trajectories (RPM, accel, jerk, Jacobian singularities).'
    )
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument(
        '--record',
        action='store_true',
        help='Record live trajectory from ROS 2 (/joint_states or /display_planned_path).',
    )
    mode.add_argument(
        '--input',
        type=str,
        help='Offline CSV trajectory file to analyze.',
    )
    mode.add_argument(
        '--compare',
        nargs='+',
        metavar='SUMMARY_JSON',
        help='Compare two or more exported *_summary.json files side by side.',
    )
    mode.add_argument(
        '--self-test',
        action='store_true',
        help='Run offline synthetic pick-and-place self-test.',
    )

    parser.add_argument(
        '--source',
        choices=['joint_states', 'planned_path'],
        default='joint_states',
        help='Live ROS 2 source when --record is set (default: joint_states).',
    )
    parser.add_argument(
        '--topic',
        type=str,
        default=None,
        help='Override ROS 2 topic name.',
    )
    parser.add_argument(
        '--duration',
        type=float,
        default=None,
        help='Max recording duration in seconds (default: until Ctrl+C or --auto-stop-idle).',
    )
    parser.add_argument(
        '--auto-stop-idle',
        type=float,
        default=None,
        help='Automatically stop recording after N seconds of zero joint motion.',
    )
    parser.add_argument(
        '--no-wait-motion',
        action='store_true',
        help='Start recording immediately instead of waiting for first joint motion.',
    )
    parser.add_argument(
        '--use-sim-time',
        action='store_true',
        help='Enable use_sim_time for Gazebo recordings.',
    )
    parser.add_argument(
        '--smooth-window',
        type=int,
        default=None,
        help='Centered moving-average window for finite-diff noise reduction (default: 5 for joint_states, 0 for planned_path).',
    )
    parser.add_argument(
        '--gear-ratios',
        nargs=6,
        type=float,
        default=None,
        metavar=('G1', 'G2', 'G3', 'G4', 'G5', 'G6'),
        help='Override per-joint gear ratios (default: auto-loaded from calibration_profile.json).',
    )
    parser.add_argument(
        '--label',
        type=str,
        default='benchmark',
        help='Run label used in report titles and output filenames (default: benchmark).',
    )
    parser.add_argument(
        '--output-dir',
        type=str,
        default=None,
        help='Directory to save <label>_timeseries.csv, <label>_summary.json, and <label>_plots.png.',
    )
    parser.add_argument(
        '--no-plot',
        action='store_true',
        help='Skip generating matplotlib PNG plots.',
    )
    return parser


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_arg_parser()
    args, ros_args = parser.parse_known_args(argv)

    if args.self_test:
        return _run_self_test(args.output_dir)

    if args.compare:
        return compare_summaries(args.compare)

    specs = load_hardware_specs(gear_override=args.gear_ratios)

    if args.record:
        ts, qs, dqs, ddqs = record_ros2_trajectory(
            source=args.source,
            topic=args.topic,
            duration=args.duration,
            auto_stop_idle=args.auto_stop_idle,
            wait_motion=not args.no_wait_motion,
            use_sim_time=args.use_sim_time,
            ros_args=ros_args,
        )
        source_name = args.source
        default_smooth = 5 if args.source == 'joint_states' else 0
    else:
        ts, qs, dqs, ddqs = load_csv_trajectory(args.input)
        source_name = f'csv:{os.path.basename(args.input)}'
        default_smooth = 0

    if len(ts) < 3:
        print(f'ERROR: Recorded only {len(ts)} samples (need at least 3).', file=sys.stderr)
        return 1

    smooth_win = default_smooth if args.smooth_window is None else args.smooth_window
    summary, series = analyze_trajectory_data(
        ts,
        qs,
        velocities=dqs,
        accelerations=ddqs,
        specs=specs,
        smooth_window=smooth_win,
        label=args.label,
        source=source_name,
    )
    print_summary(summary)

    if args.output_dir:
        os.makedirs(args.output_dir, exist_ok=True)
        csv_path = os.path.join(args.output_dir, f'{args.label}_timeseries.csv')
        json_path = os.path.join(args.output_dir, f'{args.label}_summary.json')
        export_csv(csv_path, series)
        with open(json_path, 'w', encoding='utf-8') as f:
            json.dump(summary, f, indent=2)
        print(f'Saved CSV:  {csv_path}')
        print(f'Saved JSON: {json_path}')
        if not args.no_plot:
            png_path = os.path.join(args.output_dir, f'{args.label}_plots.png')
            export_plots(png_path, summary, series)
            print(f'Saved Plot: {png_path}')

    return 0


if __name__ == '__main__':
    sys.exit(main())
