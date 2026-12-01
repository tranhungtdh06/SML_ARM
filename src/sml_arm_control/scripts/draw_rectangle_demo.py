#!/usr/bin/env python3
"""Continuous vertical 15x10 cm Cartesian rectangle drawing demo for sml_arm.

Generates straight Cartesian edges in the world X-Z plane with fixed tool orientation,
Adaptive DLS IK along each edge, and 7-segment S-curve velocity/acceleration profiles
into and out of every 90-degree corner for smooth stepper-safe live demos.
"""

import argparse
import math
import os
import sys
import time
from typing import Dict, List, Optional, Sequence, Tuple

from control_msgs.action import FollowJointTrajectory
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from arm_kinematics import (  # noqa: E402
    ARM_JOINTS,
    JOINT_MAX_ACCELS,
    JOINT_MAX_JERKS,
    JOINT_MAX_VELOCITIES,
    POSES,
    _eval_1d_scurve,
    _plan_1d_scurve,
    compute_ik_local,
    compute_jacobian_metrics,
    duration_from_seconds,
    generate_blended_scurve_trajectory,
)


def build_vertical_rectangle_trajectory(
    width_m: float = 0.15,
    height_m: float = 0.10,
    center_xyz: Sequence[float] = (0.0, -0.38, 0.44),
    roll_deg: float = 140.0,
    edge_points: int = 20,
    speed_scale: float = 0.8,
    dt: float = 0.02,
) -> Dict[str, object]:
    """Solve IK and S-curve time parameterization for one vertical X-Z rectangle lap."""
    cx, cy, cz = (float(center_xyz[0]), float(center_xyz[1]), float(center_xyz[2]))
    hw = 0.5 * float(width_m)
    hh = 0.5 * float(height_m)
    rpy = [math.radians(float(roll_deg)), 0.0, 0.0]

    corners = [
        (cx - hw, cy, cz - hh),
        (cx + hw, cy, cz - hh),
        (cx + hw, cy, cz + hh),
        (cx - hw, cy, cz + hh),
        (cx - hw, cy, cz - hh),
    ]

    s = max(0.05, min(1.0, float(speed_scale)))
    n_pts = max(8, int(edge_points))

    q_seed = list(POSES['ready'])
    max_pos_err = 0.0
    max_rot_err = 0.0
    max_cond = 0.0
    min_sigma = float('inf')
    max_jump_deg = 0.0

    edge_q_tables: List[np.ndarray] = []
    for e_idx in range(4):
        p0, p1 = corners[e_idx], corners[e_idx + 1]
        q_table = np.zeros((n_pts + 1, 6), dtype=float)
        for k in range(n_pts + 1):
            alpha = k / float(n_pts)
            pt = [p0[i] + alpha * (p1[i] - p0[i]) for i in range(3)]
            ok, q_sol, pe, re = compute_ik_local(
                pt, target_rpy=rpy, seed_joints=q_seed, frame='world', position_only=False
            )
            if not ok:
                raise RuntimeError(
                    f'Rectangle edge {e_idx} point {k}/{n_pts} unreachable '
                    f'(pos_err={pe * 1000.0:.2f} mm, rot_err={math.degrees(re):.2f} deg)'
                )
            s_min, _, cond = compute_jacobian_metrics(q_sol, frame='world')
            max_pos_err = max(max_pos_err, pe)
            max_rot_err = max(max_rot_err, re)
            max_cond = max(max_cond, cond)
            min_sigma = min(min_sigma, s_min)
            if not (e_idx == 0 and k == 0):
                jump = math.degrees(float(np.max(np.abs(q_sol - np.asarray(q_seed)))))
                max_jump_deg = max(max_jump_deg, jump)
                if jump > 15.0:
                    raise RuntimeError(f'Joint jump {jump:.1f} deg detected on edge {e_idx} pt {k}')
            q_table[k] = q_sol
            q_seed = q_sol.tolist()
        edge_q_tables.append(q_table)

    # Ensure loop closure (corner 4 == corner 0)
    corner0 = edge_q_tables[0][0].copy()
    edge_q_tables[-1][-1] = corner0

    # Time-parameterize each edge with a 7-segment S-curve along normalized arc parameter u in [0, 1]
    u_grid = np.linspace(0.0, 1.0, n_pts + 1)
    ts: List[float] = []
    qs: List[List[float]] = []
    dqs: List[List[float]] = []
    ddqs: List[List[float]] = []
    t_offset = 0.0

    for q_table in edge_q_tables:
        # Estimate smooth dq/du along the edge (avoiding IK quantization noise in d2q/du2)
        dq_du = np.gradient(q_table, u_grid, axis=0, edge_order=2)
        max_dq_du = np.maximum(np.max(np.abs(dq_du), axis=0), 1e-6)

        v_u = 0.90 * min((vmax * s) / float(d) for d, vmax in zip(max_dq_du, JOINT_MAX_VELOCITIES))
        a_u = 0.85 * min((amax * s) / float(d) for d, amax in zip(max_dq_du, JOINT_MAX_ACCELS))
        j_u = 0.85 * min((jmax * s) / float(d) for d, jmax in zip(max_dq_du, JOINT_MAX_JERKS))

        Tj, Ta, Tv, _, j_lim = _plan_1d_scurve(1.0, v_u, a_u, j_u)
        T_edge = 4.0 * Tj + 2.0 * Ta + Tv
        n_steps = max(4, int(math.ceil(T_edge / dt)))

        edge_ts = [min(T_edge, i * dt) for i in range(1, n_steps + 1)]
        edge_qs: List[np.ndarray] = []
        for tau in edge_ts:
            u_val, _, _ = _eval_1d_scurve(tau, Tj, Ta, Tv, j_lim, 1.0)
            q_interp = np.array([np.interp(u_val, u_grid, q_table[:, j]) for j in range(6)], dtype=float)
            edge_qs.append(q_interp)

        edge_q_arr = np.vstack(edge_qs)
        t_arr = np.asarray(edge_ts, dtype=float)
        # Prepend exact edge start for clean central derivative at first sample
        q_with_start = np.vstack([q_table[0][None, :], edge_q_arr])
        t_with_start = np.concatenate([[0.0], t_arr])
        v_arr = np.gradient(q_with_start, t_with_start, axis=0, edge_order=2)[1:]
        a_arr = np.gradient(
            np.vstack([np.zeros((1, 6)), v_arr]), t_with_start, axis=0, edge_order=2
        )[1:]
        v_arr[-1] = 0.0
        a_arr[-1] = 0.0

        for idx_s in range(len(edge_ts)):
            ts.append(t_offset + edge_ts[idx_s])
            qs.append(edge_q_arr[idx_s].tolist())
            dqs.append(v_arr[idx_s].tolist())
            ddqs.append(a_arr[idx_s].tolist())

        t_offset += T_edge

    return {
        'corner0': corner0.tolist(),
        'ts': ts,
        'qs': qs,
        'dqs': dqs,
        'ddqs': ddqs,
        'lap_time_s': t_offset,
        'max_pos_err_mm': max_pos_err * 1000.0,
        'max_rot_err_deg': math.degrees(max_rot_err),
        'max_cond': max_cond,
        'min_sigma': min_sigma,
        'max_jump_deg': max_jump_deg,
    }


class RectangleDemoNode(Node):
    """ROS 2 action client that approaches corner 0 and loops the vertical rectangle."""

    def __init__(self) -> None:
        super().__init__('sml_arm_draw_rectangle_demo')
        self._traj_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/arm_trajectory_controller/follow_joint_trajectory',
        )
        self._latest_joints: Optional[List[float]] = None
        self._js_sub = self.create_subscription(JointState, '/joint_states', self._on_js, 10)

    def _on_js(self, msg: JointState) -> None:
        name_map = dict(zip(msg.name, msg.position))
        if all(j in name_map for j in ARM_JOINTS):
            self._latest_joints = [float(name_map[j]) for j in ARM_JOINTS]

    def wait_ready(self, timeout_sec: float = 20.0) -> bool:
        self.get_logger().info('Waiting for /arm_trajectory_controller and /joint_states...')
        if not self._traj_client.wait_for_server(timeout_sec=timeout_sec):
            self.get_logger().error('arm_trajectory_controller action server unavailable.')
            return False
        deadline = time.monotonic() + min(10.0, timeout_sec)
        while self._latest_joints is None and time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
        if self._latest_joints is None:
            self.get_logger().warn('No /joint_states received; assuming home pose.')
            self._latest_joints = list(POSES['home'])
        return True

    def execute_samples(
        self,
        ts: Sequence[float],
        qs: Sequence[Sequence[float]],
        dqs: Sequence[Sequence[float]],
        ddqs: Sequence[Sequence[float]],
        label: str,
    ) -> bool:
        traj = JointTrajectory()
        traj.joint_names = list(ARM_JOINTS)
        for t_val, q_val, dq_val, ddq_val in zip(ts, qs, dqs, ddqs):
            if t_val <= 1e-6:
                continue
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q_val]
            pt.velocities = [float(v) for v in dq_val]
            pt.accelerations = [float(v) for v in ddq_val]
            pt.time_from_start = duration_from_seconds(t_val)
            traj.points.append(pt)

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        self.get_logger().info(f'{label}: sending {len(traj.points)} pts ({ts[-1]:.2f}s)...')
        send_fut = self._traj_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_fut)
        gh = send_fut.result()
        if not gh or not gh.accepted:
            self.get_logger().error(f'{label}: trajectory goal rejected.')
            return False
        res_fut = gh.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut)
        res = res_fut.result().result
        if res.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().error(f'{label}: execution failed (error_code={res.error_code}).')
            return False
        return True


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='Continuous vertical 15x10 cm Cartesian rectangle drawing demo for sml_arm.'
    )
    parser.add_argument('--width', type=float, default=0.15, help='Rectangle width in X (m, default: 0.15).')
    parser.add_argument('--height', type=float, default=0.10, help='Rectangle height in Z (m, default: 0.10).')
    parser.add_argument(
        '--center',
        nargs=3,
        type=float,
        default=[0.0, -0.38, 0.44],
        metavar=('X', 'Y', 'Z'),
        help='World-frame rectangle center XYZ in meters (default: 0.0 -0.38 0.44).',
    )
    parser.add_argument(
        '--roll-deg',
        type=float,
        default=140.0,
        help='Fixed tool roll angle in degrees (default: 140.0, keeps kappa < 20).',
    )
    parser.add_argument(
        '--edge-points',
        type=int,
        default=20,
        help='IK waypoints per straight edge (default: 20).',
    )
    parser.add_argument(
        '--speed-scale',
        type=float,
        default=0.8,
        help='Speed scaling factor [0.1..1.0] (default: 0.8).',
    )
    parser.add_argument(
        '--loops',
        type=int,
        default=0,
        help='Number of rectangle laps (0 = loop continuously until Ctrl+C, default: 0).',
    )
    parser.add_argument(
        '--dry-run',
        action='store_true',
        help='Solve IK and print geometry/singularity metrics without launching ROS 2.',
    )
    return parser


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_arg_parser()
    args, ros_args = parser.parse_known_args(argv)

    plan = build_vertical_rectangle_trajectory(
        width_m=args.width,
        height_m=args.height,
        center_xyz=args.center,
        roll_deg=args.roll_deg,
        edge_points=args.edge_points,
        speed_scale=args.speed_scale,
    )
    print(
        f"Vertical Rectangle Plan ({args.width * 100:.1f} x {args.height * 100:.1f} cm "
        f"at center={args.center}, roll={args.roll_deg:.1f} deg):"
    )
    print(
        f"  Lap time: {plan['lap_time_s']:.2f} s  |  Samples: {len(plan['ts'])}  |  "
        f"max_pos_err={plan['max_pos_err_mm']:.3f} mm  |  max_rot_err={plan['max_rot_err_deg']:.3f} deg"
    )
    print(
        f"  Jacobian: min_sigma={plan['min_sigma']:.4f}  |  max_kappa={plan['max_cond']:.1f}  |  "
        f"max_ik_step={plan['max_jump_deg']:.2f} deg"
    )

    if args.dry_run:
        return 0

    rclpy.init(args=ros_args)
    node = RectangleDemoNode()
    exit_code = 0
    try:
        if not node.wait_ready():
            return 1

        q_cur = node._latest_joints or list(POSES['home'])
        corner0 = plan['corner0']
        app_ts, app_qs, app_dqs, app_ddqs = generate_blended_scurve_trajectory(
            [q_cur, POSES['ready'], corner0],
            speed_scale=args.speed_scale,
            blend_fraction=0.35,
            dt=0.02,
        )
        if not node.execute_samples(app_ts, app_qs, app_dqs, app_ddqs, 'Approach -> Corner 0'):
            return 1

        lap = 1
        while rclpy.ok():
            if not node.execute_samples(
                plan['ts'], plan['qs'], plan['dqs'], plan['ddqs'], f'Rectangle Lap {lap}'
            ):
                exit_code = 1
                break
            if args.loops > 0 and lap >= args.loops:
                break
            lap += 1
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    return exit_code


if __name__ == '__main__':
    sys.exit(main())
