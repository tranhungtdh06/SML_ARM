#!/usr/bin/env python3
"""Automated Pick-and-Place demonstration node for sml_arm with parallel gripper.

Supports multiple trajectory generation modes:
  - ompl_ruckig : MoveIt 2 OMPL (RRTConnect) + Ruckig jerk-limited S-curve smoothing
  - ompl_totg   : MoveIt 2 OMPL (RRTConnect) + Time-Optimal Trajectory Generation (TOTG)
  - pilz        : MoveIt 2 Pilz Industrial Motion Planner (PTP + LIN with waypoint blending)
  - cubic       : Legacy direct FollowJointTrajectory single-segment goals
"""

import argparse
import os
import sys
import time
from typing import List, Optional, Sequence, Tuple

from control_msgs.action import FollowJointTrajectory
from moveit_msgs.action import MoveGroup, MoveGroupSequence
from moveit_msgs.msg import (
    BoundingVolume,
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    MotionSequenceItem,
    MotionSequenceRequest,
    MoveItErrorCodes,
    OrientationConstraint,
    PositionConstraint,
)
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from arm_kinematics import (  # noqa: E402
    ARM_JOINTS,
    POSES,
    compute_fk_local,
    compute_segment_duration,
    duration_from_seconds,
    generate_blended_scurve_trajectory,
)


GRIPPER_OPEN = 0.038
GRIPPER_GRASP = 0.0155


def _make_joint_constraints(positions: Sequence[float], tol: float = 0.005) -> Constraints:
    c = Constraints()
    for name, pos in zip(ARM_JOINTS, positions):
        jc = JointConstraint()
        jc.joint_name = name
        jc.position = float(pos)
        jc.tolerance_above = tol
        jc.tolerance_below = tol
        jc.weight = 1.0
        c.joint_constraints.append(jc)
    return c


def _make_pose_constraints(positions: Sequence[float], link_name: str = 'ee_link') -> Constraints:
    """Build exact Cartesian Position + Orientation constraints from FK for Pilz LIN."""
    fk = compute_fk_local(positions, frame='world')
    xyz = fk['xyz']
    quat = fk['quat']

    pc = PositionConstraint()
    pc.header.frame_id = 'world'
    pc.link_name = link_name
    pc.target_point_offset.x = 0.0
    pc.target_point_offset.y = 0.0
    pc.target_point_offset.z = 0.0
    box = SolidPrimitive()
    box.type = SolidPrimitive.BOX
    box.dimensions = [0.002, 0.002, 0.002]
    bv = BoundingVolume()
    bv.primitives.append(box)
    from geometry_msgs.msg import Pose
    p = Pose()
    p.position.x = float(xyz[0])
    p.position.y = float(xyz[1])
    p.position.z = float(xyz[2])
    p.orientation.w = 1.0
    bv.primitive_poses.append(p)
    pc.constraint_region = bv
    pc.weight = 1.0

    oc = OrientationConstraint()
    oc.header.frame_id = 'world'
    oc.link_name = link_name
    oc.orientation.x = float(quat[0])
    oc.orientation.y = float(quat[1])
    oc.orientation.z = float(quat[2])
    oc.orientation.w = float(quat[3])
    oc.absolute_x_axis_tolerance = 0.01
    oc.absolute_y_axis_tolerance = 0.01
    oc.absolute_z_axis_tolerance = 0.01
    oc.weight = 1.0

    c = Constraints()
    c.position_constraints.append(pc)
    c.orientation_constraints.append(oc)
    return c


class PickAndPlaceDemo(Node):
    """Executes coordinated arm trajectories and gripper commands for pick-and-place."""

    def __init__(self, planner: str = 'ompl_ruckig', blend_radius: float = 0.025) -> None:
        super().__init__('sml_arm_pick_and_place_demo')
        self.planner = planner
        self.blend_radius = max(0.0, float(blend_radius))

        self._traj_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/arm_trajectory_controller/follow_joint_trajectory',
        )
        self._move_group_client = ActionClient(self, MoveGroup, '/move_action')
        self._sequence_client = ActionClient(self, MoveGroupSequence, '/sequence_move_group')
        self._gripper_pub = self.create_publisher(
            Float64MultiArray,
            '/gripper_controller/commands',
            10,
        )

    def wait_ready(self, timeout_sec: float = 20.0) -> bool:
        self.get_logger().info(
            f'Waiting for controllers (planner={self.planner}, blend_radius={self.blend_radius:.3f}m)...'
        )
        if self.planner in ('ompl_ruckig', 'ompl_totg'):
            if not self._move_group_client.wait_for_server(timeout_sec=timeout_sec):
                self.get_logger().error('MoveIt /move_action server unavailable.')
                return False
        elif self.planner == 'pilz':
            if not self._sequence_client.wait_for_server(timeout_sec=timeout_sec):
                self.get_logger().error('MoveIt /sequence_move_group action server unavailable.')
                return False
        else:
            if not self._traj_client.wait_for_server(timeout_sec=timeout_sec):
                self.get_logger().error('arm_trajectory_controller action server unavailable.')
                return False

        deadline = time.monotonic() + min(5.0, timeout_sec)
        while self._gripper_pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        if self._gripper_pub.get_subscription_count() == 0:
            self.get_logger().warn('No subscriber detected on /gripper_controller/commands yet; continuing.')
        return True

    def move_arm_scurve_blended(
        self,
        pose_names: Sequence[str],
        speed_scale: float,
        blend_fraction: float = 0.35,
    ) -> bool:
        """Execute a C2-continuous, jerk-limited S-curve trajectory with waypoint blending."""
        waypoints = [POSES[name] for name in pose_names]
        ts, qs, dqs, ddqs = generate_blended_scurve_trajectory(
            waypoints, speed_scale=speed_scale, blend_fraction=blend_fraction, dt=0.02
        )
        traj = JointTrajectory()
        traj.joint_names = list(ARM_JOINTS)
        for t_val, q_val, dq_val, ddq_val in zip(ts, qs, dqs, ddqs):
            if t_val <= 1e-6:
                continue  # joint_trajectory_controller expects strictly positive time_from_start
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q_val]
            pt.velocities = [float(v) for v in dq_val]
            pt.accelerations = [float(v) for v in ddq_val]
            pt.time_from_start = duration_from_seconds(t_val)
            traj.points.append(pt)

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj

        self.get_logger().info(
            f"[scurve_blend] {' -> '.join(pose_names)} ({ts[-1]:.2f}s, {len(traj.points)} pts)"
        )
        send_fut = self._traj_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_fut)
        gh = send_fut.result()
        if not gh or not gh.accepted:
            self.get_logger().error('Blended S-curve trajectory goal rejected')
            return False

        res_fut = gh.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut)
        res = res_fut.result().result
        if res.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().error(f'Blended S-curve trajectory failed: error_code={res.error_code}')
            return False
        return True

    def move_arm_cubic(self, pose_name: str, positions: Sequence[float], duration_sec: float) -> bool:
        traj = JointTrajectory()
        traj.joint_names = list(ARM_JOINTS)
        pt = JointTrajectoryPoint()
        pt.positions = [float(p) for p in positions]
        pt.velocities = [0.0] * len(ARM_JOINTS)
        pt.time_from_start = duration_from_seconds(max(0.2, duration_sec))
        traj.points = [pt]

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj

        self.get_logger().info(f'[cubic] Arm -> {pose_name} ({duration_sec:.2f}s)')
        send_fut = self._traj_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_fut)
        gh = send_fut.result()
        if not gh or not gh.accepted:
            self.get_logger().error(f'Goal rejected for {pose_name}')
            return False

        res_fut = gh.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut)
        res = res_fut.result().result
        if res.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().error(f'Failed moving to {pose_name}: error_code={res.error_code}')
            return False
        return True

    def move_arm_moveit(
        self,
        pose_name: str,
        positions: Sequence[float],
        pipeline_id: str,
        speed_scale: float,
    ) -> bool:
        scale = min(1.0, max(0.05, float(speed_scale)))
        req = MotionPlanRequest()
        req.group_name = 'arm'
        req.pipeline_id = pipeline_id
        req.planner_id = 'RRTConnect'
        req.num_planning_attempts = 5
        req.allowed_planning_time = 2.0
        req.max_velocity_scaling_factor = scale
        req.max_acceleration_scaling_factor = scale
        req.start_state.is_diff = True
        req.goal_constraints = [_make_joint_constraints(positions)]

        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options.plan_only = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 2

        self.get_logger().info(f'[{self.planner}] Arm -> {pose_name} (scale={scale:.2f})')
        send_fut = self._move_group_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_fut)
        gh = send_fut.result()
        if not gh or not gh.accepted:
            self.get_logger().error(f'MoveGroup goal rejected for {pose_name}')
            return False

        res_fut = gh.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut)
        res = res_fut.result().result
        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(
                f'MoveGroup failed moving to {pose_name}: error_code={res.error_code.val}'
            )
            return False
        return True

    def move_arm_pilz_sequence(
        self,
        segments: Sequence[Tuple[str, str, float]],
        speed_scale: float,
    ) -> bool:
        """Execute a blended Pilz PTP/LIN sequence via /sequence_move_group.

        Each segment tuple is (pose_name, planner_id ['PTP'|'LIN'], blend_radius_m).
        """
        scale = min(1.0, max(0.05, float(speed_scale)))
        seq_req = MotionSequenceRequest()

        for idx, (pose_name, planner_id, blend_r) in enumerate(segments):
            q_target = POSES[pose_name]
            item = MotionSequenceItem()
            item.blend_radius = float(blend_r) if idx < len(segments) - 1 else 0.0

            req = MotionPlanRequest()
            req.group_name = 'arm'
            req.pipeline_id = 'pilz_industrial_motion_planner'
            req.planner_id = planner_id
            req.num_planning_attempts = 1
            req.allowed_planning_time = 2.0
            req.max_velocity_scaling_factor = scale
            req.max_acceleration_scaling_factor = scale
            if idx == 0:
                req.start_state.is_diff = True
            if planner_id == 'LIN':
                req.goal_constraints = [_make_pose_constraints(q_target)]
            else:
                req.goal_constraints = [_make_joint_constraints(q_target)]

            item.req = req
            seq_req.items.append(item)

        goal = MoveGroupSequence.Goal()
        goal.request = seq_req
        goal.planning_options.plan_only = False

        desc = ' -> '.join(f'{name}({pid}, r={r:.3f})' for name, pid, r in segments)
        self.get_logger().info(f'[pilz] Sequence: {desc}')
        send_fut = self._sequence_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_fut)
        gh = send_fut.result()
        if not gh or not gh.accepted:
            self.get_logger().error('MoveGroupSequence goal rejected')
            return False

        res_fut = gh.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut)
        res = res_fut.result().result
        if res.response.error_code.val != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(
                f'Pilz sequence failed: error_code={res.response.error_code.val}'
            )
            return False
        return True

    def set_gripper(self, width_m: float, settle_sec: float) -> None:
        label = 'OPEN' if width_m > 0.025 else 'GRASP'
        self.get_logger().info(f'Gripper -> {label} ({width_m * 1000.0:.1f} mm/finger)')
        msg = Float64MultiArray()
        msg.data = [float(width_m), float(width_m)]
        self._gripper_pub.publish(msg)
        end = time.monotonic() + max(0.05, settle_sec)
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)

    def run_cycle(self, forward: bool, speed_scale: float) -> bool:
        s = max(0.2, speed_scale)
        src_pre = 'pre_pick' if forward else 'pre_place'
        src_grasp = 'pick' if forward else 'place'
        dst_pre = 'pre_place' if forward else 'pre_pick'
        dst_drop = 'place' if forward else 'pick'

        if self.planner == 'scurve_blend':
            start_pose = 'home' if forward else 'ready'
            self.set_gripper(GRIPPER_OPEN, 0.35 / s)
            if not self.move_arm_scurve_blended([start_pose, 'ready', src_pre, src_grasp], speed_scale=s):
                return False
            self.set_gripper(GRIPPER_GRASP, 0.6 / s)
            if not self.move_arm_scurve_blended([src_grasp, src_pre, dst_pre, dst_drop], speed_scale=s):
                return False
            self.set_gripper(GRIPPER_OPEN, 0.5 / s)
            if not self.move_arm_scurve_blended([dst_drop, dst_pre, 'ready'], speed_scale=s):
                return False
            return True

        if self.planner == 'pilz':
            r = self.blend_radius
            self.set_gripper(GRIPPER_OPEN, 0.35 / s)
            if not self.move_arm_pilz_sequence(
                [('ready', 'PTP', r), (src_pre, 'PTP', 0.0), (src_grasp, 'LIN', 0.0)],
                speed_scale=s,
            ):
                return False
            self.set_gripper(GRIPPER_GRASP, 0.6 / s)
            if not self.move_arm_pilz_sequence(
                [(src_pre, 'LIN', 0.0), (dst_pre, 'PTP', 0.0), (dst_drop, 'LIN', 0.0)],
                speed_scale=s,
            ):
                return False
            self.set_gripper(GRIPPER_OPEN, 0.5 / s)
            if not self.move_arm_pilz_sequence(
                [(dst_pre, 'LIN', 0.0), ('ready', 'PTP', 0.0)],
                speed_scale=s,
            ):
                return False
            return True

        steps = [
            ('gripper', GRIPPER_OPEN, 0.35 / s),
            ('arm', 'ready', None),
            ('arm', src_pre, None),
            ('arm', src_grasp, None),
            ('gripper', GRIPPER_GRASP, 0.6 / s),
            ('arm', src_pre, None),
            ('arm', dst_pre, None),
            ('arm', dst_drop, None),
            ('gripper', GRIPPER_OPEN, 0.5 / s),
            ('arm', dst_pre, None),
            ('arm', 'ready', None),
        ]

        prev_q = POSES['home'] if forward else POSES['ready']
        for kind, target, dur in steps:
            if kind == 'gripper':
                self.set_gripper(float(target), float(dur))
            else:
                pose_name = str(target)
                q_target = POSES[pose_name]
                if self.planner == 'ompl_ruckig':
                    if not self.move_arm_moveit(pose_name, q_target, 'ompl', s):
                        return False
                elif self.planner == 'ompl_totg':
                    if not self.move_arm_moveit(pose_name, q_target, 'ompl_totg', s):
                        return False
                else:
                    seg_dur = compute_segment_duration(prev_q, q_target, speed_scale=s)
                    if not self.move_arm_cubic(pose_name, q_target, seg_dur):
                        return False
                prev_q = q_target
        return True


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description='Pick-and-Place demo for sml_arm.')
    parser.add_argument(
        '--planner',
        choices=['ompl_ruckig', 'ompl_totg', 'pilz', 'scurve_blend', 'cubic'],
        default='ompl_ruckig',
        help='Trajectory planner/parameterizer to use (default: ompl_ruckig).',
    )
    parser.add_argument(
        '--blend-radius',
        type=float,
        default=0.025,
        help='Waypoint blend radius in meters for --planner pilz (default: 0.025).',
    )
    parser.add_argument(
        '--loop',
        action='store_true',
        help='Continuously pick and place back and forth between pick_table and place_table.',
    )
    parser.add_argument(
        '--speed-scale',
        type=float,
        default=1.0,
        help='Motion speed multiplier (>1.0 runs faster in cubic, [0.05..1.0] in MoveIt, default: 1.0).',
    )
    args, ros_args = parser.parse_known_args(argv)

    rclpy.init(args=ros_args)
    node = PickAndPlaceDemo(planner=args.planner, blend_radius=args.blend_radius)
    exit_code = 0

    try:
        if not node.wait_ready():
            return 1

        forward = True
        cycle_num = 1
        while rclpy.ok():
            direction = 'pick_table -> place_table' if forward else 'place_table -> pick_table'
            node.get_logger().info(
                f'=== Starting Pick & Place Cycle {cycle_num} ({direction}, planner={args.planner}) ==='
            )
            if not node.run_cycle(forward=forward, speed_scale=args.speed_scale):
                exit_code = 1
                break
            node.get_logger().info(f'=== Completed Pick & Place Cycle {cycle_num} ===')
            if not args.loop:
                break
            forward = not forward
            cycle_num += 1
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    return exit_code


if __name__ == '__main__':
    sys.exit(main())
