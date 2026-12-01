#!/usr/bin/env python3
"""Sync firmware calibration_profile.json speeds/accels/gears to MoveIt 2, URDF, ros2_control, and firmware defaults."""

import argparse
import json
import math
import os
import re
import sys
from typing import Dict, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from arm_kinematics import find_calibration_profile  # noqa: E402


def _find_repo_root(cal_path: str) -> str:
    cur = os.path.dirname(os.path.realpath(cal_path))
    for _ in range(8):
        if os.path.isdir(os.path.join(cur, 'src', 'sml_arm_moveit_config')):
            return cur
        parent = os.path.dirname(cur)
        if parent == cur:
            break
        cur = parent
    raise FileNotFoundError('Could not locate workspace root containing src/sml_arm_moveit_config')


def _load_joint_specs(cal_path: str) -> Dict[int, Tuple[int, float, float, float, float, float]]:
    """Return {joint_id: (ppr, gear, spd_deg, acc_deg, spd_rad, acc_rad)}."""
    with open(cal_path, 'r', encoding='utf-8') as f:
        joints = json.load(f)['joints']
    specs: Dict[int, Tuple[int, float, float, float, float, float]] = {}
    for j in range(1, 7):
        entry = joints[str(j)]
        ppr = int(round(float(entry.get('PPR', 1600))))
        gear = float(entry.get('GEAR', 100.0))
        spd_deg = float(entry['SPEED'])
        acc_deg = float(entry['ACCEL'])
        specs[j] = (ppr, gear, spd_deg, acc_deg, math.radians(spd_deg), math.radians(acc_deg))
    return specs


def _update_joint_limits_yaml(yaml_path: str, specs: Dict[int, Tuple[int, float, float, float, float, float]]) -> None:
    with open(yaml_path, 'r', encoding='utf-8') as f:
        text = f.read()

    for j in range(1, 7):
        _, _, spd_deg, acc_deg, spd_rad, acc_rad = specs[j]
        pattern = re.compile(
            rf'(  dof_joint{j}:\n'
            rf'    has_velocity_limits: true\n'
            rf'    max_velocity:\s*)[^\n]+(\n'
            rf'    has_acceleration_limits: true\n'
            rf'    max_acceleration:\s*)[^\n]+'
        )
        replacement = (
            rf'\g<1>{spd_rad:.4f}     # {spd_deg:.2f} deg/s'
            rf'\g<2>{acc_rad:.4f} # {acc_deg:.2f} deg/s^2'
        )
        text, count = pattern.subn(replacement, text, count=1)
        if count != 1:
            raise RuntimeError(f'Failed to update dof_joint{j} in {yaml_path}')

    with open(yaml_path, 'w', encoding='utf-8') as f:
        f.write(text)


def _update_urdf_macro(xacro_path: str, specs: Dict[int, Tuple[int, float, float, float, float, float]]) -> None:
    with open(xacro_path, 'r', encoding='utf-8') as f:
        text = f.read()

    for j in range(1, 7):
        _, _, _, _, spd_rad, _ = specs[j]
        # Give URDF <limit velocity> high physics headroom above calibrated operating speed so Gazebo Harmonic
        # DART physics never latches at the hard velocity clamp during MoveIt or RT-jog transients.
        urdf_vel = max(6.2832, spd_rad * 10.0)
        pattern = re.compile(
            rf'(<joint name="\$\{{prefix\}}dof_joint{j}" type="revolute">.*?<limit [^>]*velocity=")[^"]+("/>)',
            re.DOTALL,
        )
        text, count = pattern.subn(rf'\g<1>{urdf_vel:.4f}\g<2>', text, count=1)
        if count != 1:
            raise RuntimeError(f'Failed to update dof_joint{j} velocity limit in {xacro_path}')

    with open(xacro_path, 'w', encoding='utf-8') as f:
        f.write(text)


def _update_ros2_control_xacro(xacro_path: str, specs: Dict[int, Tuple[int, float, float, float, float, float]]) -> None:
    if not os.path.isfile(xacro_path):
        return
    with open(xacro_path, 'r', encoding='utf-8') as f:
        text = f.read()

    for j in range(1, 7):
        ppr, gear, _, _, spd_rad, acc_rad = specs[j]
        replacements = [
            (rf'(<param name="steps_per_rev_{j}">)[^<]+(</param>)', rf'\g<1>{ppr}\g<2>'),
            (rf'(<param name="gear_ratio_{j}">)[^<]+(</param>)', rf'\g<1>{gear:.1f}\g<2>'),
            (rf'(<param name="max_vel_{j}">)[^<]+(</param>)', rf'\g<1>{spd_rad:.4f}\g<2>'),
            (rf'(<param name="max_accel_{j}">)[^<]+(</param>)', rf'\g<1>{acc_rad:.4f}\g<2>'),
        ]
        for pat, rep in replacements:
            text, count = re.subn(pat, rep, text, count=1)
            if count != 1:
                raise RuntimeError(f'Failed to update param for joint {j} ({pat}) in {xacro_path}')

    with open(xacro_path, 'w', encoding='utf-8') as f:
        f.write(text)


def _update_firmware_robot_config(header_path: str, specs: Dict[int, Tuple[int, float, float, float, float, float]]) -> None:
    if not os.path.isfile(header_path):
        return
    with open(header_path, 'r', encoding='utf-8') as f:
        text = f.read()

    ppr_arr = ', '.join(f'{specs[j][0]}U' for j in range(1, 7))
    gear_arr = ', '.join(f'{specs[j][1]:.1f}f' for j in range(1, 7))
    spd_arr = ', '.join(f'{specs[j][2]:.2f}f' for j in range(1, 7))
    acc_arr = ', '.join(f'{specs[j][3]:.2f}f' for j in range(1, 7))

    text = re.sub(r'(#define JOINT_DEFAULT_PPR\s+)\{[^}]+\}', rf'\g<1>{{{ppr_arr}}}', text)
    text = re.sub(r'(#define JOINT_DEFAULT_GEAR\s+)\{[^}]+\}', rf'\g<1>{{{gear_arr}}}', text)
    text = re.sub(r'(#define JOINT_DEFAULT_SPEED_DPS\s+)\{[^}]+\}', rf'\g<1>{{{spd_arr}}}', text)
    text = re.sub(r'(#define JOINT_DEFAULT_ACCEL_DPS2\s+)\{[^}]+\}', rf'\g<1>{{{acc_arr}}}', text)

    with open(header_path, 'w', encoding='utf-8') as f:
        f.write(text)


def main() -> int:
    parser = argparse.ArgumentParser(
        description='Sync calibration_profile.json to MoveIt 2, URDF, ros2_control, and firmware defaults.'
    )
    parser.add_argument(
        '--profile',
        default=None,
        help='Path to calibration_profile.json (auto-detected if omitted).',
    )
    args = parser.parse_args()

    cal_path = args.profile or find_calibration_profile()
    if not cal_path or not os.path.isfile(cal_path):
        print('ERROR: calibration_profile.json not found.', file=sys.stderr)
        return 1

    root = _find_repo_root(cal_path)
    yaml_path = os.path.join(root, 'src', 'sml_arm_moveit_config', 'config', 'joint_limits.yaml')
    xacro_path = os.path.join(root, 'src', 'sml_arm_description', 'urdf', 'sml_arm_macro.xacro')
    ctrl_xacro_path = os.path.join(root, 'src', 'sml_arm_description', 'urdf', 'sml_arm.ros2_control.xacro')
    fw_cfg_path = os.path.join(root, 'firmware', 'mcu_controller', 'include', 'robot_config.h')

    specs = _load_joint_specs(cal_path)
    _update_joint_limits_yaml(yaml_path, specs)
    _update_urdf_macro(xacro_path, specs)
    _update_ros2_control_xacro(ctrl_xacro_path, specs)
    _update_firmware_robot_config(fw_cfg_path, specs)

    print(f'Synced calibration from: {cal_path}')
    for j in range(1, 7):
        ppr, gear, spd_deg, acc_deg, spd_rad, acc_rad = specs[j]
        print(
            f'  dof_joint{j}: PPR={ppr}, GEAR={gear:5.1f}, '
            f'{spd_deg:6.2f} deg/s ({spd_rad:.4f} rad/s), '
            f'{acc_deg:6.2f} deg/s^2 ({acc_rad:.4f} rad/s^2)'
        )
    print(f'Updated:\n  - {yaml_path}\n  - {xacro_path}\n  - {ctrl_xacro_path}\n  - {fw_cfg_path}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
