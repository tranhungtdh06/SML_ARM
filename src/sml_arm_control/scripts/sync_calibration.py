#!/usr/bin/env python3
"""Sync motion and travel limits across the workspace from their respective sources of truth.

Two sources, by design:

* ``calibration_profile.json`` owns the drivetrain and motion parameters (``PPR``, ``GEAR``,
  ``SPEED``, ``ACCEL``), because they are measured and written by the firmware tuning GUI.
* ``sml_arm_macro.xacro`` owns the per-joint travel limits (``<limit lower/upper>``), because
  MoveIt 2, Gazebo, and RViz read joint position limits straight out of the URDF and cannot be
  told to read them from anywhere else. Any other copy of a travel limit is a derived value.

Travel limits are therefore propagated *out of* the URDF into the ros2_control plugin params,
the firmware defaults, and the host IK clamp. ``MIN``/``MAX`` in the calibration profile is
advisory only; a mismatch is reported so the operator knows the profile is stale.
"""

import argparse
import json
import math
import os
import re
import sys
from typing import Dict, Sequence, Tuple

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


def _fmt(value: float, decimals: int) -> str:
    """Format a float, normalizing negative zero so limits never render as '-0.00000'."""
    return f'{value + 0.0:.{decimals}f}'


def _numbers_match(text: str, values: Sequence[float], decimals: int) -> bool:
    """True when ``text`` already holds exactly these numbers, to the precision we would write."""
    found = re.findall(r'-?\d+(?:\.\d+)?', text)
    if len(found) != len(values):
        return False
    tol = 0.5 * 10.0 ** -decimals
    return all(abs(float(f) - v) <= tol for f, v in zip(found, values))


def _sub_numeric(
    text: str,
    pattern: str,
    values: Sequence[float],
    decimals: int,
    rendered: str,
    path: str,
    what: str,
) -> str:
    """Replace group 2 of ``pattern`` with ``rendered``, or leave the text byte-identical when it
    already carries ``values``.

    Rewriting unconditionally would reformat limits that are already correct (``-1.5708`` into
    ``-1.57080``), so every sync run would dirty the tree. Skipping the no-op keeps the script
    idempotent: a diff after running it always means a limit really moved.
    """
    match = re.search(pattern, text, re.DOTALL)
    if match is None:
        raise RuntimeError(f'Failed to locate {what} in {path}')
    if _numbers_match(match.group(2), values, decimals):
        return text
    return text[:match.start(2)] + rendered + text[match.end(2):]


def _write_if_changed(path: str, original: str, text: str) -> bool:
    """Write only when the content actually changed. Returns True if the file was rewritten."""
    if text == original:
        return False
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)
    return True


def _read_urdf_angle_limits(xacro_path: str) -> Dict[int, Tuple[float, float]]:
    """Read authoritative per-joint travel limits (rad) from the URDF macro."""
    with open(xacro_path, 'r', encoding='utf-8') as f:
        text = f.read()

    angles: Dict[int, Tuple[float, float]] = {}
    for j in range(1, 7):
        pattern = re.compile(
            rf'<joint name="\$\{{prefix\}}dof_joint{j}" type="revolute">'
            rf'.*?<limit [^>]*lower="([^"]+)"[^>]*upper="([^"]+)"',
            re.DOTALL,
        )
        match = pattern.search(text)
        if match is None:
            raise RuntimeError(f'Could not read <limit lower/upper> for dof_joint{j} in {xacro_path}')
        lower = float(match.group(1))
        upper = float(match.group(2))
        if not (lower < upper):
            raise RuntimeError(f'dof_joint{j} has lower >= upper ({lower} >= {upper}) in {xacro_path}')
        if lower > 0.0 or upper < 0.0:
            raise RuntimeError(
                f'dof_joint{j} travel [{lower}, {upper}] does not contain 0; the firmware '
                f'zero-in-place convention requires 0 to be a reachable angle'
            )
        angles[j] = (lower, upper)
    return angles


def _load_profile_angle_limits(cal_path: str) -> Dict[int, Tuple[float, float]]:
    """Return the advisory {joint_id: (min_deg, max_deg)} stored in the calibration profile."""
    with open(cal_path, 'r', encoding='utf-8') as f:
        joints = json.load(f)['joints']
    limits: Dict[int, Tuple[float, float]] = {}
    for j in range(1, 7):
        entry = joints[str(j)]
        if 'MIN' in entry and 'MAX' in entry:
            limits[j] = (float(entry['MIN']), float(entry['MAX']))
    return limits


def _report_profile_drift(
    cal_path: str,
    profile_limits: Dict[int, Tuple[float, float]],
    angles: Dict[int, Tuple[float, float]],
) -> int:
    """Warn for every joint whose profile MIN/MAX disagrees with the URDF. Returns the count."""
    drift = 0
    for j in range(1, 7):
        if j not in profile_limits:
            continue
        p_lo, p_hi = profile_limits[j]
        u_lo = math.degrees(angles[j][0])
        u_hi = math.degrees(angles[j][1])
        if abs(p_lo - u_lo) > 0.05 or abs(p_hi - u_hi) > 0.05:
            drift += 1
            print(
                f'  WARNING: dof_joint{j} travel in the profile is '
                f'[{p_lo:.1f}, {p_hi:.1f}] deg but the URDF says '
                f'[{u_lo:.1f}, {u_hi:.1f}] deg; the URDF wins.',
                file=sys.stderr,
            )
    if drift:
        print(
            f'  {drift} joint(s) have stale MIN/MAX in {cal_path}. Those fields are advisory; '
            f'edit <limit lower/upper> in sml_arm_macro.xacro to change real travel.',
            file=sys.stderr,
        )
    return drift


def _update_joint_limits_yaml(yaml_path: str, specs: Dict[int, Tuple[int, float, float, float, float, float]]) -> bool:
    with open(yaml_path, 'r', encoding='utf-8') as f:
        original = f.read()
    text = original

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

    return _write_if_changed(yaml_path, original, text)


def _update_urdf_macro(xacro_path: str, specs: Dict[int, Tuple[int, float, float, float, float, float]]) -> bool:
    with open(xacro_path, 'r', encoding='utf-8') as f:
        original = f.read()
    text = original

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

    return _write_if_changed(xacro_path, original, text)


def _update_ros2_control_xacro(
    xacro_path: str,
    specs: Dict[int, Tuple[int, float, float, float, float, float]],
    angles: Dict[int, Tuple[float, float]],
) -> bool:
    if not os.path.isfile(xacro_path):
        return False
    with open(xacro_path, 'r', encoding='utf-8') as f:
        original = f.read()
    text = original

    for j in range(1, 7):
        ppr, gear, _, _, spd_rad, acc_rad = specs[j]
        lo_rad, hi_rad = angles[j]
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

        # Travel limits come from the URDF, so only write them when they genuinely differ.
        for name, value in (('min_angle', lo_rad), ('max_angle', hi_rad)):
            text = _sub_numeric(
                text,
                rf'(<param name="{name}_{j}">)([^<]+)(</param>)',
                [value],
                5,
                _fmt(value, 5),
                xacro_path,
                f'{name}_{j}',
            )

    return _write_if_changed(xacro_path, original, text)


def _update_firmware_robot_config(
    header_path: str,
    specs: Dict[int, Tuple[int, float, float, float, float, float]],
    angles: Dict[int, Tuple[float, float]],
) -> bool:
    if not os.path.isfile(header_path):
        return False
    with open(header_path, 'r', encoding='utf-8') as f:
        original = f.read()
    text = original

    ppr_arr = ', '.join(f'{specs[j][0]}U' for j in range(1, 7))
    gear_arr = ', '.join(f'{specs[j][1]:.1f}f' for j in range(1, 7))
    spd_arr = ', '.join(f'{specs[j][2]:.2f}f' for j in range(1, 7))
    acc_arr = ', '.join(f'{specs[j][3]:.2f}f' for j in range(1, 7))

    substitutions = [
        (r'(#define JOINT_DEFAULT_PPR\s+)\{[^}]+\}', rf'\g<1>{{{ppr_arr}}}'),
        (r'(#define JOINT_DEFAULT_GEAR\s+)\{[^}]+\}', rf'\g<1>{{{gear_arr}}}'),
        (r'(#define JOINT_DEFAULT_SPEED_DPS\s+)\{[^}]+\}', rf'\g<1>{{{spd_arr}}}'),
        (r'(#define JOINT_DEFAULT_ACCEL_DPS2\s+)\{[^}]+\}', rf'\g<1>{{{acc_arr}}}'),
    ]
    for pat, rep in substitutions:
        text, count = re.subn(pat, rep, text, count=1)
        if count != 1:
            raise RuntimeError(f'Failed to update {pat} in {header_path}')

    # The firmware clamps against these at every command, so they must track the URDF exactly.
    for macro, index in (('JOINT_DEFAULT_MIN_DEG', 0), ('JOINT_DEFAULT_MAX_DEG', 1)):
        degrees = [math.degrees(angles[j][index]) for j in range(1, 7)]
        rendered = '{' + ', '.join(f'{_fmt(d, 1)}f' for d in degrees) + '}'
        text = _sub_numeric(
            text,
            rf'(#define {macro}\s+)(\{{[^}}]+\}})',
            degrees,
            1,
            rendered,
            header_path,
            macro,
        )

    return _write_if_changed(header_path, original, text)


def _update_kinematics_joint_limits(script_path: str, angles: Dict[int, Tuple[float, float]]) -> bool:
    """Rewrite the JOINT_LIMITS clamp in arm_kinematics.py from the URDF travel limits."""
    if not os.path.isfile(script_path):
        return False
    with open(script_path, 'r', encoding='utf-8') as f:
        original = f.read()

    flat = [value for j in range(1, 7) for value in angles[j]]
    rows = '\n'.join(
        f'    ({_fmt(angles[j][0], 5)}, {_fmt(angles[j][1], 5)}),' for j in range(1, 7)
    )
    text = _sub_numeric(
        original,
        r'(JOINT_LIMITS: List\[Tuple\[float, float\]\] = \[\n)(.*?)(\n\])',
        flat,
        5,
        rows,
        script_path,
        'JOINT_LIMITS',
    )

    return _write_if_changed(script_path, original, text)


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(
            'Sync motion parameters from calibration_profile.json and joint travel limits from '
            'sml_arm_macro.xacro into MoveIt 2, ros2_control, the firmware defaults, and the '
            'host IK clamp.'
        )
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
    kin_path = os.path.join(root, 'src', 'sml_arm_control', 'scripts', 'arm_kinematics.py')

    for required in (yaml_path, xacro_path, ctrl_xacro_path, fw_cfg_path):
        if not os.path.isfile(required):
            print(f'ERROR: expected file not found: {required}', file=sys.stderr)
            return 1

    try:
        specs = _load_joint_specs(cal_path)
        angles = _read_urdf_angle_limits(xacro_path)
    except (KeyError, ValueError, RuntimeError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        return 1

    results = [
        (yaml_path, _update_joint_limits_yaml(yaml_path, specs)),
        (xacro_path, _update_urdf_macro(xacro_path, specs)),
        (ctrl_xacro_path, _update_ros2_control_xacro(ctrl_xacro_path, specs, angles)),
        (fw_cfg_path, _update_firmware_robot_config(fw_cfg_path, specs, angles)),
        (kin_path, _update_kinematics_joint_limits(kin_path, angles)),
    ]

    print(f'Motion parameters from: {cal_path}')
    print(f'Travel limits from:     {xacro_path}')
    for j in range(1, 7):
        ppr, gear, spd_deg, acc_deg, spd_rad, acc_rad = specs[j]
        lo_rad, hi_rad = angles[j]
        print(
            f'  dof_joint{j}: PPR={ppr}, GEAR={gear:5.1f}, '
            f'{spd_deg:6.2f} deg/s ({spd_rad:.4f} rad/s), '
            f'{acc_deg:6.2f} deg/s^2 ({acc_rad:.4f} rad/s^2), '
            f'travel [{math.degrees(lo_rad):7.1f}, {math.degrees(hi_rad):6.1f}] deg '
            f'([{lo_rad:.5f}, {hi_rad:.5f}] rad)'
        )

    _report_profile_drift(cal_path, _load_profile_angle_limits(cal_path), angles)

    rewritten = sum(1 for _, changed in results if changed)
    print(f'Targets ({rewritten} rewritten, {len(results) - rewritten} already in sync):')
    for path, changed in results:
        print(f'  [{"written" if changed else "  ok   "}] {path}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
