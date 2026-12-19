# SML-Arm Trajectory Benchmark & Tuning Guide

This guide explains how to run trajectory benchmarks in simulation (Gazebo Harmonic or mock hardware), generate and read diagnostic plots, and tune motion parameters safely for open-loop stepper motors driving harmonic gearboxes (J1/J3: `100:1`, J2: `80:1`, J4–J6: `50:1`, `1600` microsteps/rev).

---

## 1. Prerequisites & Build

Always source ROS 2 Jazzy and your workspace overlay before running commands:

```bash
cd /home/hung/sml_arm_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select sml_arm_control sml_arm_moveit_config sml_arm_description
source install/setup.bash
```

Quick offline sanity check (runs a synthetic cubic-spline pick-and-place cycle without launching Gazebo):

```bash
ros2 run sml_arm_control analyze_trajectory.py \
  --self-test \
  --output-dir benchmark_results
```

---

## 2. How to Start & Record a Benchmark

Use an isolated `ROS_DOMAIN_ID` and `GZ_PARTITION` so simulation traffic does not collide with other ROS 2 nodes.

### Option A: Live Gazebo Harmonic Benchmark (`/joint_states`)

Open **3 terminals** (source `/opt/ros/jazzy/setup.bash` and `install/setup.bash` in each):

1. **Terminal 1 — Start Gazebo Simulation** (headless for faster, deterministic runs; omit `headless:=true` if you want the 3D window):
   ```bash
   ROS_DOMAIN_ID=43 GZ_PARTITION=sml_bench ros2 launch sml_arm_bringup sml_arm_sim.launch.py \
     headless:=true fast_visual:=true use_rviz:=false use_gui:=false
   ```
   Wait until `/arm_trajectory_controller/follow_joint_trajectory` appears in `ROS_DOMAIN_ID=43 ros2 action list`.

2. **Terminal 2 — Start the Trajectory Recorder**:
   ```bash
   ROS_DOMAIN_ID=43 ros2 run sml_arm_control analyze_trajectory.py \
     --record \
     --source joint_states \
     --use-sim-time \
     --auto-stop-idle 3.0 \
     --label baseline_gazebo \
     --output-dir benchmark_results
   ```
   - `--wait-motion` is on by default: recording begins automatically on the first joint movement.
   - `--auto-stop-idle 3.0` stops recording 3.0 s after motion ends (long enough to span the 0.5–0.6 s gripper pauses without cutting off mid-cycle).
   - Use `--duration 45` instead if you want a fixed capture window, or press `Ctrl+C` to stop manually.

3. **Terminal 3 — Execute the Motion Sequence**:
   ```bash
   ROS_DOMAIN_ID=43 ros2 run sml_arm_control pick_and_place_demo.py
   ```
   When the demo finishes and the arm rests for 3 s, Terminal 2 prints the report and writes:
   - `benchmark_results/baseline_gazebo_timeseries.csv`
   - `benchmark_results/baseline_gazebo_summary.json`
   - `benchmark_results/baseline_gazebo_plots.png`

### Option B: Recording MoveIt Planned Trajectories (`/display_planned_path`)

When testing MoveIt 2 planners (OMPL TOTG/Ruckig, Pilz PTP/LIN) before execution:

```bash
ROS_DOMAIN_ID=43 ros2 run sml_arm_control analyze_trajectory.py \
  --record \
  --source planned_path \
  --use-sim-time \
  --label ompl_ruckig_plan \
  --output-dir benchmark_results
```
Trigger a plan in MoveIt / RViz (or via `move_group`). Planned trajectories are clean analytical points, so `analyze_trajectory.py` defaults to `--smooth-window 0` for `planned_path`.

### Option C: Re-analyzing & Plotting Offline CSVs

If you want to re-compute metrics with different smoothing or gear ratios without re-running Gazebo:

```bash
ros2 run sml_arm_control analyze_trajectory.py \
  --input benchmark_results/baseline_gazebo_timeseries.csv \
  --smooth-window 5 \
  --label baseline_recheck \
  --output-dir benchmark_results
```

### Comparing Multiple Runs Side-by-Side

```bash
ros2 run sml_arm_control analyze_trajectory.py \
  --compare benchmark_results/*_summary.json
```

---

## 3. How to Examine the Results & Plots

`analyze_trajectory.py` outputs a **5-panel PNG plot** (`<label>_plots.png`) and a **console/JSON summary**. Here is what to look for in each section:

### Panel 1: Joint Positions (deg)
- Verify smooth transitions without overshoot or oscillation.
- Watch `J5` (purple): whenever `J5` crosses `0°`, the wrist enters a kinematic singularity where `J4` and `J6` axes become collinear.

### Panel 2: Stepper Motor Shaft RPM
- Formula used: $\text{RPM}_i = \frac{|\dot{q}_i|}{2\pi} \cdot 60 \cdot \text{Gear}_i$.
- **Green dashed line (`300 RPM`)** and **Red dashed line (`600 RPM`)**:
  - **Target operating band**: keep peak motor speed around **250–450 RPM** (`<= 600 RPM`). Above 600 RPM, NEMA 17/23 open-loop steppers lose pull-out torque rapidly and risk stalling under gravity load.
  - **Zero-velocity dips**: in stop-and-go sequences (like unblended `pick_and_place_demo.py`), RPM drops to `0` at every intermediate waypoint, increasing cycle time and forcing repeated accel/decel ramps.

### Panel 3: Joint Acceleration (rad/s²)
- Compare peaks against `max_acceleration` in `src/sml_arm_moveit_config/config/joint_limits.yaml`.
- Look at `Acc%` in the console table:
  - **Ideal**: `<= 100%`.
  - **Warning (`> 100%`)**: sharp vertical jumps or sawtooth spikes at segment boundaries indicate discontinuous acceleration (e.g., cubic-spline boundary transitions or un-smoothed controller steps).

### Panel 4: Joint Jerk (rad/s³)
- Jerk is the rate of change of acceleration ($\dddot{q}$). High jerk excites mechanical resonance in harmonic drives and causes stepper step-loss.
- **Target**:
  - J1/J3 (`100:1`): `<= 1.5 rad/s³`
  - J2 (`80:1`): `<= 1.2 rad/s³`
  - J4–J6 (`50:1`): `<= 2.5 rad/s³`
- **Red flag**: spikes of `10–20 rad/s³` at segment transitions (observed in the `baseline_gazebo` cubic-spline run: `15.42 rad/s³` peak on J5). Switching to S-curve / Ruckig jerk-limited trajectories or waypoint blending suppresses these spikes.

### Panel 5: Jacobian Singularity ($\kappa$ and $\sigma_{\min}$)
- **Red curve (log scale)**: Condition number $\kappa = \sigma_{\max} / \sigma_{\min}$.
- **Blue curve (right axis)**: Minimum singular value $\sigma_{\min}$.
- **Dotted red line (`κ = 50`)**: Singularity warning threshold.
  - $\kappa \gg 50$ or $\sigma_{\min} < 0.02$ means small Cartesian velocities require huge joint velocities in `J4`/`J6` (or `J2`/`J3` near full reach).
  - Check `Active time near singularity` (`Sing%`) and `Min |J5|` in the summary to confirm whether waypoints or paths pass through `J5 ≈ 0°`.

---

## 4. What Parameters to Tweak to Improve Performance

### A. Joint Speed, Accel & Jerk Limits (Motor Torque vs. Cycle Time)
**Source of truth for velocity & accel**: `firmware/mcu_controller/tools/sml_arm_gui/calibration_profile.json`
(travel limits live in `sml_arm_macro.xacro` instead — see invariant 2 in `AGENTS.md`)

1. Edit `SPEED` (deg/s) and `ACCEL` (deg/s²) per joint in `calibration_profile.json`:
   - **To reduce cycle time** (if `PeakRPM < 350` and `Acc% <= 100%` with no tracking error): modestly raise `SPEED` (e.g., J1/J3 from `25°/s` toward `30°/s`, J4–J6 from `40°/s` toward `50°/s`).
   - **To prevent step loss under payload**: lower `SPEED` and `ACCEL` on `J2` (`80:1` shoulder) and `J3` (`100:1` elbow) first, since they carry the highest gravity torque.
2. Sync changes across MoveIt, URDF, `ros2_control`, and firmware:
   ```bash
   ros2 run sml_arm_control sync_calibration.py
   ```
3. Tune **jerk limits** (`max_jerk`) in `src/sml_arm_moveit_config/config/joint_limits.yaml`:
   - Lower `max_jerk` (e.g., `1.2 -> 0.8 rad/s³`) for softer starts/stops and less vibration.
   - Raise `max_jerk` (e.g., `1.5 -> 2.5 rad/s³`) for crisper cornering and shorter cycle time when using jerk-limited planners (Ruckig).

### B. Cartesian Limits (Pilz `LIN` / `CIRC` Moves)
File: `src/sml_arm_moveit_config/config/pilz_cartesian_limits.yaml`
- `max_trans_vel` (m/s): currently `0.18`. Increase slightly (`0.22–0.25`) for faster linear approach/retract; decrease (`0.10–0.12`) if wrist joints hit velocity limits during linear moves.
- `max_trans_acc` / `max_trans_dec` (m/s²): currently `0.30` / `-0.40`. Keep magnitude `<= 0.5 m/s²` to avoid stalling steppers during Cartesian deceleration.
- `max_rot_vel` (rad/s): currently `0.45`.

### C. Global Speed Scaling
- In `src/sml_arm_moveit_config/config/joint_limits.yaml`: `default_velocity_scaling_factor` and `default_acceleration_scaling_factor` (`0.1` to `1.0`) let you safely dial down all MoveIt motions during initial real-hardware testing (e.g., `0.3`–`0.5` first, then `1.0`).
- In `pick_and_place_demo.py`: pass `--speed-scale 0.5` (slower) or `--speed-scale 1.2` (faster).

### D. Singularity & Smoothness Tuning (Noise vs. Detail)
- When analyzing `/joint_states` from Gazebo or real hardware, `--smooth-window 5` (default) reduces finite-difference quantization noise in acceleration and jerk. Use `--smooth-window 0` on analytical MoveIt `planned_path` trajectories so real planner jerk spikes are not masked.
- Avoid placing intermediate `ready` / `pre_pick` / `pre_place` poses with `J5` on opposite sides of `0°` unless necessary; keeping `J5` on one side (e.g., `J5 < -0.2 rad` or `J5 > +0.2 rad`) eliminates wrist-singularity spikes ($\kappa > 10^4$).
