# SML-Arm System Architecture

**SML-Arm** is a full-stack open-source 6-DOF articulated robotic manipulator designed around modular mechanical hardware (`J1`–`J6` stepper motors + harmonic drives and a parallel 2-finger gripper), deterministic embedded control, and a **ROS 2 Jazzy + Gazebo Harmonic + `ros2_control` + MoveIt 2** software stack.

> Safety gaps, silent-failure modes and known inconsistencies are tracked separately in
> [`docs/RISK_REGISTER.md`](RISK_REGISTER.md). Read it before powering real hardware.

---

## The One Branch Point

Everything below the trajectory controller is decided by **one `<plugin>` tag**, selected by two
xacro arguments in [`sml_arm.ros2_control.xacro`](../src/sml_arm_description/urdf/sml_arm.ros2_control.xacro).
There is no other fork in the stack:

| `use_sim` | `use_fake_hardware` | Plugin loaded | `controller_manager` lives in | Command interfaces |
| :--- | :--- | :--- | :--- | :--- |
| `true` | — | `gz_ros2_control/GazeboSimSystem` | **the Gazebo server process** | `position` |
| `false` | `true` | `mock_components/GenericSystem` | `ros2_control_node` | `position` |
| `false` | `false` | `sml_arm_hardware/SmlArmHardware` | `ros2_control_node` | `position` + `velocity` |

In simulation the controller YAML reaches Gazebo **through the URDF**, via the `<parameters>` tag
of the `gz_ros2_control-system` plugin in
[`sml_arm.gazebo.xacro`](../src/sml_arm_description/urdf/sml_arm.gazebo.xacro) — which is why
`sml_arm_sim.launch.py` passes `sim_controllers_yaml:=` into xacro and starts no `ros2_control_node`
of its own.

---

## End-to-End Stack Overview

```mermaid
flowchart TB
    subgraph UI["User & Planning Layer (ROS 2 Host PC)"]
        GUI["Control Studio GUI (arm_control_gui.py / PyQt5)"]
        CLI["CLI Nodes (pick_and_place_demo.py, draw_rectangle_demo.py, arm_commander.py)"]
        RVIZ["RViz2 MotionPlanning (use_moveit:=true)"]
        MOVEIT["MoveIt 2 move_group (KDL FK/IK, OMPL + TOTG + Ruckig, Pilz PTP)"]
    end

    subgraph DESC["Description Layer"]
        XACRO["xacro -> /robot_description"]
        RSP["robot_state_publisher (/tf, /tf_static @ 30 Hz)"]
    end

    subgraph CTRL["Control & Abstraction Layer (controller_manager, update_rate 100 Hz)"]
        CM["controller_manager"]
        JSB["joint_state_broadcaster (/joint_states at the loop rate)"]
        ATC["arm_trajectory_controller (JointTrajectoryController)"]
        GC["gripper_controller (JointGroupPositionController)"]
    end

    subgraph SIM["Simulation Target (use_sim:=true)"]
        GZPLUGIN["gz_ros2_control/GazeboSimSystem"]
        GZ["Gazebo Harmonic (empty_arm_world.sdf, 4 ms / 250 Hz physics, DART)"]
        CLK["ros_gz_bridge: /clock only (GZ_TO_ROS)"]
    end

    subgraph MOCK["Mock Target (use_fake_hardware:=true)"]
        GENERIC["mock_components/GenericSystem (calculate_dynamics: true)"]
    end

    subgraph HW["Physical Target (implemented)"]
        IFACE["sml_arm_hardware/SmlArmHardware (SystemInterface + rx/tx threads)"]
        SER["SerialTransport: USB-UART, 921600 baud, SM frames + CRC-16-CCITT"]
        MCU["ESP32-S3: CommsTask (Core 0) + MotionTask (Core 1, 1 kHz) + 100 kHz DDS step ISR"]
        ELEC["Stepper Drivers, 24V/48V PSU & E-Stop Loop (TBD)"]
        MECH["J1-J6 Stepper + Harmonic Drives & Parallel Gripper"]
    end

    XACRO --> RSP
    XACRO --> CM
    XACRO --> MOVEIT

    GUI -->|"/arm_trajectory_controller/joint_trajectory (RT jog, 30 Hz)"| ATC
    GUI -->|"/arm_trajectory_controller/follow_joint_trajectory (Direct Cubic)"| ATC
    GUI -->|"/gripper_controller/commands"| GC
    GUI <-->|"/compute_fk, /compute_ik, /move_action"| MOVEIT
    CLI -->|"/arm_trajectory_controller/follow_joint_trajectory"| ATC
    CLI -->|"/gripper_controller/commands"| GC
    MOVEIT -->|"/arm_trajectory_controller/follow_joint_trajectory"| ATC
    RVIZ <--> MOVEIT

    CM --- JSB
    CM --- ATC
    CM --- GC
    JSB -->|"/joint_states"| RSP
    JSB -->|"/joint_states"| GUI
    JSB -->|"/joint_states"| MOVEIT

    CM <--> GZPLUGIN
    GZPLUGIN <--> GZ
    CLK -->|"use_sim_time: true on every node"| CTRL

    CM <--> GENERIC

    CM <--> IFACE
    IFACE <--> SER
    SER <--> MCU
    MCU -->|"STEP / DIR"| ELEC
    ELEC --> MECH
```

Only `ELEC` is still a template: the `ENABLE` line and the electrical E-Stop loop are unbuilt
([R-02](RISK_REGISTER.md#r-02)), and `hardware/` / `electrical/` hold no real design yet
([R-10](RISK_REGISTER.md#r-10)). Every software layer above it exists and runs.

---

## ROS 2 Package Breakdown (`src/`)

| Package | Role | Key Files |
| :--- | :--- | :--- |
| `sml_arm_description` | Xacro/URDF kinematics, inertial data, visual & collision STLs, RViz viewer | `urdf/sml_arm_macro.xacro`, `urdf/sml_arm.ros2_control.xacro`, `urdf/sml_arm.gazebo.xacro`, `launch/display.launch.py` |
| `sml_arm_control` | `ros2_control` YAML, kinematics solver, CLI utilities & PyQt5 GUI | `config/sml_arm_controllers.yaml`, `config/sml_arm_hardware_controllers.yaml`, `scripts/arm_kinematics.py`, `scripts/arm_commander.py`, `scripts/arm_control_gui.py`, `scripts/pick_and_place_demo.py`, `scripts/draw_rectangle_demo.py`, `scripts/analyze_trajectory.py`, `scripts/sync_calibration.py` |
| `sml_arm_gazebo` | Gazebo Harmonic world with Pick-and-Place workcell and clock bridge | `worlds/empty_arm_world.sdf`, `config/gz_bridge.yaml` |
| `sml_arm_moveit_config` | MoveIt 2 SRDF (`arm` + `gripper` groups), KDL kinematics, OMPL & Pilz pipelines | `config/sml_arm.srdf`, `config/kinematics.yaml`, `config/joint_limits.yaml`, `config/moveit_controllers.yaml`, `config/ompl_planning.yaml`, `config/ompl_totg_planning.yaml`, `launch/move_group.launch.py` |
| `sml_arm_hardware` | C++ `hardware_interface::SystemInterface` for the ESP32-S3, with its own serial transport | `src/sml_arm_hardware.cpp`, `src/serial_transport.cpp`, `scripts/esp32_emulator.py`, `test/test_protocol_and_transport.cpp` |
| `sml_arm_bringup` | Unified entrypoints for Gazebo sim, mock hardware, real hardware, and MoveIt 2 + GUI | `launch/sml_arm_sim.launch.py`, `launch/sml_arm_mock.launch.py`, `launch/sml_arm_real.launch.py`, `launch/sml_arm_moveit.launch.py` |

`sml_arm_gazebo/launch/gazebo.launch.py` also exists but spawns no controllers and is referenced
by nothing; treat the bringup launches as the supported entry points.

---

## Entry Points

| Command | What it starts |
| :--- | :--- |
| `pixi run moveit` | `sml_arm_moveit.launch.py` — **`use_sim` defaults to `true`**, so this is the full Gazebo stack: sim + `move_group` + MoveIt-parameterised RViz + GUI |
| `pixi run mock` | the same launch with `use_sim:=false` — mock hardware instead of Gazebo |
| `pixi run sim` | `sml_arm_sim.launch.py fast_visual:=true use_rviz:=false` — Gazebo and controllers only, with nothing driving them |
| `pixi run real` | `sml_arm_real.launch.py` — `use_moveit:=true`, `use_gui:=true`, `use_rviz:=false` |
| `pixi run demo` | MoveIt's own `demo.launch.py` with fake controllers; no robot, no sim |
| `pixi run display` | `robot_state_publisher` + `joint_state_publisher_gui` + RViz; URDF inspection only |

`sml_arm_moveit.launch.py` includes the sim or mock bringup with `use_rviz`, `use_moveit` and
`use_gui` all forced to `false`, then supplies its own `move_group`, RViz and GUI. Nesting it is
how the two layers stay composable.

In `sml_arm_mock.launch.py` and `sml_arm_sim.launch.py`, **`use_moveit` defaults to the value of
`use_gui`** ([R-20](RISK_REGISTER.md#r-20)): the GUI's Generator selector starts on a MoveIt
entry, so asking for the GUI also starts the planner it is configured to use. The RViz config in
turn follows `use_moveit` ([R-19](RISK_REGISTER.md#r-19)) — `moveit.rviz` with MotionPlanning when
`move_group` is guaranteed, the plain `sml_arm.rviz` otherwise.

---

## Control Paths

1. **Real-Time Jogging (`Real-Time Jog` enabled in Control Studio GUI)**
   Joint sliders, joint `-`/`+` buttons, and Cartesian TCP jog buttons solve Damped-Least-Squares
   (DLS) IK locally in `< 0.5 ms` and publish single-point `JointTrajectory` messages to
   `/arm_trajectory_controller/joint_trajectory`, coalesced to `30 Hz`, bypassing action
   handshakes for instant visual response.

2. **Collision-Aware Planning (MoveIt 2)**
   `move_group` exposes `/compute_fk`, `/compute_ik`, and `/move_action` using
   `KDLKinematicsPlugin` (`TRAC-IK` available as a commented alternative in `kinematics.yaml`).
   Three pipelines are registered, and the two OMPL ids read as the opposite of what they do
   ([R-17](RISK_REGISTER.md#r-17)):

   | `pipeline_id` | Response adapter chain |
   | :--- | :--- |
   | `ompl` (default) | TOTG → **Ruckig** → ValidateSolution → DisplayMotionPath |
   | `ompl_totg` | TOTG → ValidateSolution → DisplayMotionPath |
   | `pilz_industrial_motion_planner` | PTP / LIN, with `MoveGroupSequenceAction` |

   **Both OMPL pipelines run TOTG**; the plainly-named one *also* runs Ruckig, so `ompl_totg` is
   the narrower pipeline despite the longer name. The GUI shows descriptive labels and carries the
   raw id as Qt item data so the display can be accurate without changing the wire format.

3. **Direct `ros2_control` (UNPLANNED)**
   The goal is packed into a **one-point** `FollowJointTrajectory` and handed to the controller,
   which splines to it with a cubic. There is no collision check, no joint-limit validation, no
   planning scene and no path — only a destination. `arm_commander.py` always uses this path.
   When a MoveIt generator is selected but `/move_action` is unavailable, the GUI first waits out
   the startup race and then, if the absence is real, asks the operator before falling back
   ([R-16](RISK_REGISTER.md#r-16), [R-20](RISK_REGISTER.md#r-20)).

4. **Gripper**
   `Float64MultiArray` on `/gripper_controller/commands`. No action, and **not through MoveIt** —
   `moveit_controllers.yaml` declares no gripper controller ([R-11](RISK_REGISTER.md#r-11)).

5. **Low-Spec PC Mode (`fast_visual:=true`)**
   Substitutes the lightweight `collision/` STL meshes (`~128 KB` total) for Gazebo visual
   rendering instead of the high-poly `visual/` CAD STLs (`~17 MB`), combined with `250 Hz`
   (`4 ms`) Gazebo physics, disabled shadows, and `30 Hz` dirty-flagged GUI canvas redraws.

---

## Loop Rates

| Rate | What runs there |
| :--- | :--- |
| `100 kHz` | DDS step-pulse ISR in ESP32-S3 IRAM (80 MHz APB ÷ 8 = 10 MHz, alarm at 100 ticks = 10 µs) |
| `1 kHz` | `Stepper_MotionTask`, pinned to Core 1 — tracking, velocity envelope, extrapolation |
| `250 Hz` | Gazebo physics step (`max_step_size: 0.004`) |
| `100 Hz` | `controller_manager` **configured** rate, and the host→MCU command stream |
| `30 Hz` | `robot_state_publisher`, `JointTrajectoryController` state topic, GUI canvas |
| `20 Hz` | `action_monitor_rate` |

The `controller_manager` rate is **achieved in mock and on real hardware but not in Gazebo**.
A 100 Hz period is 10 ms = 2.5 physics steps, which is not an integer, so the plugin fires every
3 steps: 250 / 3 = **83.3 Hz**, measured. The behavioural effect was measured and is nil, because
sim commands position only; see [R-18](RISK_REGISTER.md#r-18) for the numbers and why the physics
step is deliberately left alone.

---

## Firmware Motion Engine (`firmware/mcu_controller/`)

The engine is **native ESP-IDF + FreeRTOS, written for this project** — `platformio.ini` states
"no FastAccelStepper" explicitly.

```
Core 0 — RosBridge_CommsTask        prio MAX-3, 4096 B stack
  parse SM frames, verify CRC-16-CCITT
  CONFIG frame: rad x 57.2957795 -> deg -> Robot_UpdateConfig
  CMD frame:    target angles + feedforward velocities
  250 ms watchdog

Core 1 — Stepper_MotionTask         prio MAX-2, 1 kHz (one FreeRTOS tick per iteration)
  tapered extrapolation (20 / 35 ms)
  braking-bounded velocity envelope: v_env = sqrt(v_ff^2 + 2*a_brake*err)
  tracker gain Kp = 45.0, via Stepper_StreamTrack

IRAM  — 100 kHz step ISR
  DDS phase accumulator, increment capped at 2^31 -> 50,000 steps/s ceiling
  STEP raised, cleared on the next tick -> 10 µs pulse width
  posSteps++ : dead-reckoned, no encoder
```

`RosBridge_MotionTick()` still exists in the header and the source but is an **empty stub that
nothing calls**; motion lives entirely in `Stepper_MotionTask`.

Angle-to-step conversion happens in exactly one place,
[`joint.cpp:25`](../firmware/mcu_controller/lib/joint/joint.cpp#L25):

```
steps = round(angle_deg x PPR x GEAR / 360)       (negated when inverted)
```

The URDF contains **no `<transmission>` tags**, so `ros2_control` performs no gear reduction —
`dof_jointN` is the harmonic-drive output shaft and the ratio exists only in firmware.

| Joint | PPR | Gear | steps/deg | Resolution | Speed headroom to the 50 kstep/s ceiling |
| :--- | :--- | :--- | :--- | :--- | :--- |
| J1, J3 | 1600 | 100:1 | 444.444 | 8.10″ | 4.5× (ceiling ≈ 112 °/s) |
| J2 | 1600 | 80:1 | 355.556 | 10.12″ | 7.0× (ceiling ≈ 141 °/s) |
| J4–J6 | 1600 | 50:1 | 222.222 | 16.20″ | 5.6× (ceiling ≈ 225 °/s) |

See [R-09](RISK_REGISTER.md#r-09): raising `SPEED` past the ceiling clips the pulse train with no
error, ACK failure or status flag.

---

## Sources of Truth

Two, by design — see invariant 2 in [`AGENTS.md`](../AGENTS.md):

| Source | Owns | Propagated by `sync_calibration.py` to |
| :--- | :--- | :--- |
| `sml_arm_macro.xacro` `<limit lower/upper>` | per-joint **travel limits** | `sml_arm.ros2_control.xacro`, `robot_config.h`, `arm_kinematics.py` |
| `calibration_profile.json` | `PPR`, `GEAR`, `SPEED`, `ACCEL` | `joint_limits.yaml`, `sml_arm.ros2_control.xacro`, `robot_config.h`, `arm_kinematics.py` |

The URDF owns travel limits because MoveIt 2, Gazebo and RViz read joint position limits straight
out of it and cannot be pointed at another file. `MIN`/`MAX` in `calibration_profile.json` is
advisory; the sync script reports when it has gone stale. See
[R-05](RISK_REGISTER.md#r-05) for the full propagation map.
