# SML-Arm Workspace Agent Guide

Compact project context for `D:\SMLab\Big_SML_ARM` (Windows native via Pixi) and `/home/hung/sml_arm_ws` (Linux/WSL2) — repo `https://github.com/tranhungtdh06/SML_ARM.git`, branch `main`.

## Architecture & Packages
- **Unified Windows/Linux Environment (`pixi.toml`)**: RoboStack `ros-jazzy` + `conda-forge` (`win-64` with `vs2022_win-64`, `linux-64`). Auto-activates `install/setup.bat` (Windows) or `install/setup.bash` (Linux). Run `pixi task list` for all 22 workflow tasks (`build`, `test`, `mock`, `real`, `gui`, `sync-calib`, `fw-build`, `fw-upload`, `fw-gui`, etc.).
- **ROS 2 Jazzy (`src/`)**: Colcon workspace at repo root (`pixi run build` uses `--merge-install` on Windows, `--symlink-install` on Linux).
  - `sml_arm_description`: Xacro/URDF (`sml_arm_macro.xacro`, `sml_arm.ros2_control.xacro`, `sml_arm.gazebo.xacro`), 6-DOF + 2-finger parallel gripper, `visual/` (~17 MB) & `collision/` (~120 KB, `fast_visual:=true`).
  - `sml_arm_control`: `sml_arm_controllers.yaml` (sim/mock), `sml_arm_hardware_controllers.yaml` (real ESP32), `arm_kinematics.py`, `arm_commander.py`, `arm_control_gui.py` (PyQt5), `pick_and_place_demo.py`, `draw_rectangle_demo.py`, `analyze_trajectory.py`, `sync_calibration.py`.
  - `sml_arm_gazebo`: Gazebo Harmonic `empty_arm_world.sdf` (250 Hz physics, `pick_table`, `place_table`, `pick_cube`).
  - `sml_arm_moveit_config`: SRDF (`arm` + `gripper`), KDL kinematics, OMPL + Pilz PTP, `joint_limits.yaml`.
  - `sml_arm_hardware`: Real-time C++ `hardware_interface::SystemInterface` (`sml_arm_hardware/SmlArmHardware`) with cross-platform `SerialTransport` (`921600` baud; Win32 `CreateFileA`/`DCB`/`COMMTIMEOUTS` on `#ifdef _WIN32` for `COMx`, POSIX `~HUPCL` + `ASYNC_LOW_LATENCY` on Linux), services (`/sml_arm_hardware/set_zero`, `/estop`, `/clear_estop`), `/sml_arm_hardware/status`, and `esp32_emulator.py` PTY test harness (POSIX-only unit test guarded by `#ifndef _WIN32`).
  - `sml_arm_bringup`: `sml_arm_sim.launch.py`, `sml_arm_mock.launch.py`, `sml_arm_moveit.launch.py`, `sml_arm_real.launch.py` (defaults `serial_port` to `COM32` on Windows, `/dev/ttyACM0` on Linux). `sml_arm_moveit.launch.py` defaults to **`use_sim:=true`**, so it is the full Gazebo stack unless given `use_sim:=false`.
- **ESP32-S3 Firmware (`firmware/mcu_controller/`)**:
  - PlatformIO (`esp32-s3-devkitc-1`, `espressif32 @ 6.13.0`, Arduino, `-O3`, `921600` baud, dynamic port detection in `platformio.ini`). On Windows, `pio` lives at `%USERPROFILE%\.platformio\penv\Scripts\pio.exe` (`pixi run fw-build` / `pixi run fw-upload`).
  - **Motion engine is native ESP-IDF + FreeRTOS, written for this project — not FastAccelStepper** (`platformio.ini:26` says so explicitly). Three tiers:
    - `100 kHz` step ISR in IRAM (80 MHz APB / 8 = 10 MHz, alarm at 100 ticks = 10 us): DDS phase accumulator, `STEP` raised and cleared on the next tick for a `10 us` pulse, `posSteps` dead-reckoned. Phase increment is capped at `2^31`, bounding the pulse train at `50,000` steps/s.
    - `1 kHz` `Stepper_MotionTask` pinned to **Core 1**: the rate comes from `vTaskDelayUntil(&lastWake, 1)` at the 1000 Hz FreeRTOS tick, **not** from `MOTION_LOOP_RATE_HZ` -- that macro and `ROS_STREAM_RATE_HZ` are declared in `robot_config.h` and referenced nowhere. Tapered extrapolation (`20`/`35 ms`), braking-bounded velocity envelope `v_env = sqrt(v_ff^2 + 2*a_brake*err)`, tracker `Kp = 45.0`, applied via `Stepper_StreamTrack`.
    - `RosBridge_CommsTask` pinned to **Core 0**: frame parsing and the `250 ms` watchdog.
    - `RosBridge_MotionTick()` is an **empty stub that nothing calls** — it survives only as a declaration. Do not look for motion there.
  - Dual-mode UART0: binary `SM` CRC-16-CCITT frames (host streams at `100 Hz`) + ASCII CLI fallback (`Tool_FeedChar`) for `firmware/mcu_controller/tools/sml_arm_gui` (saves/auto-applies `calibration_profile.json`).
  - Angle-to-step conversion lives in exactly one place, `joint.cpp:25`: `steps = round(angle_deg * PPR * GEAR / 360)`. The URDF has **no `<transmission>` tags**, so `ros2_control` applies no gear reduction; `dof_jointN` is the harmonic-drive output shaft. `PPR` is `1600` on all six; gears are `100:1` (J1, J3), `80:1` (J2), `50:1` (J4-J6).

## Critical Invariants & Platform Notes
1. **Protocol Parity**: `firmware/protocol/sml_arm_protocol.h` and `src/sml_arm_hardware/include/sml_arm_hardware/sml_arm_protocol.h` must remain byte-identical.
2. **Calibration Sync** — two sources of truth, by design:
   - `firmware/mcu_controller/tools/sml_arm_gui/calibration_profile.json` owns per-joint `PPR`, `GEAR`, `SPEED` (`deg/s`), `ACCEL` (`deg/s²`), because the firmware tuning GUI measures and writes them. `arm_kinematics.py` auto-loads it at runtime.
   - `sml_arm_macro.xacro` owns per-joint **travel limits** (`<limit lower/upper>`), because MoveIt 2, Gazebo, and RViz read joint position limits straight out of the URDF and cannot be pointed anywhere else. `MIN`/`MAX` in `calibration_profile.json` is advisory only; `sync_calibration.py` warns when it has gone stale.
   - After editing either source run `pixi run sync-calib` (or `ros2 run sml_arm_control sync_calibration.py`) to sync `joint_limits.yaml`, `sml_arm_macro.xacro`, `sml_arm.ros2_control.xacro`, `robot_config.h`, and the `JOINT_LIMITS` clamp in `arm_kinematics.py`. The script is idempotent: a run that changes nothing leaves the tree clean.
3. **One branch point, three backends**: `sml_arm.ros2_control.xacro` selects `gz_ros2_control/GazeboSimSystem` (`use_sim:=true`), `mock_components/GenericSystem` (`use_fake_hardware:=true`), or `sml_arm_hardware/SmlArmHardware`. Only the real-hardware branch gets a `velocity` command interface. **In simulation there is no `ros2_control_node` process** — `controller_manager` runs inside the Gazebo server, loaded by the `gz_ros2_control-system` plugin, and the controller YAML reaches it *through the URDF* via that plugin's `<parameters>` tag.
4. **Launch argument coupling** (mock and sim only; the real and demo launches are deliberately untouched): `use_moveit` defaults to the value of `use_gui`, because the GUI's Generator selector starts on a MoveIt entry and starting it without `move_group` sends every motion down the unplanned Direct path. The RViz config then follows `use_moveit` — `moveit.rviz` only when `move_group` is guaranteed, since its MotionPlanning display needs `robot_description_semantic`, which `move_group` alone publishes. `use_moveit` remains an independent argument: `use_gui:=true use_moveit:=false` is still available as a deliberate choice.
5. **Sim loop rate is 83.3 Hz, not 100 Hz**: `max_step_size` is `4 ms`, and a 100 Hz period is 2.5 physics steps, so `gz_ros2_control` fires every 3 steps. Measured, with no behavioural effect — see R-18 before changing the physics step.
6. **Real Hardware**: Connect ESP32-S3 at `921600` baud (`COMx` on Windows, `/dev/ttyACM0` via `usbipd` on WSL2). Home manually before launching ROS 2 (`auto_zero:=false` by default) or pass `auto_zero:=true` if already parked at `[0..0]`.
7. **Windows Gazebo Caveat**: RoboStack's Windows `gz_ros2_control` fails/hangs activating controllers (`unconfigured`/`inactive`) and `gz sim -g` is unstable under Windows Ruby/Qt. On Windows, use `pixi run mock` for MoveIt 2 + `ros2_control` + Control Studio 3D GUI simulation, and `pixi run real serial_port:=COMx` for real hardware.
8. **Test Isolation**: Run background ROS 2/Gazebo smoke tests in an isolated `ROS_DOMAIN_ID` (`42`–`49`) and `GZ_PARTITION`, and terminate test process trees cleanly (`taskkill /PID <pid> /T /F` on Windows, `os.killpg` on Linux).

## Known Risks

[`docs/RISK_REGISTER.md`](docs/RISK_REGISTER.md) tracks the safety gaps, silent-failure modes and
documentation inconsistencies, each with a `file:line` citation. Read it before powering real
hardware, and before "fixing" anything in the sim loop rate or the GUI fallback path — several
entries record measurements that refute the obvious fix.

## Fast Verification Commands
- **Windows (Pixi)**:
  ```powershell
  pixi run build
  pixi run test
  pixi run sync-calib
  $env:QT_QPA_PLATFORM="offscreen"; pixi run ros2 run sml_arm_control arm_control_gui.py --self-test
  ```
- **Linux / WSL2**:
  ```bash
  source /opt/ros/jazzy/setup.bash && colcon build --symlink-install && source install/setup.bash
  colcon test --packages-select sml_arm_hardware
  QT_QPA_PLATFORM=offscreen ros2 run sml_arm_control arm_control_gui.py --self-test
  ```
