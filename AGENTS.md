# SML-Arm Workspace Agent Guide

Compact project context for `D:\SMLab\Big_SML_ARM` (Windows native via Pixi) and `/home/hung/sml_arm_ws` (Linux/WSL2) — repo `https://github.com/tranhungtdh06/SML_ARM.git`, branch `main`.

## Architecture & Packages
- **Unified Windows/Linux Environment (`pixi.toml`)**: RoboStack `ros-jazzy` + `conda-forge` (`win-64` with `vs2022_win-64`, `linux-64`). Auto-activates `install/setup.bat` (Windows) or `install/setup.bash` (Linux). Run `pixi task list` for all 22 workflow tasks (`build`, `test`, `mock`, `real`, `gui`, `sync-calib`, `fw-build`, `fw-upload`, `fw-gui`, etc.).
- **ROS 2 Jazzy (`src/`)**: Colcon workspace at repo root (`pixi run build` uses `--merge-install` on Windows, `--symlink-install` on Linux).
  - `sml_arm_description`: Xacro/URDF (`sml_arm_macro.xacro`, `sml_arm.ros2_control.xacro`, `sml_arm.gazebo.xacro`), 6-DOF + 2-finger parallel gripper, `visual/` (~17 MB) & `collision/` (~120 KB, `fast_visual:=true`).
  - `sml_arm_control`: `sml_arm_controllers.yaml` (sim/mock), `sml_arm_hardware_controllers.yaml` (real ESP32), `arm_kinematics.py`, `arm_commander.py`, `arm_control_gui.py` (PyQt5), `pick_and_place_demo.py`, `sync_calibration.py`.
  - `sml_arm_gazebo`: Gazebo Harmonic `empty_arm_world.sdf` (250 Hz physics, `pick_table`, `place_table`, `pick_cube`).
  - `sml_arm_moveit_config`: SRDF (`arm` + `gripper`), KDL kinematics, OMPL + Pilz PTP, `joint_limits.yaml`.
  - `sml_arm_hardware`: Real-time C++ `hardware_interface::SystemInterface` (`sml_arm_hardware/SmlArmHardware`) with cross-platform `SerialTransport` (`921600` baud; Win32 `CreateFileA`/`DCB`/`COMMTIMEOUTS` on `#ifdef _WIN32` for `COMx`, POSIX `~HUPCL` + `ASYNC_LOW_LATENCY` on Linux), services (`/sml_arm_hardware/set_zero`, `/estop`, `/clear_estop`), `/sml_arm_hardware/status`, and `esp32_emulator.py` PTY test harness (POSIX-only unit test guarded by `#ifndef _WIN32`).
  - `sml_arm_bringup`: `sml_arm_sim.launch.py`, `sml_arm_mock.launch.py`, `sml_arm_moveit.launch.py`, `sml_arm_real.launch.py` (defaults `serial_port` to `COM32` on Windows, `/dev/ttyACM0` on Linux).
- **ESP32-S3 Firmware (`firmware/mcu_controller/`)**:
  - PlatformIO (`esp32-s3-devkitc-1`, Arduino, `FastAccelStepper @ 1.4.0`, `-O3`, `921600` baud, dynamic port detection in `platformio.ini`). On Windows, `pio` lives at `%USERPROFILE%\.platformio\penv\Scripts\pio.exe` (`pixi run fw-build` / `pixi run fw-upload`).
  - Dual-mode UART0: binary `SM` CRC-16 frames (`100 Hz` Core-1 `RosBridge_MotionTick`, `250 ms` watchdog, `Stepper_StreamTrack` phase-locked `moveTo`/velocity tracking) + ASCII CLI fallback (`Tool_FeedChar`) for `firmware/mcu_controller/tools/sml_arm_gui` (saves/auto-applies `calibration_profile.json`).

## Critical Invariants & Platform Notes
1. **Protocol Parity**: `firmware/protocol/sml_arm_protocol.h` and `src/sml_arm_hardware/include/sml_arm_hardware/sml_arm_protocol.h` must remain byte-identical.
2. **Calibration Sync** — two sources of truth, by design:
   - `firmware/mcu_controller/tools/sml_arm_gui/calibration_profile.json` owns per-joint `PPR`, `GEAR`, `SPEED` (`deg/s`), `ACCEL` (`deg/s²`), because the firmware tuning GUI measures and writes them. `arm_kinematics.py` auto-loads it at runtime.
   - `sml_arm_macro.xacro` owns per-joint **travel limits** (`<limit lower/upper>`), because MoveIt 2, Gazebo, and RViz read joint position limits straight out of the URDF and cannot be pointed anywhere else. `MIN`/`MAX` in `calibration_profile.json` is advisory only; `sync_calibration.py` warns when it has gone stale.
   - After editing either source run `pixi run sync-calib` (or `ros2 run sml_arm_control sync_calibration.py`) to sync `joint_limits.yaml`, `sml_arm_macro.xacro`, `sml_arm.ros2_control.xacro`, `robot_config.h`, and the `JOINT_LIMITS` clamp in `arm_kinematics.py`. The script is idempotent: a run that changes nothing leaves the tree clean.
3. **Real Hardware**: Connect ESP32-S3 at `921600` baud (`COMx` on Windows, `/dev/ttyACM0` via `usbipd` on WSL2). Home manually before launching ROS 2 (`auto_zero:=false` by default) or pass `auto_zero:=true` if already parked at `[0..0]`.
4. **Windows Gazebo Caveat**: RoboStack's Windows `gz_ros2_control` fails/hangs activating controllers (`unconfigured`/`inactive`) and `gz sim -g` is unstable under Windows Ruby/Qt. On Windows, use `pixi run mock` for MoveIt 2 + `ros2_control` + Control Studio 3D GUI simulation, and `pixi run real serial_port:=COMx` for real hardware.
5. **Test Isolation**: Run background ROS 2/Gazebo smoke tests in an isolated `ROS_DOMAIN_ID` (`42`–`49`) and `GZ_PARTITION`, and terminate test process trees cleanly (`taskkill /PID <pid> /T /F` on Windows, `os.killpg` on Linux).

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
