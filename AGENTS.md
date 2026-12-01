# SML-Arm Workspace Agent Guide

Compact project context for `/home/hung/sml_arm_ws` (`git@github.com:tranhungtdh06/SML_ARM.git`, branch `main`).

## Architecture & Packages
- **ROS 2 Jazzy (`src/`)**: Colcon-ready workspace at repo root (`colcon build --symlink-install`).
  - `sml_arm_description`: Xacro/URDF (`sml_arm_macro.xacro`, `sml_arm.ros2_control.xacro`, `sml_arm.gazebo.xacro`), 6-DOF + 2-finger parallel gripper, `visual/` (~17 MB) & `collision/` (~120 KB, used when `fast_visual:=true`).
  - `sml_arm_control`: `sml_arm_controllers.yaml` (sim/mock), `sml_arm_hardware_controllers.yaml` (real ESP32), `arm_kinematics.py`, `arm_commander.py`, `arm_control_gui.py` (PyQt5), `pick_and_place_demo.py`, `sync_calibration.py`.
  - `sml_arm_gazebo`: Gazebo Harmonic `empty_arm_world.sdf` (250 Hz physics, `pick_table`, `place_table`, `pick_cube`).
  - `sml_arm_moveit_config`: SRDF (`arm` + `gripper`), KDL kinematics, OMPL + Pilz PTP, `joint_limits.yaml`.
  - `sml_arm_hardware`: Real-time C++ `hardware_interface::SystemInterface` (`sml_arm_hardware/SmlArmHardware`) with `SerialTransport` (`921600` baud, `~HUPCL`, `ASYNC_LOW_LATENCY`, batched frame buffer), services (`/sml_arm_hardware/set_zero`, `/estop`, `/clear_estop`), `/sml_arm_hardware/status`, and `esp32_emulator.py` PTY test harness.
  - `sml_arm_bringup`: `sml_arm_sim.launch.py`, `sml_arm_mock.launch.py`, `sml_arm_moveit.launch.py`, `sml_arm_real.launch.py`.
- **ESP32-S3 Firmware (`firmware/mcu_controller/`)**:
  - PlatformIO (`esp32-s3-devkitc-1`, Arduino, `FastAccelStepper @ 1.4.0`, `-O3`, `921600` baud). Note: `pio` is on Windows, not in this WSL environment; verify firmware changes in WSL via a host `g++ -DSML_HOST_TEST` compile check before pushing.
  - Dual-mode UART0: binary `SM` CRC-16 frames (`100 Hz` Core-1 `RosBridge_MotionTick`, `250 ms` watchdog, `Stepper_StreamTrack`) + ASCII CLI fallback (`Tool_FeedChar`) for `firmware/mcu_controller/tools/sml_arm_gui`.

## Critical Invariants
1. **Protocol Parity**: `firmware/protocol/sml_arm_protocol.h` and `src/sml_arm_hardware/include/sml_arm_hardware/sml_arm_protocol.h` must remain byte-identical (`diff -u`).
2. **Calibration Sync**: `firmware/mcu_controller/tools/sml_arm_gui/calibration_profile.json` is the source of truth for per-joint `PPR`, `GEAR`, `SPEED` (`deg/s`), `ACCEL` (`deg/s²`). `arm_kinematics.py` auto-loads it at runtime; after any edit run `ros2 run sml_arm_control sync_calibration.py` to sync `joint_limits.yaml`, `sml_arm_macro.xacro`, `sml_arm.ros2_control.xacro`, and `robot_config.h`.
3. **Real Hardware (WSL2)**: ESP32-S3 attaches via Windows `usbipd` as `/dev/ttyACM0` (`921600` baud). User homes the arm manually before launching ROS 2 (`auto_zero:=false` by default).
4. **Test Isolation**: Always run background Gazebo/MoveIt/hardware smoke tests in an isolated `ROS_DOMAIN_ID` (e.g., `42`–`45`) and `GZ_PARTITION`, and terminate via process group (`os.killpg`) — never run broad `pkill`.

## Fast Verification Commands
```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon test --packages-select sml_arm_hardware
QT_QPA_PLATFORM=offscreen ros2 run sml_arm_control arm_control_gui.py --self-test
```
