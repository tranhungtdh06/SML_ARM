# SML-Arm Risk Register

Known risks, gaps, and inconsistencies in the SML-Arm stack as of commit `bbf93e8`
(*Redesign ESP32-S3 dual-core RT firmware and fix streaming overshoot*, 2026-12-02).

This document exists so that anyone powering up real hardware understands what the
software does **not** protect against. Every entry cites the exact file and line it was
derived from, so it can be re-verified or closed as the code changes.

**Severity legend**

| Level | Meaning |
| :--- | :--- |
| **Critical** | Can cause injury or destroy hardware; no software mitigation exists today. |
| **High** | Silently wrong behaviour on real hardware, or a safety limit that can desynchronise. |
| **Medium** | Misleads maintainers, hides regressions, or blocks a documented workflow. |
| **Low** | Correctness or hygiene issue with limited blast radius. |

**Summary**

| ID | Risk | Area | Severity |
| :--- | :--- | :--- | :--- |
| [R-01](#r-01) | Open-loop position; lost steps are undetectable | Firmware / Safety | Critical |
| [R-02](#r-02) | E-Stop is software-only; no ENABLE line, no hardware stop loop | Electrical / Safety | Critical |
| [R-03](#r-03) | Homing is "zero in place"; no limit or home switches | Firmware / Safety | High |
| [R-04](#r-04) | Gripper is a shadow value on real hardware — no actuator driver | Firmware | High |
| [R-05](#r-05) | `sync_calibration.py` does not propagate joint angle limits | Tooling / Safety | High — **resolved in this branch** |
| [R-06](#r-06) | `SML_STATUS_DRIVER_FAULT` is declared but never set | Protocol | Medium |
| [R-07](#r-07) | Documentation describes the pre-redesign firmware | Docs | Medium — **resolved in this branch** |
| [R-08](#r-08) | CI never runs `colcon test`; unit tests are dead weight | CI | Medium |
| [R-09](#r-09) | Step-rate ceiling silently clips configured joint speed | Firmware | Medium |
| [R-10](#r-10) | `hardware/` and `electrical/` are templates; no real design exists | Hardware | Medium |
| [R-11](#r-11) | MoveIt 2 cannot actuate the gripper group | MoveIt | Low |
| [R-12](#r-12) | Unsynchronised read of joint limits in `stepper.cpp` | Firmware | Low |
| [R-13](#r-13) | Minimum `ros2_control` version is not pinned | Build | Low |
| [R-14](#r-14) | GitHub does not recognise the license file | Repo | Low |
| [R-15](#r-15) | The home pose `[0,0,0,0,0,0]` is a kinematic singularity | Kinematics | Medium |
| [R-16](#r-16) | GUI falls back to unplanned execution when MoveIt is offline | GUI / Safety | High — **resolved in this branch** |
| [R-17](#r-17) | The two OMPL pipeline ids read as the opposite of what they do | MoveIt / Docs | Low — **resolved in this branch** |
| [R-18](#r-18) | Gazebo physics step does not divide the controller rate; the sim RT loop runs at 83.3 Hz | Simulation / Fidelity | Low |
| [R-19](#r-19) | RViz config is fixed at launch-build time, so `use_moveit:=true` gets an RViz with no MoveIt displays | Tooling | Low — **resolved in this branch** |
| [R-20](#r-20) | `use_moveit` defaults to `false` while the GUI defaults to a MoveIt generator, and the GUI does not wait for `move_group` — so `use_gui:=true` runs motions through the R-16 fallback | Bringup / GUI / Safety | Medium — **resolved in this branch** |

---

## R-01

### Open-loop position; lost steps are undetectable

**Severity: Critical — Firmware / Safety**

There are no encoders on any axis. `board_pins.h` declares only `STEP`/`DIR` for J1–J6
([`board_pins.h:10-21`](../firmware/mcu_controller/include/board_pins.h#L10-L21)) and states
outright that encoders are not wired
([`board_pins.h:23`](../firmware/mcu_controller/include/board_pins.h#L23)).

The `joint_pos_rad` reported in every `SmlArmStateFrame` is therefore a **dead-reckoned step
count**, not a measurement: the 100 kHz DDS ISR increments `posSteps` once per emitted pulse
([`stepper.cpp:217`](../firmware/mcu_controller/lib/stepper/stepper.cpp#L217)), whether or not
the motor actually turned.

**Impact.** Any stall, collision, over-torque event, or driver undervoltage causes a permanent
position offset that nothing in the stack can see. `ros2_control`, MoveIt 2 collision checking,
and the Control Studio 3D view all keep trusting the corrupted number, so the arm will keep
planning collision-free paths against a model that no longer matches reality.

**Mitigation.** Treat reported joint angles as commanded, not measured. Re-zero after any
abnormal stop. Closing this properly requires absolute encoders (or at minimum homing
switches, see [R-03](#r-03)) plus a position-deviation check in `SmlArmHardware::read()`.

---

## R-02

### E-Stop is software-only; no ENABLE line, no hardware stop loop

**Severity: Critical — Electrical / Safety**

The entire stop path is: ROS 2 service → serial frame → firmware flag → ISR early-return
([`sml_arm_hardware.cpp:838-847`](../src/sml_arm_hardware/src/sml_arm_hardware.cpp#L838-L847) →
`SML_MSG_ESTOP` → [`stepper.cpp:992-1007`](../firmware/mcu_controller/lib/stepper/stepper.cpp#L992-L1007)).
No stepper `ENABLE` pin is wired
([`board_pins.h:23`](../firmware/mcu_controller/include/board_pins.h#L23)), and the E-Stop loop
in [`electrical/README.md`](../electrical/README.md) is still `TBD`.

**Impact.** If the USB link drops, the host hangs, or the firmware crashes, there is no
mechanism — in software or in hardware — that removes drive power. The 250 ms streaming
watchdog ([`stepper.cpp:379-386`](../firmware/mcu_controller/lib/stepper/stepper.cpp#L379-L386))
only helps while the firmware is still running; it cannot cover a firmware fault. On a 6-axis
arm with 100:1 harmonic reduction this is a genuine injury and hardware-damage risk.

**Mitigation.** Required before unattended operation: a hardware E-Stop loop that physically
interrupts driver power, independent of the MCU, plus a wired `ENABLE` line the firmware
de-asserts on fault. The present software E-Stop should be treated as a convenience stop, not
a safety function.

---

## R-03

### Homing is "zero in place"; no limit or home switches

**Severity: High — Firmware / Safety**

`SML_MSG_HOME` does not run a homing search. It calls `Robot_SetZeroMask`
([`robot.cpp:449`](../firmware/mcu_controller/lib/robot/robot.cpp#L449)) via
[`ros_bridge.cpp:269-292`](../firmware/mcu_controller/lib/ros_bridge/ros_bridge.cpp#L269-L292),
which **defines the current pose as zero**. The same is true of the
`/sml_arm_hardware/set_zero` service and of `auto_zero:=true`
([`sml_arm_hardware.cpp:312-333`](../src/sml_arm_hardware/src/sml_arm_hardware.cpp#L312-L333)).

**Impact.** The zero reference is only as accurate as the operator's eye. A mis-zeroed axis
shifts the whole kinematic chain: soft limits, MoveIt collision geometry, and taught waypoints
are all expressed relative to that zero, so the arm can drive into its own structure while
believing it is inside limits. Re-zeroing is also required after every power cycle, since step
counts are not persisted.

**Mitigation.** Follow [`docs/assembly_guide.md`](assembly_guide.md) for the `[0..0]` alignment
procedure and verify visually before enabling controllers. Closing this requires home switches
on each axis and a real homing routine in firmware.

---

## R-04

### Gripper is a shadow value on real hardware — no actuator driver

**Severity: High — Firmware**

The firmware stores commanded gripper positions and echoes them straight back as if they were
measurements ([`ros_bridge.cpp:65`](../firmware/mcu_controller/lib/ros_bridge/ros_bridge.cpp#L65),
written at [`ros_bridge.cpp:228-235`](../firmware/mcu_controller/lib/ros_bridge/ros_bridge.cpp#L228-L235),
reported at [`ros_bridge.cpp:179-180`](../firmware/mcu_controller/lib/ros_bridge/ros_bridge.cpp#L179-L180)).
No code drives a gripper actuator; [`firmware/gripper_controller/`](../firmware/gripper_controller/)
contains only a `.gitkeep`.

**Impact.** On the real arm, `gripper_controller` reports every command as successfully
executed while nothing moves. `pick_and_place_demo.py` therefore completes "successfully" on
hardware without ever grasping anything — the failure is silent, not reported. The behaviour
is correct only in Gazebo, where the prismatic finger joints are simulated.

**Mitigation.** Until a driver exists, do not rely on gripper state on real hardware. Implement
the actuator in `firmware/gripper_controller/` and report true measured width (or at least
report `0` capability) in `SmlArmStateFrame::gripper_pos_m`.

---

## R-05

### `sync_calibration.py` does not propagate joint angle limits

**Severity: High — Tooling / Safety.  Status: resolved in this branch** (see the resolution
note at the end of this entry).

`calibration_profile.json` carries `MIN`/`MAX` travel per joint, but
[`sync_calibration.py`](../src/sml_arm_control/scripts/sync_calibration.py) only propagates
`PPR`, `GEAR`, `SPEED`, and `ACCEL` (`_load_joint_specs`, lines 28-40 at `bbf93e8` — the line
numbers have since moved).
Angle limits are left untouched in all four downstream copies (state at `bbf93e8`, before the
fix described at the end of this entry):

| Consumer | Location | Updated by `sync-calib`? |
| :--- | :--- | :--- |
| `ros2_control` plugin params | [`sml_arm.ros2_control.xacro`](../src/sml_arm_description/urdf/sml_arm.ros2_control.xacro) `min_angle_N` / `max_angle_N` | No |
| URDF joint limits | [`sml_arm_macro.xacro`](../src/sml_arm_description/urdf/sml_arm_macro.xacro) `<limit lower/upper>` | No |
| Firmware defaults | [`robot_config.h`](../firmware/mcu_controller/include/robot_config.h) `JOINT_DEFAULT_MIN_DEG` / `MAX_DEG` | No |
| Host IK clamp | [`arm_kinematics.py`](../src/sml_arm_control/scripts/arm_kinematics.py) `JOINT_LIMITS` | No (hard-coded) |

**Impact.** These four sources happen to agree at `bbf93e8`, so the problem is latent. The
moment anyone edits a joint's travel range in the firmware GUI and runs `pixi run sync-calib`,
the profile and the rest of the workspace diverge with no warning: the host will plan and clamp
against one range while the ESP32 enforces another. Since the firmware clamp is the last line
of defence against mechanical over-travel ([R-01](#r-01), [R-03](#r-03)), a silent divergence
here is a collision risk.

**Resolution.** Fixed on this branch. `sync_calibration.py` now propagates travel limits into
the `ros2_control` params, `JOINT_DEFAULT_MIN_DEG`/`MAX_DEG`, and the `JOINT_LIMITS` clamp, and
validates them before writing (an inverted range, or one that excludes `0`, is rejected — the
firmware's zero-in-place homing requires `0` to be reachable).

The direction of propagation is the opposite of what the mitigation above proposed, and the
difference is deliberate: **the URDF is the source, not `calibration_profile.json`.** MoveIt 2,
Gazebo, and RViz read joint position limits straight out of the URDF and cannot be pointed at
another file, so a profile-derived scheme would still leave the planner reading a fifth,
unsynced copy. `MIN`/`MAX` in the profile is now advisory: it is no longer applied, and a
disagreement with the URDF is reported on stderr so the operator knows the profile is stale.
`AGENTS.md` invariant 2 is updated to describe the two sources.

No limit value changed — the five copies happened to agree at `bbf93e8`. What changed is that
they now stay in agreement.

---

## R-06

### `SML_STATUS_DRIVER_FAULT` is declared but never set

**Severity: Medium — Protocol**

The flag exists in both copies of the protocol header
([`sml_arm_protocol.h:41`](../firmware/protocol/sml_arm_protocol.h#L41)) and nowhere else in the
codebase — no firmware path raises it, because no driver `FAULT`/`ALARM` input is wired
([`board_pins.h:23`](../firmware/mcu_controller/include/board_pins.h#L23)).

**Impact.** A reader of the protocol, or of `/sml_arm_hardware/status`, may reasonably assume
driver faults are detected and surfaced. They are not. A thermal shutdown or over-current trip
on any driver is indistinguishable from normal operation.

**Mitigation.** Either wire the driver fault inputs and populate the flag, or mark the flag as
reserved in the header until it is implemented.

---

## R-07

### Documentation describes the pre-redesign firmware

**Severity: Medium — Docs.  Status: resolved in this branch** (see the resolution note at the
end of this entry).

Commit `bbf93e8` replaced the FastAccelStepper-based motion engine with a custom dual-core DDS
engine, but the surrounding documentation was not updated:

| Claim | Where | Reality |
| :--- | :--- | :--- |
| "FastAccelStepper @ 1.4.0" | [`AGENTS.md`](../AGENTS.md) | Removed; [`platformio.ini:26`](../firmware/mcu_controller/platformio.ini#L26) states "no FastAccelStepper" |
| "100 Hz Core-1 `RosBridge_MotionTick`" | [`AGENTS.md`](../AGENTS.md) | `RosBridge_MotionTick` is an empty stub ([`ros_bridge.cpp:494-496`](../firmware/mcu_controller/lib/ros_bridge/ros_bridge.cpp#L494-L496)); motion runs in `Stepper_MotionTask` at 1 kHz |
| "phase-locked `moveTo`/velocity tracking" | [`AGENTS.md`](../AGENTS.md) | `moveTo` was FastAccelStepper API; tracking is now a braking-bounded velocity envelope ([`stepper.cpp:417-469`](../firmware/mcu_controller/lib/stepper/stepper.cpp#L417-L469)) |
| "ros2_control SystemInterface (TBD)", "Physical Target (Planned)" | [`docs/architecture.md`](architecture.md) | Fully implemented in [`sml_arm_hardware`](../src/sml_arm_hardware/) |
| "matched to ESP32-S3 Core-1 100 Hz streaming loop" | [`sml_arm_hardware_controllers.yaml:3`](../src/sml_arm_control/config/sml_arm_hardware_controllers.yaml#L3) | Host still streams at 100 Hz, but the MCU motion loop is 1 kHz |
| "`100 Hz` (`10 ms`) FreeRTOS task pinned to Core 1 (`RosBridge_MotionTick`) ... via `FastAccelStepper`" | [`firmware/README.md`](../firmware/README.md) | Same two errors again; found while resolving this entry and not in the original table |

**Impact.** Anyone — human or agent — onboarding from `AGENTS.md` or `architecture.md` will
reason about a motion engine that no longer exists, and may look for `moveTo` call sites or a
100 Hz `RosBridge_MotionTick` that are not there.

**Resolution.** All four files refreshed on this branch.

`docs/architecture.md` was substantially rewritten. The `Physical Target (Planned / Hardware-in-
the-Loop)` subgraph with its `SystemInterface (TBD)` placeholder and dotted edges is replaced by
the implemented path — `SmlArmHardware` → `SerialTransport` → ESP32-S3 — drawn with solid edges,
leaving only the unbuilt electrical layer qualified. `USB / CAN Binary Frame` became USB-UART,
since there is no CAN anywhere in the repository. Four things the old diagram omitted are now in
it: the mock backend, `robot_state_publisher`, the `/clock` bridge, and the xacro → three-way
plugin switch that is the stack's only real branch point. New sections cover the entry points
(including that `sml_arm_moveit.launch.py` defaults to `use_sim:=true`), the loop-rate table with
the 83.3 Hz discrepancy, the firmware engine, the per-joint conversion constants, and the two
sources of truth.

`AGENTS.md` gained a three-tier description of the real engine, and two new invariants: the
three-way backend switch with the note that **simulation has no `ros2_control_node` process**,
and the `use_moveit` → `use_gui` → RViz-config coupling from [R-19](#r-19) and [R-20](#r-20).

`firmware/README.md` carried the same two errors as `AGENTS.md` and is corrected the same way.

The `sml_arm_hardware_controllers.yaml` comment now says the 100 Hz rate matches the host→MCU
command stream and explicitly is **not** the MCU's motion loop.

**A correction made while resolving this.** The original R-07 table attributed the 1 kHz motion
loop to `MOTION_LOOP_RATE_HZ`. That macro, and `ROS_STREAM_RATE_HZ` beside it, are declared in
`robot_config.h` and **referenced nowhere else in the repository**. The real 1 kHz comes from
`vTaskDelayUntil(&lastWake, 1)` in
[`stepper.cpp:273-279`](../firmware/mcu_controller/lib/stepper/stepper.cpp#L273-L279) at the
1000 Hz FreeRTOS tick. The refreshed docs say so, and name the two macros as dead, because citing
a dead constant is the same class of error this entry exists to fix.

### How it was verified

38 automated checks against the code: that each stale string is gone from all four files, and
that each new claim holds — `platformio.ini` says "no FastAccelStepper"; `CommsTask` is pinned to
core 0 and `MotionTask` to core 1; `RosBridge_MotionTick`'s body is empty and the symbol appears
exactly once in the whole tree; `Stepper_StreamTrack` does still exist, so only the
`moveTo`/FastAccelStepper half of that claim was wrong; `MOTION_LOOP_RATE_HZ` resolves to exactly
one file; the conversion formula, the absence of `<transmission>` tags, all three hardware
plugins, the `<parameters>` tag, the absence of `ros2_control_node` in the sim launch, the
`use_sim` and `use_moveit` defaults, `update_rate: 100`, `max_step_size: 0.004`, the single-topic
bridge, the empty gripper controller list, and both 33 ms GUI timers. All 19 relative links in
the three documents resolve. The Mermaid diagram is structurally balanced (6 `subgraph` / 6 `end`,
19 declared nodes, no undeclared references). `colcon build` 6/6 after the YAML change.

---

## R-08

### CI never runs `colcon test`; unit tests are dead weight

**Severity: Medium — CI**

[`ros2_ci.yml`](../.github/workflows/ros2_ci.yml) runs `colcon build`, `check_urdf`, and the
headless Control Studio self-test. It does **not** run `colcon test`, so
[`test_protocol_and_transport.cpp`](../src/sml_arm_hardware/test/test_protocol_and_transport.cpp)
— which covers frame sizing, CRC rejection, and PTY resynchronisation after ASCII chatter — has
never executed in CI. The `pixi run test` task exists but is manual.

**Impact.** The protocol and serial framing layer is the one place where a silent regression
would corrupt joint commands, and it is exactly the layer with tests that do not run. There is
also no automated coverage for the host-side kinematics (`arm_kinematics.py` FK/IK, S-curve
planner), which are substantial and purely computational.

**Mitigation.** Add a `colcon test --packages-select sml_arm_hardware && colcon test-result
--verbose` step to the workflow. Consider pytest coverage for `arm_kinematics.py`.

---

## R-09

### Step-rate ceiling silently clips configured joint speed

**Severity: Medium — Firmware**

The DDS phase increment is capped at `2^31`
([`stepper.cpp:531`](../firmware/mcu_controller/lib/stepper/stepper.cpp#L531)), which bounds the
pulse train at **50,000 steps/s** regardless of the configured `speedHz`. With 1600 microsteps
and 100:1 reduction (J1/J3), that is ≈ **112 °/s**; at 50:1 (J4–J6), ≈ **225 °/s**.

**Impact.** Current calibration (25–40 °/s) sits far below the ceiling, so this is not an
active defect. But raising `SPEED` in `calibration_profile.json` past the ceiling clips the
motion without any error, ACK failure, or status flag — the axis simply runs slower than
commanded, and the `ros2_control` position command then runs ahead of the achievable rate,
which the tracker absorbs as a growing following error.

**Mitigation.** Document the ceiling alongside `JOINT_DEFAULT_SPEED_DPS`, and reject or warn in
`Joint_SetMotionConfig` / `RosBridge_HandleConfigFrame` when the requested rate exceeds it.

---

## R-10

### `hardware/` and `electrical/` are templates; no real design exists

**Severity: Medium — Hardware**

[`hardware/`](../hardware/) and [`electrical/`](../electrical/) contain structure but no
content: CAD directories hold only `.gitkeep`, and every driver model, control signal, fault
input, home sensor, and peak current in the
[`electrical/README.md`](../electrical/README.md) wiring table is `TBD`, as are the PSU voltage
and the host link.

**Impact.** The README describes the project as a "complete open-source 6-DOF robotic arm", but
the mechanical and electrical subsystems are not reproducible from this repository. Nobody can
currently build the arm from it; the software stack is the deliverable.

**Mitigation.** Either publish the CAD/schematics and fill the BOM tables, or state the
scaffolded status explicitly in the top-level README so expectations match.

---

## R-11

### MoveIt 2 cannot actuate the gripper group

**Severity: Low — MoveIt**

[`moveit_controllers.yaml`](../src/sml_arm_moveit_config/config/moveit_controllers.yaml) lists
only `arm_trajectory_controller`. The `gripper` group defined in
[`sml_arm.srdf`](../src/sml_arm_moveit_config/config/sml_arm.srdf) has no controller entry, so
MoveIt can plan for it but cannot execute.

**Impact.** Gripper motion is only reachable by publishing directly to
`/gripper_controller/commands`, which is what the GUI and demo scripts do. Attempting gripper
execution through `move_group` or the RViz MotionPlanning panel fails without an obvious cause.
Note that on real hardware this is moot while [R-04](#r-04) is open.

**Mitigation.** Add a `GripperCommand` or `FollowJointTrajectory` controller entry for the
gripper group, or document that the gripper is topic-driven by design.

---

## R-12

### Unsynchronised read of joint limits in `stepper.cpp`

**Severity: Low — Firmware**

`Stepper_CheckMoveToSteps` reads `s_motionAxes[idx].limits` without holding `s_motionMutex`
([`stepper.cpp:844`](../firmware/mcu_controller/lib/stepper/stepper.cpp#L844)), unlike every
other accessor in the file, including `Stepper_StreamTrack`
([`stepper.cpp:955`](../firmware/mcu_controller/lib/stepper/stepper.cpp#L955)) which reads the
same field under the lock.

**Impact.** Low. The limits are written only from configuration paths
(`Stepper_SetLimits`, `Joint_Configure`), so a torn read requires a concurrent reconfiguration
during a CLI move request. On a 32-bit MCU the individual fields are naturally aligned, so the
realistic outcome is a stale bound rather than a corrupt one.

**Mitigation.** Wrap the read in `lockMotion()`/`unlockMotion()` for consistency.

---

## R-13

### Minimum `ros2_control` version is not pinned

**Severity: Low — Build**

`SmlArmHardware` uses the newer handle-based `ros2_control` API:
`on_init(const HardwareComponentInterfaceParams &)`
([`sml_arm_hardware.hpp:45-46`](../src/sml_arm_hardware/include/sml_arm_hardware/sml_arm_hardware.hpp#L45-L46)),
`get_state_interface_handle()`, and `set_state(handle, value, bool)`
([`sml_arm_hardware.cpp:162-189`](../src/sml_arm_hardware/src/sml_arm_hardware.cpp#L162-L189)).
[`package.xml`](../src/sml_arm_hardware/package.xml) declares an unversioned
`hardware_interface` dependency.

**Impact.** CI passes against the current Jazzy patch release, but a contributor on an older
`ros-jazzy-hardware-interface` gets a compile error with no indication that the cause is a
version floor rather than a code defect.

**Mitigation.** Declare a minimum version in `package.xml`, or note the required patch release
in the README requirements section.

---

## R-14

### GitHub does not recognise the license file

**Severity: Low — Repo**

[`LICENSE`](../LICENSE) is Apache 2.0 and the README states so, but the GitHub API reports the
repository license as `NOASSERTION`, meaning the file does not match the canonical text closely
enough to be auto-detected.

**Impact.** Downstream users and license scanners see an unlicensed repository, which
discourages reuse and contribution of an otherwise permissively licensed project.

**Mitigation.** Restore the verbatim Apache 2.0 text and keep the copyright line in
`NOTICE` or in the appendix placeholder, rather than editing the license body.

---

## R-15

### The home pose `[0,0,0,0,0,0]` is a kinematic singularity

**Severity: Medium — Kinematics**

The arm has a spherical wrist: the J4, J5, and J6 axes intersect at a single point (verified
numerically — the mutual perpendicular distance between all three pairs is `0.0000 mm` in every
configuration tested). As with every spherical-wrist manipulator, this produces a **wrist
singularity when J5 reaches zero**, because the J4 and J6 axes then become collinear and the two
joints generate identical motion.

What makes this worth recording is that `[0, 0, 0, 0, 0, 0]` — the pose this project treats as
home — sits exactly on that singularity, and at that pose J1 also aligns with J4 and J6:

```
Jacobian rank at home = 5  (6 required)
Singular values        = [1.886, 1.732, 0.351, ~0, ~0, ~0]

Axis directions at home (world frame):
  J1 = (0, 0, -1) through (0, 0, 0.193)
  J4 = (0, 0, -1) through (0, 0, 0.670)     ← same line as J1
  J6 = (0, 0, -1) through (0, 0, 1.005)     ← same line as J1
```

`J5 = 0` is the governing condition, not the home pose as such. Five randomly sampled
configurations with `J5 = 0` and the other five joints arbitrary all produced rank 5 with
`sigma_min` on the order of `1e-17`; the same five samples with `J5 != 0` all produced rank 6
with healthy `sigma_min`. Recovery with J5 is fast:

| J5 | `sigma_min` | `kappa` |
| ---: | ---: | ---: |
| 0° | 0.000000 | 1.9e12 |
| 1° | 0.004363 | 428 |
| 5° | 0.021937 | 85 |
| 10° | 0.044109 | 42 |
| 20° | 0.088572 | 21 |

For comparison, every other named pose in `POSES` / the SRDF is well conditioned
(`ready` 0.094, `inspect` 0.087, `pick` 0.144), because all of them have `J5 != 0`.

**Impact.** Home is not an incidental pose here. It is what `auto_zero:=true` establishes, what
`Robot_SetZeroMask` sets when `/sml_arm_hardware/set_zero` is called, the `home` group state in
[`sml_arm.srdf`](../src/sml_arm_moveit_config/config/sml_arm.srdf), and the alignment target in
[`docs/assembly_guide.md`](assembly_guide.md). Every session therefore begins at a configuration
where the arm has lost a degree of freedom. Cartesian jogging from exactly this pose cannot
produce motion in one end-effector direction, and the adaptive DLS damping in
[`arm_kinematics.py`](../src/sml_arm_control/scripts/arm_kinematics.py) saturates at its maximum,
so the first jog after homing behaves sluggishly or moves in an unexpected direction.
`analyze_trajectory.py` reports this as `min(sigma_min): 0.00000 (at t=0.00s)` and
`Active time near singularity: 7.0%` for a pick-and-place cycle that starts from home.

**What is *not* affected.** Using `home` as an IK *seed* is fine — this was measured, not
assumed. `compute_ik_local` seeded at `POSES['home']` converges to `0.000 mm` because the
Jacobian is evaluated at the current iterate and the solver leaves the singular configuration on
its first step. No change to the seed list is needed.

**Mitigation.** Define a park pose with `J5` offset from zero — `J5 = 15°` already yields
`sigma_min ~ 0.07`, close to the achievable maximum — and move there as the first motion after
zeroing, or adopt it as the `home` group state outright. Note that this does not change where
the arm must be physically aligned during assembly ([R-03](#r-03)); it changes only the pose the
software parks at and plans from.

---

## R-16

### GUI falls back to unplanned execution when MoveIt is offline

**Severity: High — GUI / Safety.  Status: resolved in this branch.**

With the Generator set to any MoveIt entry, `_execute_with_selected_generator` checked whether
`/move_action` was ready and, if it was not, sent the goal down the Direct `ros2_control` path
instead — logging a single `WARN` line to the in-window console and otherwise proceeding exactly
as if nothing had changed
([`arm_control_gui.py`](../src/sml_arm_control/scripts/arm_control_gui.py), `_execute_with_selected_generator`).

That path calls `send_joint_trajectory()`, which packs the goal into a one-point
`FollowJointTrajectory` goal and sends it straight to `arm_trajectory_controller`. It therefore
has:

* no collision checking — no planning scene is consulted at all,
* no joint-limit validation — `CheckStartStateBounds` and the OMPL state validity checker are
  both bypassed,
* no path at all, only a destination — the controller interpolates a spline straight to it.

**Impact.** The failure is silent in the way that matters: the Generator combo still reads
"MoveIt: ..." while the motion being executed is unplanned. An operator who starts a waypoint
sequence or the pick-and-place demo after `move_group` has died — or before it has finished
starting — gets a straight-line joint interpolation through whatever is in the way, with the
firmware clamp ([R-01](#r-01), [R-02](#r-02)) as the only remaining limit. The warning scrolls
past in a log console that the operator is not necessarily watching, and every subsequent move in
the sequence repeats it.

**Resolution.** The fallback now requires explicit operator consent. `_confirm_unplanned_fallback()`
raises a modal warning naming exactly what is lost (collision checking, joint-limit validation,
planning scene) and defaults to **Cancel**. Declining cancels the motion and emits
`motion_finished(False, ...)`, which also aborts a running waypoint sequence instead of letting it
continue blind. The decision is cached for the session, so a sequence prompts once rather than
once per waypoint, and a headless run (`--self-test`) declines without prompting and never
executes unplanned.

Choosing the Direct generator deliberately still works without a prompt — that is an informed
choice — but its label now reads `Direct: ros2_control (Cubic, UNPLANNED)`.

---

## R-17

### The two OMPL pipeline ids read as the opposite of what they do

**Severity: Low — MoveIt / Docs.  Status: resolved in this branch.**

Three planning pipelines are registered
([`move_group.launch.py`](../src/sml_arm_moveit_config/launch/move_group.launch.py)): `ompl`,
`ompl_totg`, and `pilz_industrial_motion_planner`. The id `ompl_totg` reads as "OMPL plus TOTG",
i.e. a superset of `ompl`. It is the reverse. Comparing the two configs:

| Pipeline id | Response adapters |
| :--- | :--- |
| `ompl` (default) | TOTG → **Ruckig** → ValidateSolution → DisplayMotionPath |
| `ompl_totg` | TOTG → ValidateSolution → DisplayMotionPath |

Both run `AddTimeOptimalParameterization`. The only difference is that the plainly-named `ompl`
also runs `AddRuckigTrajectorySmoothing`, so `ompl_totg` is the **narrower** pipeline despite the
longer name. The GUI's second combo box listed these raw ids verbatim, so the operator chose
between them on the strength of the names alone.

**Impact.** Low — both pipelines produce valid, limit-respecting trajectories, so a wrong choice
costs jerk smoothing, not safety. It is in the register because it misleads anyone reading the
configs or scripting `pipeline_id`, and because the effect is not negligible: measured at scale
0.5, a `home -> inspect` plan ran 5.30 s without Ruckig versus 5.83 s with it (+10%), while a
`ready -> inspect` plan showed +0.2%. Ruckig can only lengthen a TOTG trajectory, since TOTG
already saturates the velocity and acceleration limits and Ruckig adds a jerk limit on top.

**Resolution.** The pipeline ids are unchanged — they appear in two launch files,
`pick_and_place_demo.py`, and any user script, and renaming the default away from `ompl` would
break MoveIt convention. Instead:

* Both config files carry a header stating the adapter chain and warning explicitly that
  `ompl_totg` is the narrower pipeline.
* The GUI now separates presentation from identity: the Pipeline combo displays
  `OMPL — TOTG + Ruckig` / `OMPL — TOTG only` / `Pilz — PTP` and carries the `pipeline_id` as Qt
  item data (`PLANNING_PIPELINES`), so what is displayed can be accurate without changing what is
  sent in `MoveGroup.Goal`.
* The Generator labels name both adapters rather than one.

---

## R-18

### Gazebo physics step does not divide the controller rate; the sim RT loop runs at 83.3 Hz

**Severity: Low — Simulation / Fidelity**

[`sml_arm_controllers.yaml:3`](../src/sml_arm_control/config/sml_arm_controllers.yaml#L3) asks for
`update_rate: 100` Hz, and the matching comment in
[`sml_arm_hardware_controllers.yaml:3`](../src/sml_arm_control/config/sml_arm_hardware_controllers.yaml#L3)
states the rate is deliberately "matched to ESP32-S3 Core-1 100 Hz streaming loop". Under Gazebo
that rate is not achieved and nothing reports it.

[`empty_arm_world.sdf`](../src/sml_arm_gazebo/worlds/empty_arm_world.sdf) sets
`max_step_size = 0.004` (250 Hz). The `controller_manager` lives inside the Gazebo server process
(loaded by the `gz_ros2_control-system` plugin declared in
[`sml_arm.gazebo.xacro`](../src/sml_arm_description/urdf/sml_arm.gazebo.xacro)), so it can only be
stepped on a physics-step boundary. A 100 Hz period is 10 ms = **2.5 physics steps**, which is not
an integer, so the plugin fires every 3 steps: 250 / 3 = **83.33 Hz**.

Measured `/joint_states` rate (which follows the loop):

| Environment | Physics step | Configured | **Measured** |
| :--- | :--- | :--- | :--- |
| mock (`GenericSystem`, own process) | n/a | 100 Hz | **100.3 Hz** |
| Gazebo | 4 ms (250 Hz) | 100 Hz | **83.3 Hz** |
| Gazebo | 5 ms (200 Hz) | 100 Hz | **100.0 Hz** |
| Gazebo | 2 ms (500 Hz) | 100 Hz | **100.0 Hz** |

**Impact — deliberately rated Low, because the behavioural effect was measured and is nil.**
Plan-and-execute was run through all three planning pipelines at both 83.3 Hz and 100.0 Hz:

| Motion | loop 83.3 Hz | loop 100.0 Hz |
| :--- | :--- | :--- |
| `ompl` → `ready` | 0.9 mrad, 5.59 s | 1.0 mrad, 5.58 s |
| `ompl_totg` → `inspect` | 0.8 mrad, 5.28 s | 0.8 mrad, 5.29 s |
| `pilz` PTP → `ready` | 0.0 mrad, 9.12 s | 0.0 mrad, 9.11 s |

Identical within noise. The reason is that sim commands **position only**
(`command_interfaces: [position]`), so the one place where loop rate interacts with the firmware
design — the feed-forward velocity path in
[`sml_arm_hardware.cpp`](../src/sml_arm_hardware/src/sml_arm_hardware.cpp) that feeds the braking
envelope — is not exercised in simulation at all. Only the real-hardware controller config adds
`velocity` to `command_interfaces`.

So the defect is that **the configuration states something untrue**, not that the simulation
misbehaves. It becomes load-bearing only if simulation is ever extended to command velocity and
thereby test the streaming path.

A second measured artefact, recorded so nobody repeats the investigation: Gazebo does not hold
real time at the lower step rates on the development machine — RTF 0.913–0.917 at both 250 Hz and
200 Hz, and 1.000 at 500 Hz, with a consistent +9% per-step wall-clock overshoot at the two lower
rates that disappears at 2 ms. This has **no consequence**: every node in the sim stack consumes
`/clock` (`use_sim_time: True`), so a low RTF slows the whole simulated system uniformly rather
than desynchronising any part of it. It means tests take 9% longer in wall-clock, nothing more.
(The PyQt GUI's `QtCore.QTimer` intervals are wall-clock regardless of `use_sim_time`, but its jog
path is position-based, so a 9% cadence skew is immaterial.)

**Mitigation.** The proportionate fix is to state the truth where it is read: note in
`empty_arm_world.sdf` and `sml_arm_controllers.yaml` that a 250 Hz step cannot produce a 100 Hz
loop, and that `max_step_size` must divide the controller period if the rate matters. Changing the
step is only worth doing for a concrete reason — `0.005` gives an exact 100 Hz at the same CPU cost
(measured 38.6% vs 38.4% of one core, i.e. no saving, and a 25% coarser contact integration);
`0.002` gives an exact 100 Hz plus RTF 1.000 and finer contacts for **+20 percentage points of one
core** (58.2% vs 37.6%), with no change in RSS (225.6–225.8 MB in all three).

---

## R-19

### RViz config is fixed at launch-build time, so `use_moveit:=true` gets an RViz with no MoveIt displays

**Severity: Low — Tooling.  Status: resolved in this branch** (see the resolution note at the
end of this entry).

The workspace ships two RViz configs, and which one a launch file uses is decided in plain Python
when the launch description is built, before any argument is evaluated:

| Launch file | `use_rviz` default | `use_moveit` default | RViz config passed |
| :--- | :--- | :--- | :--- |
| [`sml_arm_mock.launch.py`](../src/sml_arm_bringup/launch/sml_arm_mock.launch.py) | `true` | `false` | `sml_arm.rviz` — Grid, RobotModel, TF |
| [`sml_arm_sim.launch.py`](../src/sml_arm_bringup/launch/sml_arm_sim.launch.py) | `true` | `false` | `sml_arm.rviz` — Grid, RobotModel, TF |
| [`sml_arm_moveit.launch.py`](../src/sml_arm_bringup/launch/sml_arm_moveit.launch.py) | `false` | always on | `moveit.rviz` — **MotionPlanning** |
| [`sml_arm_real.launch.py`](../src/sml_arm_bringup/launch/sml_arm_real.launch.py) | `false` | `true` | `moveit.rviz` — **MotionPlanning** |

The pattern is consistent and the reason is real: a launch gets `moveit.rviz` exactly when
`move_group` is guaranteed to be running. `moveit.rviz`'s MotionPlanning display builds its own
`PlanningSceneMonitor` and needs **`robot_description_semantic`** (the SRDF), which in this
workspace is published by `move_group` alone, via `publish_robot_description_semantic: True` in
[`move_group.launch.py`](../src/sml_arm_moveit_config/launch/move_group.launch.py). Loading it
without `move_group` was verified to fail:

```
[ERROR] [rviz]: Could not find parameter robot_description_semantic and did not receive
                robot_description_semantic via std_msgs::msg::String subscription within 10.0 s
[ERROR] [moveit.ros.rdf_loader]: Unable to parse SRDF
[ERROR] [moveit.ros.planning_scene_monitor]: Robot model not loaded
```

With `move_group` running, all of those disappear. So hard-coding the minimal config protects the
**default** invocation of mock and sim, where RViz is on and MoveIt is off.

**Impact.** The combination `use_rviz:=true use_moveit:=true` is unserved, silently. Verified on a
running mock stack with MoveIt active: `ros2 node info /rviz2` showed RViz subscribed only to
`/robot_description`, and `/monitored_planning_scene` had 0 subscribers — no interactive planning,
no planning scene, no trajectory preview. This matters because
[`AGENTS.md`](../AGENTS.md) designates the mock stack as the primary Windows workflow
("use `pixi run mock` for MoveIt 2 + ros2_control + Control Studio 3D GUI simulation").

Nothing has drifted here: both `.rviz` files, all four launch files, and the `rviz_config` lines
were added in the initial commit `e8b4c79` and have never been modified.

**Resolution.** Fixed on this branch, in `sml_arm_mock.launch.py` and `sml_arm_sim.launch.py`
only. The choice is now a substitution rather than a Python constant, so it follows the argument
instead of preceding it:

```python
rviz_config = PythonExpression([
    "'", rviz_config_moveit, "' if '", use_moveit, "' == 'true' else '", rviz_config_plain, "'",
])
```

Both paths are normalised with `.replace('\\', '/')` so a Windows path cannot break the embedded
string literal — RViz accepts forward slashes on Windows.

`sml_arm_moveit.launch.py`, `sml_arm_real.launch.py` and `demo.launch.py` are deliberately left
alone: `move_group` is already guaranteed in all three, so their unconditional `moveit.rviz` is
correct. No default changes, and neither `.rviz` file is touched.

Verified by resolving the substitution for every combination, and by launching both cases:

| Launch | `use_moveit` | RViz config loaded | SRDF errors |
| :--- | :--- | :--- | :--- |
| mock | `false` | `sml_arm.rviz` | 0 |
| mock | `true` | `moveit.rviz` | 0 |
| sim | `false` | `sml_arm.rviz` | — |
| sim | `true` | `moveit.rviz` | — |

With `use_moveit:=true`, `ros2 node info /rviz2` now shows the MotionPlanning display live —
subscribed to `/display_planned_path` and to the interactive-marker feedback topic — where before
it subscribed only to `/robot_description`.

---

## R-20

### `use_moveit` defaults to `false` while the GUI defaults to a MoveIt generator, so `use_gui:=true` makes every motion hit the R-16 fallback

**Severity: Medium — Bringup / Safety.  Status: resolved in this branch** (see the resolution
note at the end of this entry).

[R-16](#r-16) records what happens when the GUI wants MoveIt and `/move_action` is not there. This
entry records **why that situation is the normal one** rather than an exception.

Two defaults, each defensible alone, contradict each other:

| Where | Default | Effect |
| :--- | :--- | :--- |
| [`sml_arm_mock.launch.py`](../src/sml_arm_bringup/launch/sml_arm_mock.launch.py) | `use_moveit:=false` | `move_group` is behind `IfCondition(use_moveit)`, so it is not started |
| [`sml_arm_sim.launch.py`](../src/sml_arm_bringup/launch/sml_arm_sim.launch.py) | `use_moveit:=false` | same |
| [`arm_control_gui.py`](../src/sml_arm_control/scripts/arm_control_gui.py) `cmb_generator` | index 0 | `setCurrentIndex` is never called, so the Generator starts on **`MoveIt: OMPL + TOTG + Ruckig`** |

So this command — the natural way to ask for the GUI on the mock stack, and the one
[`AGENTS.md`](../AGENTS.md) points Windows users at — starts a GUI whose Generator says MoveIt
against a stack that has no MoveIt:

```bash
ros2 launch sml_arm_bringup sml_arm_mock.launch.py use_gui:=true
```

Every Preset, every *Solve & Execute IK*, and every waypoint in the sequencer then reaches
`_execute_with_selected_generator`, finds `server_is_ready()` false, and takes the unplanned
Direct Cubic path. Before the R-16 fix that happened silently; after it, the operator gets a
modal dialog on the very first motion of an ordinary session. Neither is the right answer,
because **the configuration itself is contradictory** — the fallback is being asked to cover a
default, not a failure.

`sml_arm_real.launch.py` (`use_moveit:=true`, `use_gui:=true`) and `sml_arm_moveit.launch.py`
(`move_group` unconditional) are already consistent. The defect is confined to mock and sim.

**The other three ways `/move_action` can be absent**, for completeness, since the dialog's
wording does not distinguish them:

1. **Not launched** — the case above. Dominant in practice.
2. **Startup race** — *also fixed on this branch, see the second resolution note below.*
   `move_group` and `control_gui` are both plain entries in the launch description's action list
   with no ordering between them; the `RegisterEventHandler` chain sequences only the controller
   spawners. Measured on mock: `/move_action` is advertised **1.73 s** after launch. The GUI
   window paints sooner than that, and it never called `wait_for_server()` — only the
   non-blocking `server_is_ready()`. Narrow for a human; not narrow for a script that starts
   executing at t=0.
3. **Alive but not yet discovered.** `server_is_ready()` queries the local DDS graph cache, not
   `move_group`. On the WSL2 host used for this register, node discovery degraded from 52 s to
   309 s over one session while `move_group` was running and `/move_action` genuinely existed.
   In this case the dialog is **actively wrong**: it reports MoveIt offline when MoveIt is fine.
   Environment, not repository — but indistinguishable from case 1 at the GUI.
4. **Crashed.** Real but least common. Note that `move_group` exiting with code `-11` is *not*
   evidence of this on its own: a SIGSEGV in `rclcpp::Executor::~Executor()` during `main`
   teardown was observed on every clean `Ctrl-C` shutdown here, after the other nodes had already
   exited cleanly. That is a shutdown-path fault and does not affect availability while running.

**Resolution.** Fixed on this branch, in `sml_arm_mock.launch.py` and `sml_arm_sim.launch.py`
only: `use_moveit` now defaults to the value of `use_gui`.

```python
DeclareLaunchArgument(
    'use_gui',
    default_value='false',
    description='Launch PyQt5 Industrial Arm Control Studio GUI.',
),
# ... see the comment in the launch file for the ordering requirement
DeclareLaunchArgument(
    'use_moveit',
    default_value=LaunchConfiguration('use_gui'),
    description='Launch MoveIt 2 move_group node alongside mock hardware. '
                'Defaults to the value of use_gui.',
),
```

Three properties worth noting:

- **`use_moveit` is still an independent argument.** `use_gui:=true use_moveit:=false` continues
  to work and is now the explicit way to ask for the GUI without a planner — an informed choice
  rather than an accident.
- **The declaration order is load-bearing.** A `DeclareLaunchArgument` default is resolved when
  the action is visited, so `use_gui` must be declared first. The two declarations were swapped
  and the reason is recorded in a comment in both files, because a future reordering would break
  it with a confusing error.
- **It composes with [R-19](#r-19).** Since the RViz config now follows `use_moveit`, and
  `use_moveit` follows `use_gui`, a `use_gui:=true` run also gets `moveit.rviz` — RViz
  MotionPlanning and the GUI are both available, against a `move_group` that is guaranteed to be
  running.

This closes case 1, the one that fires in ordinary use. Case 2 is closed separately below. Case 3
remains open by nature — it is a property of the host's DDS discovery, not of this repository —
so the R-16 dialog is still required.

**Resolution, case 2: the GUI now waits for `move_group` instead of giving up on it.**

Closing case 1 does not close the race, because `use_moveit:=true` still starts `move_group` as an
unordered sibling of the GUI. The GUI painted first and `server_is_ready()` answered `False` for
the first ~1.7 s, which the old code read as "MoveIt is not there".

The distinction the code was missing is **provisional absence versus real absence**.
`server_is_ready()` cannot tell them apart; both are simply `False`. They are now separated by
time, with a grace window armed when the bridge's clients are created:

```python
MOVEIT_STARTUP_GRACE_SEC: float = 15.0
MOVEIT_WAIT_POLL_MS: int = 150

def moveit_startup_pending(self) -> bool:
    if self.moveit_ready():
        return False
    return time.monotonic() < self._moveit_grace_deadline
```

`_execute_with_selected_generator` now stages the UI and hands the goal to
`_dispatch_pending_moveit_goal`, which has three outcomes:

| `moveit_ready()` | `moveit_startup_pending()` | What happens |
| :--- | :--- | :--- |
| `True` | — | goal goes to `/move_action` immediately, as before |
| `False` | `True` | goal is **parked** in `_pending_moveit_goal` and a 150 ms poll timer starts |
| `False` | `False` | absence is real — the [R-16](#r-16) confirmation path, as before |

Three properties of the wait:

- **It does not block the Qt event loop.** The wait is a `QTimer` poll, not
  `wait_for_server()`, so the window stays responsive and **E-Stop still works while a goal is
  parked**. `_on_estop` and `_stop_sequence` both call `_clear_moveit_wait()`, so a parked goal
  can never fire after a stop.
- **The staging is done once.** The goal is parked rather than the method re-entered, because
  `_stage_execution_target_ui()` would otherwise re-run on every 150 ms tick.
- **It is bounded and then yields.** When the window expires the goal is dropped from the park and
  handed to the R-16 path, so a genuinely absent `move_group` costs at most
  `MOVEIT_STARTUP_GRACE_SEC` of waiting and never deadlocks. The window is armed in `start()`, so
  a headless run that never starts the bridge has a deadline of `0.0` and never waits at all.

The GUI's Direct generator is untouched by this: an explicit Direct choice never consults
`moveit_ready()` and never parks.

### How it was verified

Argument resolution, by building a `LaunchContext`, seeding CLI overrides, and visiting each
`DeclareLaunchArgument` in order — identical for both files:

| Arguments given | `use_gui` | `use_moveit` |
| :--- | :--- | :--- |
| *(defaults)* | `false` | `false` — **unchanged** |
| `use_gui:=true` | `true` | `true` — the fix |
| `use_gui:=true use_moveit:=false` | `true` | `false` — override still wins |
| `use_moveit:=true` | `false` | `true` — still independent |

Live run, `sml_arm_mock.launch.py use_gui:=true use_rviz:=false`: `move_group` started and logged
`MoveGroup context initialized`, `/move_action` was present in `ros2 action list`, the GUI process
started, and the log contained **zero** occurrences of the fallback warning or the unplanned-path
message. All processes exited on `Ctrl-C` with none left behind.

The default invocation is byte-identical in behaviour to before: `use_gui` defaults to `false`, so
`use_moveit` resolves to `false` exactly as it did.

The wait was verified in three layers.

**50 behavioural checks** on a headless `MainWindow` covering all three dispatch outcomes: a goal
issued with the server up goes straight to `/move_action`; a goal issued during the window parks
without sending a trajectory, without prompting and without reporting failure; the goal then
dispatches to MoveIt when the server appears; window expiry hands it to the R-16 path exactly
once, where declining sends nothing and accepting sends Direct; an E-Stop while parked clears the
park and nothing fires afterwards; stopping a sequence does the same; and an explicit Direct
selection bypasses the wait entirely.

**The same path with a real `rclpy` node and a real `ActionClient`**, no `move_group` running: the
real client reported the server absent, the real deadline armed, the goal parked and stayed parked
with no fallback and no prompt, and collapsing the deadline ended the wait and consulted the
operator exactly once.

**A live race against a starting `move_group`.** A harness issues a MoveIt goal the instant the
GUI's bridge comes up, while `sml_arm_mock.launch.py use_moveit:=true` is still starting:

```
ready_at_issue=False  pending_at_issue=True
parked_immediately=True  timer_active=True
EVENT MOVEIT at +1.07 s  ompl
```

The race is real — the server was not ready at the moment the goal was issued — and the goal was
held for 1.07 s and then planned, with the Direct path never touched. The same harness run against
upstream `main` reproduced the race **3 times out of 3** (`server_is_ready_at_issue=False`) and
each time executed `EVENT DIRECT at +0.00 s`: an unplanned Cubic motion, which on upstream is also
silent because the [R-16](#r-16) confirmation does not exist there.

---

## Review notes

- Entries are keyed to commit `bbf93e8`. Line references drift as the code changes; re-verify
  before acting on any entry.
- [R-01](#r-01), [R-02](#r-02), and [R-03](#r-03) are interdependent: closing [R-03](#r-03)
  (home switches) is a prerequisite for any meaningful progress on [R-01](#r-01), and
  [R-02](#r-02) is independent of both and should be addressed first.
- [R-15](#r-15) interacts with [R-03](#r-03) but is cheaper to fix: it needs only a different
  park pose in software, not new sensors.
- [R-16](#r-16) and [R-17](#r-17) were both found while tracing the plan-to-execution path rather
  than by reading any single file: the GUI, the pipeline configs, and the launch files are each
  defensible in isolation.
- [R-20](#r-20) is the root cause of [R-16](#r-16) being reachable in normal use rather than only
  under failure. Read the two together: R-16 is the guard, R-20 removes the reasons the guard kept
  firing. R-16's dialog is still required, because R-20 closes the "not launched" and "still
  starting" cases but not the discovery-lag case, which is a host property rather than a repository
  one.
- [R-18](#r-18) and [R-19](#r-19) share a shape worth naming: in both, a value is fixed at
  configuration time while the thing it should track is decided later. Neither is a logic error,
  and in both cases the code as written protects the default case correctly.
- [R-18](#r-18) carries a **measured negative result** on purpose. Fixing the loop rate changes no
  observable behaviour, so the entry argues for documenting the discrepancy rather than changing
  the physics step. Read it before spending effort there.
- When a risk is closed, move it to a "Closed" section with the commit that closed it rather
  than deleting the entry, so the reasoning stays discoverable.
