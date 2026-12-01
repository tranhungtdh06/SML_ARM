#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

#define ROBOT_JOINT_COUNT 6U

// Enable the software channels; this does not detect connected motors.
#define J1_ENABLED true
#define J2_ENABLED true
#define J3_ENABLED true
#define J4_ENABLED true
#define J5_ENABLED true
#define J6_ENABLED true

// Legacy scalar defaults retained for compatibility.
#define DEFAULT_STEPS_PER_REV 1600U
#define DEFAULT_GEAR_RATIO 100.0f
#define DEFAULT_MIN_ANGLE_DEG (-180.0f)
#define DEFAULT_MAX_ANGLE_DEG 180.0f
#define DEFAULT_INVERTED false

#define DEFAULT_SPEED_DEG_S 9.0f
#define DEFAULT_ACCEL_DEG_S2 6.75f
#define DEFAULT_LINEAR_ACCEL_DEG 0.45f

#define STEPPER_DIR_DELAY_US 50U
#define STEPPER_DIR_HIGH_COUNTS_UP true

// Per-joint calibrated defaults synchronized with
// firmware/mcu_controller/tools/sml_arm_gui/calibration_profile.json & URDF limits.
#define JOINT_DEFAULT_PPR       {1600U, 1600U, 1600U, 1600U, 1600U, 1600U}
#define JOINT_DEFAULT_GEAR      {100.0f, 80.0f, 100.0f, 50.0f, 50.0f, 50.0f}
#define JOINT_DEFAULT_MIN_DEG   {-180.0f, -90.0f, -135.0f, -180.0f, -120.0f, -180.0f}
#define JOINT_DEFAULT_MAX_DEG   {180.0f, 90.0f, 135.0f, 180.0f, 120.0f, 180.0f}
#define JOINT_DEFAULT_INVERT    {false, false, false, false, false, false}
#define JOINT_DEFAULT_SPEED_DPS {25.00f, 20.00f, 25.00f, 40.00f, 40.00f, 40.00f}
#define JOINT_DEFAULT_ACCEL_DPS2 {17.75f, 15.00f, 17.75f, 30.00f, 30.00f, 30.00f}
#define JOINT_DEFAULT_LINEAR_DEG {0.45f, 0.45f, 0.45f, 0.45f, 0.45f, 0.45f}

// ROS 2 real-time binary streaming configuration (single USB-UART @ 921600 baud).
#define ROS_SERIAL_BAUD_RATE 921600U
#define ROS_STREAM_RATE_HZ 100U
#define ROS_WATCHDOG_TIMEOUT_MS 250U
// Streaming uses step-based FastAccelStepper::moveTo() without KP velocity tracking.
#define ROS_TRACKING_KP 0.0f
#define ROS_MIN_TRACK_SPEED_HZ 15U
#define ROS_STREAM_ACCEL_MULT 1.0f

#endif // ROBOT_CONFIG_H
