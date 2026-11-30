/**
 * @file    main.cpp
 * @brief   ESP32-S3 SML-Arm Firmware entrypoint (dual-mode 921600 baud ROS 2 RT + ASCII CLI).
 * @project SML Arm Firmware
 * @version 0.3.0
 */

#include <Arduino.h>
#include "robot.h"
#include "robot_config.h"
#include "ros_bridge.h"
#include "tool.h"

#define SERIAL_BAUD_RATE ROS_SERIAL_BAUD_RATE

static bool systemReady = false;

void setup(void)
{
  // Enlarge UART0 ring buffers before opening 921600 baud link.
  Serial.setRxBufferSize(2048);
  Serial.setTxBufferSize(2048);

  // Initialize the serial interface for both binary ROS 2 frames and ASCII GUI commands.
  Tool_Init(SERIAL_BAUD_RATE);
  delay(100);

  // Initialize robot joints with calibrated hardware defaults.
  RobotResult result = Robot_Init();
  if (result != ROBOT_OK)
  {
    Serial.printf("[ERROR] ROBOT_INIT FAILED CODE=%u JOINT=%u\n",
                  (unsigned int)result, (unsigned int)Robot_GetInitFailedJoint());
    return;
  }

  // Spawn Core-1 100 Hz deterministic trajectory tracking task.
  if (!RosBridge_Init())
  {
    Serial.println("[ERROR] ROS_BRIDGE_INIT FAILED");
    return;
  }

  systemReady = true;
  Serial.println("[OK] SML_ARM_READY");
  Serial.println("[INFO] DUAL_MODE_921600_RT");
}

void loop(void)
{
  if (Serial.available() > 0)
  {
    RosBridge_PollSerial();
  }
  else
  {
    delay(1);
  }
}
