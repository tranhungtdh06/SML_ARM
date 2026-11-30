/**
 * @file    ros_bridge.cpp
 * @brief   Real-time ROS 2 binary frame parser, state responder, and Core-1 100 Hz tracker.
 */

#include "ros_bridge.h"
#include "robot.h"
#include "robot_config.h"
#include "sml_arm_protocol.h"
#include "tool.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>

#if defined(ARDUINO_ARCH_ESP32) && !defined(SML_HOST_TEST)
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

static portMUX_TYPE s_cmdMux = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t s_robotMutex = nullptr;
#define CMD_LOCK() portENTER_CRITICAL(&s_cmdMux)
#define CMD_UNLOCK() portEXIT_CRITICAL(&s_cmdMux)
#define ROBOT_LOCK()                                                                               \
  do {                                                                                             \
    if (s_robotMutex != nullptr) xSemaphoreTake(s_robotMutex, portMAX_DELAY);                      \
  } while (0)
#define ROBOT_UNLOCK()                                                                             \
  do {                                                                                             \
    if (s_robotMutex != nullptr) xSemaphoreGive(s_robotMutex);                                     \
  } while (0)
#else
#define CMD_LOCK() do {} while (0)
#define CMD_UNLOCK() do {} while (0)
#define ROBOT_LOCK() do {} while (0)
#define ROBOT_UNLOCK() do {} while (0)
#endif

#define RAD_TO_DEG_F 57.2957795130823208768f

typedef enum {
  RX_WAIT_MAGIC_0 = 0,
  RX_WAIT_MAGIC_1,
  RX_WAIT_VERSION,
  RX_WAIT_TYPE,
  RX_READ_PAYLOAD
} RxState;

static RxState s_rxState = RX_WAIT_MAGIC_0;
static uint8_t s_rxBuf[256] = {};
static size_t s_rxIdx = 0U;
static size_t s_rxExpectedLen = 0U;

static float s_cmdPosRad[SML_ARM_DOF] = {};
static float s_cmdVelRadS[SML_ARM_DOF] = {};
static float s_gripperShadowM[SML_GRIPPER_JOINTS] = {0.038f, 0.038f};
static uint8_t s_cmdEnableMask = 0x3FU;
static uint32_t s_lastCmdMs = 0U;
static bool s_hasRosCmd = false;
static bool s_streamActive = false;
static bool s_estopActive = false;
static bool s_watchdogTripped = false;
static bool s_limitHit = false;
static uint32_t s_crcErrorCount = 0U;

static void RosBridge_WriteBytes(const void *data, size_t len) {
  Serial.write(reinterpret_cast<const uint8_t *>(data), len);
}

static uint16_t RosBridge_ComputeStatusFlags(bool allHomed, bool anyRunning) {
  uint16_t flags = SML_STATUS_OK;
  if (allHomed) {
    flags |= SML_STATUS_HOMED;
  }
  if (!s_estopActive && Robot_IsReady()) {
    flags |= SML_STATUS_ENABLED;
  }
  if (s_estopActive) {
    flags |= SML_STATUS_ESTOP;
  }
  if (s_limitHit) {
    flags |= SML_STATUS_LIMIT_HIT;
  }
  if (s_watchdogTripped) {
    flags |= SML_STATUS_WATCHDOG_TRIPPED;
  }
  if (s_streamActive || anyRunning) {
    flags |= SML_STATUS_STREAMING;
  }
  return flags;
}

static void RosBridge_SendStateFrame(uint16_t seq) {
  float posRad[SML_ARM_DOF] = {};
  float velRadS[SML_ARM_DOF] = {};
  bool allHomed = false;
  bool anyRunning = false;

  ROBOT_LOCK();
  (void)Robot_GetAllStateRad(posRad, velRadS, &allHomed, &anyRunning);
  ROBOT_UNLOCK();

  SmlArmStateFrame state = {};
  state.magic[0] = SML_PROTOCOL_MAGIC_0;
  state.magic[1] = SML_PROTOCOL_MAGIC_1;
  state.version = SML_PROTOCOL_VERSION;
  state.msg_type = SML_MSG_STATE_JOINTS;
  state.seq = seq;

  CMD_LOCK();
  state.status_flags = RosBridge_ComputeStatusFlags(allHomed, anyRunning);
  state.gripper_pos_m[0] = s_gripperShadowM[0];
  state.gripper_pos_m[1] = s_gripperShadowM[1];
  CMD_UNLOCK();

  state.timestamp_us = micros();
  for (uint8_t i = 0U; i < SML_ARM_DOF; ++i) {
    state.joint_pos_rad[i] = posRad[i];
    state.joint_vel_rad_s[i] = velRadS[i];
  }
  state.crc16 = sml_crc16_ccitt(reinterpret_cast<const uint8_t *>(&state),
                                sizeof(state) - sizeof(uint16_t));
  RosBridge_WriteBytes(&state, sizeof(state));
}

static void RosBridge_SendAckFrame(uint16_t seq, uint8_t ackedType, uint8_t errorCode) {
  SmlArmAckFrame ack = {};
  ack.magic[0] = SML_PROTOCOL_MAGIC_0;
  ack.magic[1] = SML_PROTOCOL_MAGIC_1;
  ack.version = SML_PROTOCOL_VERSION;
  ack.msg_type = SML_MSG_ACK;
  ack.seq = seq;
  ack.acked_msg_type = ackedType;
  ack.error_code = errorCode;
  ack.crc16 = sml_crc16_ccitt(reinterpret_cast<const uint8_t *>(&ack),
                              sizeof(ack) - sizeof(uint16_t));
  RosBridge_WriteBytes(&ack, sizeof(ack));
}

static void RosBridge_HandleCommandFrame(const SmlArmCommandFrame *cmd) {
  CMD_LOCK();
  for (uint8_t i = 0U; i < SML_ARM_DOF; ++i) {
    if (isfinite(cmd->joint_pos_rad[i])) {
      s_cmdPosRad[i] = cmd->joint_pos_rad[i];
    }
    if (isfinite(cmd->joint_vel_rad_s[i])) {
      s_cmdVelRadS[i] = cmd->joint_vel_rad_s[i];
    }
  }
  if ((cmd->enable_mask & (1U << 6)) != 0U) {
    if (isfinite(cmd->gripper_pos_m[0])) {
      s_gripperShadowM[0] = cmd->gripper_pos_m[0];
    }
    if (isfinite(cmd->gripper_pos_m[1])) {
      s_gripperShadowM[1] = cmd->gripper_pos_m[1];
    }
  }
  s_cmdEnableMask = cmd->enable_mask & 0x3FU;
  s_lastCmdMs = millis();
  s_hasRosCmd = true;
  s_watchdogTripped = false;
  CMD_UNLOCK();

  RosBridge_SendStateFrame(cmd->seq);
}

static void RosBridge_HandleControlReq(const SmlArmControlReqFrame *req) {
  uint8_t err = 0U;

  if (req->msg_type == SML_MSG_HOME) {
    ROBOT_LOCK();
    if (s_estopActive) {
      err = ROBOT_ERR_BUSY;
    } else {
      (void)Robot_StopAll(false);
      RobotResult zr = Robot_SetZeroMask(req->axis_mask & 0x3FU);
      if (zr == ROBOT_OK) {
        CMD_LOCK();
        for (uint8_t i = 0U; i < SML_ARM_DOF; ++i) {
          if ((req->axis_mask & (1U << i)) != 0U) {
            s_cmdPosRad[i] = 0.0f;
            s_cmdVelRadS[i] = 0.0f;
          }
        }
        CMD_UNLOCK();
      } else {
        err = static_cast<uint8_t>(zr);
      }
    }
    ROBOT_UNLOCK();
    RosBridge_SendAckFrame(req->seq, SML_MSG_HOME, err);
    RosBridge_SendStateFrame(req->seq);
    return;
  }

  if (req->msg_type == SML_MSG_ESTOP) {
    if (req->action != 0U) {
      const bool hardStop = (req->action >= 2U);
      CMD_LOCK();
      s_estopActive = true;
      s_streamActive = false;
      s_hasRosCmd = false;
      CMD_UNLOCK();

      ROBOT_LOCK();
      RobotResult sr = Robot_StopAll(hardStop);
      (void)Robot_SetStreamMode(false);
      ROBOT_UNLOCK();
      err = static_cast<uint8_t>(sr);
    } else {
      float curPos[SML_ARM_DOF] = {};
      float curVel[SML_ARM_DOF] = {};
      ROBOT_LOCK();
      (void)Robot_GetAllStateRad(curPos, curVel, nullptr, nullptr);
      ROBOT_UNLOCK();

      CMD_LOCK();
      for (uint8_t i = 0U; i < SML_ARM_DOF; ++i) {
        s_cmdPosRad[i] = curPos[i];
        s_cmdVelRadS[i] = 0.0f;
      }
      s_estopActive = false;
      s_watchdogTripped = false;
      s_limitHit = false;
      CMD_UNLOCK();
    }
    RosBridge_SendAckFrame(req->seq, SML_MSG_ESTOP, err);
    RosBridge_SendStateFrame(req->seq);
  }
}

static void RosBridge_HandleConfigFrame(const SmlArmConfigFrame *cfg) {
  uint8_t err = 0U;
  ROBOT_LOCK();
  for (uint8_t i = 0U; i < SML_ARM_DOF; ++i) {
    const uint8_t id = i + 1U;
    if (!Robot_IsJointAvailable(id)) {
      continue;
    }

    JointConfig jc = {};
    jc.stepsPerRevolution = cfg->steps_per_rev[i];
    jc.gearRatio = cfg->gear_ratio[i];
    jc.minAngleDeg = cfg->min_angle_rad[i] * RAD_TO_DEG_F;
    jc.maxAngleDeg = cfg->max_angle_rad[i] * RAD_TO_DEG_F;
    jc.inverted = ((cfg->invert_mask >> i) & 0x01U) != 0U;

    RobotResult ur = Robot_UpdateConfig(id, &jc);
    if (ur != ROBOT_OK) {
      err = static_cast<uint8_t>(ur);
      break;
    }

    JointMotionConfig mc = {};
    mc.speedDegS = cfg->max_vel_rad_s[i] * RAD_TO_DEG_F;
    mc.accelerationDegS2 = cfg->max_accel_rad_s2[i] * RAD_TO_DEG_F;
    mc.linearAccelerationDeg = DEFAULT_LINEAR_ACCEL_DEG;
    ur = Robot_SetMotionConfig(id, &mc);
    if (ur != ROBOT_OK) {
      err = static_cast<uint8_t>(ur);
      break;
    }
  }
  if (err == 0U && s_streamActive) {
    (void)Robot_SetStreamMode(true);
  }
  ROBOT_UNLOCK();

  RosBridge_SendAckFrame(cfg->seq, SML_MSG_CONFIG_JOINTS, err);
  RosBridge_SendStateFrame(cfg->seq);
}

static void RosBridge_DispatchFrame(const uint8_t *buf, size_t len) {
  if (len < 4U) {
    return;
  }
  const uint8_t msgType = buf[3];
  switch (msgType) {
    case SML_MSG_CMD_JOINTS: {
      SmlArmCommandFrame cmd;
      memcpy(&cmd, buf, sizeof(cmd));
      RosBridge_HandleCommandFrame(&cmd);
      break;
    }
    case SML_MSG_HOME:
    case SML_MSG_ESTOP: {
      SmlArmControlReqFrame req;
      memcpy(&req, buf, sizeof(req));
      RosBridge_HandleControlReq(&req);
      break;
    }
    case SML_MSG_CONFIG_JOINTS: {
      SmlArmConfigFrame cfg;
      memcpy(&cfg, buf, sizeof(cfg));
      RosBridge_HandleConfigFrame(&cfg);
      break;
    }
    default:
      break;
  }
}

void RosBridge_FeedByte(uint8_t byte) {
  switch (s_rxState) {
    case RX_WAIT_MAGIC_0:
      if (byte == SML_PROTOCOL_MAGIC_0) {
        s_rxBuf[0] = byte;
        s_rxState = RX_WAIT_MAGIC_1;
      } else {
        Tool_FeedChar(static_cast<char>(byte));
      }
      break;

    case RX_WAIT_MAGIC_1:
      if (byte == SML_PROTOCOL_MAGIC_1) {
        s_rxBuf[1] = byte;
        s_rxState = RX_WAIT_VERSION;
      } else {
        Tool_FeedChar(static_cast<char>(SML_PROTOCOL_MAGIC_0));
        if (byte == SML_PROTOCOL_MAGIC_0) {
          s_rxBuf[0] = byte;
          s_rxState = RX_WAIT_MAGIC_1;
        } else {
          Tool_FeedChar(static_cast<char>(byte));
          s_rxState = RX_WAIT_MAGIC_0;
        }
      }
      break;

    case RX_WAIT_VERSION:
      if (byte == SML_PROTOCOL_VERSION) {
        s_rxBuf[2] = byte;
        s_rxState = RX_WAIT_TYPE;
      } else {
        Tool_FeedChar(static_cast<char>(SML_PROTOCOL_MAGIC_0));
        Tool_FeedChar(static_cast<char>(SML_PROTOCOL_MAGIC_1));
        Tool_FeedChar(static_cast<char>(byte));
        s_rxState = RX_WAIT_MAGIC_0;
      }
      break;

    case RX_WAIT_TYPE: {
      const size_t expected = sml_protocol_frame_size(byte);
      if (expected >= 6U && expected <= sizeof(s_rxBuf)) {
        s_rxBuf[3] = byte;
        s_rxIdx = 4U;
        s_rxExpectedLen = expected;
        s_rxState = RX_READ_PAYLOAD;
      } else {
        s_rxState = RX_WAIT_MAGIC_0;
      }
      break;
    }

    case RX_READ_PAYLOAD:
      s_rxBuf[s_rxIdx++] = byte;
      if (s_rxIdx >= s_rxExpectedLen) {
        if (sml_protocol_verify_crc(s_rxBuf, s_rxExpectedLen)) {
          RosBridge_DispatchFrame(s_rxBuf, s_rxExpectedLen);
        } else {
          ++s_crcErrorCount;
        }
        s_rxIdx = 0U;
        s_rxExpectedLen = 0U;
        s_rxState = RX_WAIT_MAGIC_0;
      }
      break;
  }
}

void RosBridge_PollSerial(void) {
  while (Serial.available() > 0) {
    const int c = Serial.read();
    if (c < 0) {
      break;
    }
    RosBridge_FeedByte(static_cast<uint8_t>(c));
  }
}

void RosBridge_MotionTick(uint32_t nowMs) {
  if (!Robot_IsReady()) {
    return;
  }

  float pos[SML_ARM_DOF] = {};
  float vel[SML_ARM_DOF] = {};
  uint8_t mask = 0U;
  bool shouldStream = false;
  bool triggerWatchdog = false;

  CMD_LOCK();
  if (!s_estopActive && s_hasRosCmd && (mask = s_cmdEnableMask) != 0U) {
    const uint32_t elapsed = nowMs - s_lastCmdMs;
    if (elapsed > ROS_WATCHDOG_TIMEOUT_MS) {
      triggerWatchdog = s_streamActive;
      s_streamActive = false;
      s_hasRosCmd = false;
      s_watchdogTripped = true;
    } else {
      for (uint8_t i = 0U; i < SML_ARM_DOF; ++i) {
        pos[i] = s_cmdPosRad[i];
        vel[i] = s_cmdVelRadS[i];
      }
      shouldStream = true;
    }
  } else if (s_streamActive) {
    triggerWatchdog = true;
    s_streamActive = false;
  }
  CMD_UNLOCK();

  if (triggerWatchdog) {
    ROBOT_LOCK();
    (void)Robot_StopAll(false);
    (void)Robot_SetStreamMode(false);
    ROBOT_UNLOCK();
    return;
  }

  if (!shouldStream) {
    return;
  }

  ROBOT_LOCK();
  if (!s_streamActive) {
    (void)Robot_SetStreamMode(true);
    CMD_LOCK();
    s_streamActive = true;
    CMD_UNLOCK();
  }
  bool limitHit = false;
  (void)Robot_StreamTargetsRad(pos, vel, mask, &limitHit);
  ROBOT_UNLOCK();

  CMD_LOCK();
  s_limitHit = limitHit;
  CMD_UNLOCK();
}

#if defined(ARDUINO_ARCH_ESP32) && !defined(SML_HOST_TEST)
static void RosBridge_TaskEntry(void *arg) {
  (void)arg;
  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000U / ROS_STREAM_RATE_HZ);
  for (;;) {
    RosBridge_MotionTick(millis());
    vTaskDelayUntil(&lastWake, (period > 0) ? period : 1);
  }
}
#endif

bool RosBridge_Init(void) {
  s_rxState = RX_WAIT_MAGIC_0;
  s_rxIdx = 0U;
  s_rxExpectedLen = 0U;
  s_hasRosCmd = false;
  s_streamActive = false;
  s_estopActive = false;
  s_watchdogTripped = false;
  s_limitHit = false;
  s_crcErrorCount = 0U;
  s_gripperShadowM[0] = 0.038f;
  s_gripperShadowM[1] = 0.038f;

#if defined(ARDUINO_ARCH_ESP32) && !defined(SML_HOST_TEST)
  if (s_robotMutex == nullptr) {
    s_robotMutex = xSemaphoreCreateMutex();
  }
  BaseType_t ok = xTaskCreatePinnedToCore(
      RosBridge_TaskEntry, "ros_motion_100hz", 4096U, nullptr, 3, nullptr, 1);
  return ok == pdPASS;
#else
  return true;
#endif
}

uint32_t RosBridge_GetCrcErrorCount(void) { return s_crcErrorCount; }
bool RosBridge_IsStreaming(void) { return s_streamActive; }
bool RosBridge_IsEstopActive(void) { return s_estopActive; }
bool RosBridge_IsWatchdogTripped(void) { return s_watchdogTripped; }
