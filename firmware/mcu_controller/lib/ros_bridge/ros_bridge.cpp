/**
 * @file    ros_bridge.cpp
 * @brief   Real-time ROS 2 binary frame parser, state responder, and Core-1 100 Hz tracker.
 */

#include "ros_bridge.h"
#include "robot.h"
#include "robot_config.h"
#include "sml_arm_protocol.h"
#include "tool.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#if defined(ARDUINO_ARCH_ESP32) && !defined(SML_HOST_TEST)
#include <driver/uart.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

static portMUX_TYPE s_cmdMux = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t s_robotMutex = nullptr;
static SemaphoreHandle_t s_txMutex = nullptr;
static QueueHandle_t s_uartQueue = nullptr;
static bool s_uartReady = false;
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
#include <Arduino.h>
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
static uint32_t s_lastCmdUs = 0U;
static bool s_hasRosCmd = false;
static bool s_streamActive = false;
static bool s_estopActive = false;
static bool s_watchdogTripped = false;
static bool s_limitHit = false;
static uint32_t s_crcErrorCount = 0U;

void RosBridge_WriteBytes(const void *data, size_t len) {
  if (data == nullptr || len == 0U) {
    return;
  }
#if defined(ARDUINO_ARCH_ESP32) && !defined(SML_HOST_TEST)
  if (!s_uartReady) {
    return;
  }
  if (s_txMutex != nullptr) {
    xSemaphoreTake(s_txMutex, portMAX_DELAY);
  }
  uart_write_bytes(UART_NUM_0, reinterpret_cast<const char *>(data), len);
  if (s_txMutex != nullptr) {
    xSemaphoreGive(s_txMutex);
  }
#else
  Serial.write(reinterpret_cast<const uint8_t *>(data), len);
#endif
}

void RosBridge_Printf(const char *fmt, ...) {
  if (fmt == nullptr) {
    return;
  }
  char buf[256];
  va_list args;
  va_start(args, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  if (n > 0) {
    const size_t len = (static_cast<size_t>(n) < sizeof(buf))
                           ? static_cast<size_t>(n)
                           : (sizeof(buf) - 1U);
    RosBridge_WriteBytes(buf, len);
  }
}

void RosBridge_Println(const char *str) {
  if (str == nullptr) {
    RosBridge_WriteBytes("\n", 1U);
    return;
  }
  const size_t len = strlen(str);
  char buf[260];
  if (len + 1U < sizeof(buf)) {
    memcpy(buf, str, len);
    buf[len] = '\n';
    RosBridge_WriteBytes(buf, len + 1U);
  } else {
    RosBridge_WriteBytes(str, len);
    RosBridge_WriteBytes("\n", 1U);
  }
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
#if defined(ARDUINO_ARCH_ESP32) && !defined(SML_HOST_TEST)
  const uint32_t nowMs = static_cast<uint32_t>(esp_timer_get_time() / 1000LL);
#else
  const uint32_t nowMs = millis();
#endif
  const bool watchdogTripped =
      s_watchdogTripped || (s_streamActive && ((nowMs - s_lastCmdMs) > ROS_WATCHDOG_TIMEOUT_MS));
  if (watchdogTripped) {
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

#if defined(ARDUINO_ARCH_ESP32) && !defined(SML_HOST_TEST)
  state.timestamp_us = static_cast<uint32_t>(esp_timer_get_time());
#else
  state.timestamp_us = micros();
#endif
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
  float pos[SML_ARM_DOF] = {};
  float vel[SML_ARM_DOF] = {};
  uint8_t mask = 0U;
  bool estop = false;

  CMD_LOCK();
  for (uint8_t i = 0U; i < SML_ARM_DOF; ++i) {
    if (isfinite(cmd->joint_pos_rad[i])) {
      s_cmdPosRad[i] = cmd->joint_pos_rad[i];
    }
    if (isfinite(cmd->joint_vel_rad_s[i])) {
      s_cmdVelRadS[i] = cmd->joint_vel_rad_s[i];
    }
    pos[i] = s_cmdPosRad[i];
    vel[i] = s_cmdVelRadS[i];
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
  mask = s_cmdEnableMask;
#if defined(ARDUINO_ARCH_ESP32) && !defined(SML_HOST_TEST)
  const int64_t nowUs = esp_timer_get_time();
  s_lastCmdMs = static_cast<uint32_t>(nowUs / 1000LL);
  s_lastCmdUs = static_cast<uint32_t>(nowUs);
#else
  s_lastCmdMs = millis();
  s_lastCmdUs = micros();
#endif
  s_hasRosCmd = true;
  s_watchdogTripped = false;
  estop = s_estopActive;
  CMD_UNLOCK();

  if (!estop && mask != 0U && Robot_IsReady()) {
    bool limitHit = false;
    ROBOT_LOCK();
    (void)Robot_StreamTargetsRad(pos, vel, mask, &limitHit);
    ROBOT_UNLOCK();

    CMD_LOCK();
    s_streamActive = true;
    s_limitHit = limitHit;
    CMD_UNLOCK();
  }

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
      Robot_SetEstop(true);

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
      Robot_SetEstop(false);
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
#if defined(SML_HOST_TEST) || !defined(ARDUINO_ARCH_ESP32)
  uint8_t buf[128];
  while (Serial.available() > 0) {
    int avail = Serial.available();
    if (avail <= 0) {
      break;
    }
    const size_t toRead = (static_cast<size_t>(avail) < sizeof(buf))
                              ? static_cast<size_t>(avail)
                              : sizeof(buf);
    const size_t n = Serial.readBytes(buf, toRead);
    if (n == 0U) {
      break;
    }
    for (size_t i = 0U; i < n; ++i) {
      RosBridge_FeedByte(buf[i]);
    }
  }
#endif
}

void RosBridge_MotionTick(uint32_t nowMs) {
  (void)nowMs;
}

#if defined(ARDUINO_ARCH_ESP32) && !defined(SML_HOST_TEST)
static void RosBridge_CommsTask(void *arg) {
  (void)arg;
  uart_event_t event;
  uint8_t buf[256];

  for (;;) {
    if (xQueueReceive(s_uartQueue, &event, portMAX_DELAY) != pdTRUE) {
      continue;
    }
    if (event.type == UART_DATA) {
      size_t buffered = 0U;
      while (uart_get_buffered_data_len(UART_NUM_0, &buffered) == ESP_OK && buffered > 0U) {
        const size_t toRead = (buffered < sizeof(buf)) ? buffered : sizeof(buf);
        const int n = uart_read_bytes(UART_NUM_0, buf, toRead, 0);
        if (n <= 0) {
          break;
        }
        for (int i = 0; i < n; ++i) {
          RosBridge_FeedByte(buf[i]);
        }
      }
    } else if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL) {
      uart_flush_input(UART_NUM_0);
      xQueueReset(s_uartQueue);
    }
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
  if (s_txMutex == nullptr) {
    s_txMutex = xSemaphoreCreateMutex();
  }

  if (!s_uartReady) {
    uart_config_t uartCfg = {};
    uartCfg.baud_rate = ROS_SERIAL_BAUD_RATE;
    uartCfg.data_bits = UART_DATA_8_BITS;
    uartCfg.parity = UART_PARITY_DISABLE;
    uartCfg.stop_bits = UART_STOP_BITS_1;
    uartCfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uartCfg.source_clk = UART_SCLK_APB;

    if (uart_is_driver_installed(UART_NUM_0)) {
      uart_driver_delete(UART_NUM_0);
    }
    if (uart_driver_install(UART_NUM_0, 4096, 4096, 24, &s_uartQueue, 0) != ESP_OK) {
      return false;
    }
    if (uart_param_config(UART_NUM_0, &uartCfg) != ESP_OK) {
      return false;
    }
    if (uart_set_pin(UART_NUM_0, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE,
                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
      return false;
    }
    (void)uart_set_rx_full_threshold(UART_NUM_0, 64);
    (void)uart_set_rx_timeout(UART_NUM_0, 2);
    s_uartReady = true;
  }

  BaseType_t ok = xTaskCreatePinnedToCore(
      RosBridge_CommsTask, "CommsTask", 4096U, nullptr, configMAX_PRIORITIES - 3, nullptr, 0);
  return ok == pdPASS;
#else
  return true;
#endif
}

uint32_t RosBridge_GetCrcErrorCount(void) { return s_crcErrorCount; }
bool RosBridge_IsStreaming(void) { return s_streamActive; }
bool RosBridge_IsEstopActive(void) { return s_estopActive; }
bool RosBridge_IsWatchdogTripped(void) { return s_watchdogTripped; }
