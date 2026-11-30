#ifndef SML_ARM_PROTOCOL_H_
#define SML_ARM_PROTOCOL_H_

/**
 * @file sml_arm_protocol.h
 * @brief Shared host-to-MCU binary communication protocol for SML-Arm.
 *
 * Designed for deterministic serial (USB-UART @ 921600 baud / RS-485) transport
 * between the ROS 2 ros2_control SystemInterface and the ESP32-S3 MCU controller.
 * All multi-byte fields use little-endian byte ordering.
 */

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SML_PROTOCOL_MAGIC_0 0x53U /* 'S' */
#define SML_PROTOCOL_MAGIC_1 0x4DU /* 'M' */
#define SML_PROTOCOL_VERSION 1U

#define SML_ARM_DOF 6U
#define SML_GRIPPER_JOINTS 2U

typedef enum {
  SML_MSG_CMD_JOINTS = 0x01U,
  SML_MSG_STATE_JOINTS = 0x02U,
  SML_MSG_HOME = 0x03U,
  SML_MSG_ESTOP = 0x04U,
  SML_MSG_CONFIG_JOINTS = 0x05U,
  SML_MSG_ACK = 0x06U
} SmlMsgType;

typedef enum {
  SML_STATUS_OK = 0x00U,
  SML_STATUS_HOMED = (1U << 0),
  SML_STATUS_ENABLED = (1U << 1),
  SML_STATUS_ESTOP = (1U << 2),
  SML_STATUS_DRIVER_FAULT = (1U << 3),
  SML_STATUS_LIMIT_HIT = (1U << 4),
  SML_STATUS_WATCHDOG_TRIPPED = (1U << 5),
  SML_STATUS_STREAMING = (1U << 6)
} SmlStatusFlags;

#if defined(__GNUC__) || defined(__clang__)
#define SML_PACKED __attribute__((packed))
#else
#define SML_PACKED
#pragma pack(push, 1)
#endif

typedef struct SML_PACKED {
  uint8_t magic[2];
  uint8_t version;
  uint8_t msg_type;
  uint16_t seq;
  uint8_t enable_mask; /**< Bits 0..5: dof_joint1..6, Bit 6: gripper */
  uint8_t reserved;
  float joint_pos_rad[SML_ARM_DOF];       /**< Target dof_joint1..6 angles (rad) */
  float joint_vel_rad_s[SML_ARM_DOF];     /**< Feedforward/limit velocities (rad/s) */
  float gripper_pos_m[SML_GRIPPER_JOINTS]; /**< Target finger opening [0.0, 0.040] (m) */
  uint16_t crc16;                          /**< CRC-16-CCITT over preceding bytes */
} SmlArmCommandFrame;

typedef struct SML_PACKED {
  uint8_t magic[2];
  uint8_t version;
  uint8_t msg_type;
  uint16_t seq;
  uint16_t status_flags;                   /**< Bitmask of SmlStatusFlags */
  uint32_t timestamp_us;                   /**< MCU monotonic microsecond clock */
  float joint_pos_rad[SML_ARM_DOF];        /**< Measured dof_joint1..6 angles (rad) */
  float joint_vel_rad_s[SML_ARM_DOF];      /**< Measured dof_joint1..6 velocities (rad/s) */
  float gripper_pos_m[SML_GRIPPER_JOINTS]; /**< Measured finger openings (m) */
  uint16_t crc16;                          /**< CRC-16-CCITT over preceding bytes */
} SmlArmStateFrame;

typedef struct SML_PACKED {
  uint8_t magic[2];
  uint8_t version;
  uint8_t msg_type;
  uint16_t seq;
  uint8_t axis_mask; /**< Bits 0..5: arm axes, Bit 6: gripper, 0x7F: all */
  uint8_t action;    /**< 0: start homing / clear E-Stop, 1: assert E-Stop */
  uint16_t crc16;
} SmlArmControlReqFrame;

typedef struct SML_PACKED {
  uint8_t magic[2];
  uint8_t version;
  uint8_t msg_type;
  uint16_t seq;
  uint8_t invert_mask; /**< Bits 0..5: direction inversion for dof_joint1..6 */
  uint8_t reserved;
  uint32_t steps_per_rev[SML_ARM_DOF];
  float gear_ratio[SML_ARM_DOF];
  float min_angle_rad[SML_ARM_DOF];
  float max_angle_rad[SML_ARM_DOF];
  float max_vel_rad_s[SML_ARM_DOF];
  float max_accel_rad_s2[SML_ARM_DOF];
  uint16_t crc16;
} SmlArmConfigFrame;

typedef struct SML_PACKED {
  uint8_t magic[2];
  uint8_t version;
  uint8_t msg_type;
  uint16_t seq;
  uint8_t acked_msg_type;
  uint8_t error_code; /**< 0: OK, non-zero: firmware error code */
  uint16_t crc16;
} SmlArmAckFrame;

#if !defined(__GNUC__) && !defined(__clang__)
#pragma pack(pop)
#endif

/**
 * @brief Return expected serialized byte length for msg_type, or 0 if unknown.
 */
static inline size_t sml_protocol_frame_size(uint8_t msg_type) {
  switch (msg_type) {
    case SML_MSG_CMD_JOINTS:
      return sizeof(SmlArmCommandFrame);
    case SML_MSG_STATE_JOINTS:
      return sizeof(SmlArmStateFrame);
    case SML_MSG_HOME:
    case SML_MSG_ESTOP:
      return sizeof(SmlArmControlReqFrame);
    case SML_MSG_CONFIG_JOINTS:
      return sizeof(SmlArmConfigFrame);
    case SML_MSG_ACK:
      return sizeof(SmlArmAckFrame);
    default:
      return 0U;
  }
}

/**
 * @brief Compute CRC-16-CCITT (poly 0x1021, init 0xFFFF) over a byte buffer.
 */
static inline uint16_t sml_crc16_ccitt(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFFU;
  for (size_t i = 0U; i < len; ++i) {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t bit = 0U; bit < 8U; ++bit) {
      if ((crc & 0x8000U) != 0U) {
        crc = (uint16_t)((crc << 1) ^ 0x1021U);
      } else {
        crc = (uint16_t)(crc << 1);
      }
    }
  }
  return crc;
}

/**
 * @brief Validate CRC-16-CCITT stored in the final 2 little-endian bytes of frame.
 */
static inline int sml_protocol_verify_crc(const uint8_t *buf, size_t frame_len) {
  if (buf == NULL || frame_len < 4U) {
    return 0;
  }
  const uint16_t expected = sml_crc16_ccitt(buf, frame_len - 2U);
  const uint16_t received =
      (uint16_t)buf[frame_len - 2U] | ((uint16_t)buf[frame_len - 1U] << 8);
  return (expected == received) ? 1 : 0;
}

#ifdef __cplusplus
}
#endif

#endif /* SML_ARM_PROTOCOL_H_ */
