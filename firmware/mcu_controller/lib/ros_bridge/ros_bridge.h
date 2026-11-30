#ifndef SML_ROS_BRIDGE_H_
#define SML_ROS_BRIDGE_H_

/**
 * @file    ros_bridge.h
 * @brief   Dual-mode (binary RT + ASCII fallback) ROS 2 serial bridge and 100 Hz control task.
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Initialize ROS bridge state and start the Core-1 100 Hz motion task (on ESP32).
bool RosBridge_Init(void);

// Poll Serial RX without blocking; routes binary SM frames here and ASCII bytes to Tool_FeedChar().
void RosBridge_PollSerial(void);

// Feed a single byte from UART RX into the dual-mode parser.
void RosBridge_FeedByte(uint8_t byte);

// Deterministic 100 Hz motion tick (called by Core-1 FreeRTOS task or unit tests).
void RosBridge_MotionTick(uint32_t nowMs);

// Status helpers for diagnostics and unit testing.
uint32_t RosBridge_GetCrcErrorCount(void);
bool RosBridge_IsStreaming(void);
bool RosBridge_IsEstopActive(void);
bool RosBridge_IsWatchdogTripped(void);

#ifdef __cplusplus
}
#endif

#endif // SML_ROS_BRIDGE_H_
