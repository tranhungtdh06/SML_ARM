/**
 * @file    ros_bridge.h
 * @brief   Dual-mode (binary RT + ASCII fallback) ESP-IDF UART0 bridge on Core 0.
 */

#ifndef SML_ROS_BRIDGE_H
#define SML_ROS_BRIDGE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Initialize native ESP-IDF UART0 (921600 baud) and start Core-0 event-driven CommsTask.
bool RosBridge_Init(void);

// Legacy polling hook (no-op when Core-0 CommsTask is active).
void RosBridge_PollSerial(void);

// Feed one byte into the dual-mode parser (binary SM frames vs ASCII CLI).
void RosBridge_FeedByte(uint8_t byte);

// Legacy tick hook (Core-1 1 kHz MotionTask handles motion & watchdog).
void RosBridge_MotionTick(uint32_t nowMs);

// Thread-safe UART0 output helpers for binary frames and ASCII CLI.
void RosBridge_WriteBytes(const void *data, size_t len);
void RosBridge_Printf(const char *fmt, ...);
void RosBridge_Println(const char *str);

// Diagnostics.
uint32_t RosBridge_GetCrcErrorCount(void);
bool RosBridge_IsStreaming(void);
bool RosBridge_IsEstopActive(void);
bool RosBridge_IsWatchdogTripped(void);

#endif
