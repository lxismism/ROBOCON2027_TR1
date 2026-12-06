/**
 * @file claw_task.hpp
 * @brief 夹爪执行任务头文件（仅负责按指令控制 rise/rotate/grip 三个电机）
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"

void clawTask(void *argument);

#ifdef __cplusplus
}

namespace claw1_limits {
inline constexpr float kGripMinDeg = -140.0f;
inline constexpr float kGripMaxDeg = 165.0f;
}

namespace claw2_limits {
inline constexpr float kRotateMinDeg = -180.0f;
inline constexpr float kRotateMaxDeg = 180.0f;
inline constexpr float kGripMinDeg = -180.0f;
inline constexpr float kGripMaxDeg = 165.0f;
}
#endif

