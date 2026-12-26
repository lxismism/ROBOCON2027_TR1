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

struct ClawUnitCmd;
ClawUnitCmd getMiddleClawCommand();
struct TailGripCmd;
TailGripCmd getTailGripCommand();

// 灵足夹持参数。每个配置按外爪、内爪排列，只写第一项时其余沿用默认值。
namespace grip_config {
struct Params {
    float error_deg = 1.0f;           // 合拢目标 - 实测角度的下限
    float contact_torque_nm = 0.8f;   // 接触力矩下限
    float max_speed_deg_s = 5.0f;     // 接触时允许的最大绝对速度
    uint8_t samples = 20;             // 每 5 ms 采样一次
    float hold_torque_nm = 2.0f;      // 确认夹紧后的保压力矩
    float slip_deg = 10.0f;            // 夹紧后继续合拢的最大行程
};
struct Pair { Params outer, inner; };
inline constexpr Pair normal{{1.0f}, {1.0f}};
inline constexpr Pair up{{10.0f}, {3.0f}};
// Down 使用位置控制，不使用接触或保压参数。

constexpr bool valid(Params p) {
    return p.error_deg > 0 && p.contact_torque_nm > 0 && p.max_speed_deg_s >= 0 &&
           p.samples > 0 && p.hold_torque_nm > 0 && p.slip_deg > 0;
}
static_assert(valid(normal.outer) && valid(normal.inner) && valid(up.outer) && valid(up.inner));
} // namespace grip_config

namespace claw1_limits {
inline constexpr float kGripMinDeg = -160.0f;
inline constexpr float kGripMaxDeg = 161.0f;
}

namespace claw2_limits {
inline constexpr float kRotateMinDeg = -360.0f;
inline constexpr float kRotateMaxDeg = 360.0f;
inline constexpr float kGripMinDeg = -210.0f;
inline constexpr float kGripMaxDeg = 97.0f;
}

namespace middle_claw_limits {
inline constexpr float kGripMinDeg = -189.0f;
inline constexpr float kGripMaxDeg = 0.0f;
inline constexpr float kGripSpeedDegS = 180.0f;
}
#endif

