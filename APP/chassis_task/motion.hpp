#pragma once

#include <algorithm>
#include <cmath>

#ifdef TR1_STUDIO_SIM
#define TR1_PARAM inline
#else
#define TR1_PARAM constexpr
#endif

namespace motion {

// 底盘线速度、加速度用 m/s、m/s²，舵向规划参数用 rad/s、rad/s²。
// 注意：当前底层 chassis_solution.hpp 为 main 原版，kWheelMaxSpeed = 2.5f；
//       因此 kMaxWheelSpeed 先与之对齐为 2.5f；将来升到 2.5~3.0 m/s 档时两处一起提高到 4.2f。
// 递进提速测试档位参考：
//   1. 低速首测档          : Speed = 1.5, Accel = 2.6, Brake = 1.5 (kWheelMaxSpeed = 2.5，已在 2b6ea63 实车验证)
//   2. 常规比赛档          : Speed = 2.0, Accel = 3.2, Brake = 1.5 (已实车验证零过冲)
//   3. 高速进阶档 (当前默认): Speed = 2.5, Accel = 3.8, Brake = 1.5 (两处轮速上限同步至 3.8，保持实测安全制动)
//   4. 极限冲刺档          : Speed = 3.0, Accel = 4.5, Brake = 1.6 (需同步把两处轮速上限提到 4.2，并先验摩擦与刹车)
// TR1_STUDIO_BEGIN:motion_limits
TR1_PARAM float kMaxChassisSpeed = 2.5f;
TR1_PARAM float kMaxWheelSpeed = 3.8f;
TR1_PARAM float kMaxAccel = 3.8f;
TR1_PARAM float kBrakeAccel = 1.5f;
TR1_PARAM float kMaxJerk = 60.0f;
TR1_PARAM float kMaxSteerRate = 10.0f;
TR1_PARAM float kMaxSteerAccel = 80.0f;
TR1_PARAM float kYawSkewLeadS = 0.03f;
// TR1_STUDIO_END:motion_limits
constexpr float kDegToRad = 0.01745329252f;

// 轮心相对底盘中心的坐标，按轮号 0~3 排列，单位 m。
constexpr float kWheelX[4] = {0.25f, -0.25f, -0.25f, 0.25f};
constexpr float kWheelY[4] = {0.22125f, 0.22125f, -0.22125f, -0.22125f};

inline float stick(float delta, float span, float dead){
    float u = std::clamp((std::abs(delta) - dead) / (span - dead), 0.0f, 1.0f);
    return std::copysign(u * (0.4f + 0.6f * u * u), delta);
}
} // namespace motion
