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
// 注意：底层 chassis_solution.hpp 的 kWheelMaxSpeed 已同步为 4.2f，与下方 kMaxWheelSpeed 保持一致。
// 递进提速测试档位参考：
//   1. 低速首测档          : Speed = 1.5, Accel = 2.6, Brake = 1.5 (kWheelMaxSpeed = 2.5，已在 2b6ea63 实车验证)
//   2. 常规比赛档          : Speed = 2.0, Accel = 3.2, Brake = 1.5 (已实车验证零过冲)
//   3. 高速进阶档          : Speed = 2.5, Accel = 3.8, Brake = 1.5 (已在 60127d8 实车验证)
//   4. 极限冲刺档 (当前默认): Speed = 3.0, Accel = 4.5, Brake = 2.8 (四轮VESC配平-15A + 宽START转向窗 + 低滞后前瞻)
// TR1_STUDIO_BEGIN:motion_limits
TR1_PARAM float kMaxChassisSpeed = 3.0f;
TR1_PARAM float kMaxWheelSpeed = 4.2f;
TR1_PARAM float kMaxAccel = 4.5f;
TR1_PARAM float kBrakeAccel = 2.8f;
TR1_PARAM float kMaxJerk = 60.0f;
TR1_PARAM float kMaxSteerRate = 15.0f;
TR1_PARAM float kMaxSteerAccel = 140.0f;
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

// RANDOM_START 起点切向生成：
// - 动中切轨（合速度 > 0.25 m/s 且朝向前方 ±75° 内）优先沿当前速度方向，防起步甩尾；
// - 低速/静止起步时按相对预设 P0 的偏移在预设切向与弦向 P1-P0 间平滑混合；
// - 统一夹紧到弦向 ±75° 前向锥内防回勾，并按弦长比缩放预设切向模长以保持保形五次首段形态。
inline void computeStartDirection(float actual_x, float actual_y,
                                  float preset_p0_x, float preset_p0_y,
                                  float p1_x, float p1_y,
                                  float preset_dx, float preset_dy,
                                  float vx, float vy,
                                  float &out_dx, float &out_dy){
    const float cx = p1_x - actual_x;
    const float cy = p1_y - actual_y;
    const float d_actual = std::hypot(cx, cy);
    if(d_actual <= 1e-3f){
        out_dx = preset_dx;
        out_dy = preset_dy;
        return;
    }

    const float chx = cx / d_actual;
    const float chy = cy / d_actual;
    const float d_preset = std::hypot(p1_x - preset_p0_x, p1_y - preset_p0_y);
    const float preset_norm = std::hypot(preset_dx, preset_dy);
    const float target_mag = (preset_norm > 1e-4f && d_preset > 1e-3f)
        ? (preset_norm * std::clamp(d_actual / d_preset, 0.5f, 1.5f))
        : d_actual;

    // cos(75°), sin(75°)
    constexpr float kConeCos = 0.258819045f;
    constexpr float kConeSin = 0.965925826f;

    float ux = chx;
    float uy = chy;
    const float speed = std::hypot(vx, vy);
    bool use_vel = false;
    if(speed > 0.25f){
        const float vux = vx / speed;
        const float vuy = vy / speed;
        if(vux * chx + vuy * chy > kConeCos){
            ux = vux;
            uy = vuy;
            use_vel = true;
        }
    }

    if(!use_vel){
        const float px = (preset_norm > 1e-4f) ? (preset_dx / preset_norm) : chx;
        const float py = (preset_norm > 1e-4f) ? (preset_dy / preset_norm) : chy;
        const float offset = std::hypot(actual_x - preset_p0_x, actual_y - preset_p0_y);
        const float blend = std::clamp(offset / 0.8f, 0.0f, 1.0f);
        const float bx = (1.0f - blend) * px + blend * chx;
        const float by = (1.0f - blend) * py + blend * chy;
        const float bnorm = std::hypot(bx, by);
        if(bnorm > 1e-4f){
            ux = bx / bnorm;
            uy = by / bnorm;
        }
    }

    if(ux * chx + uy * chy < kConeCos){
        const float sign = ((chx * uy - chy * ux) >= 0.0f) ? 1.0f : -1.0f;
        ux = chx * kConeCos - chy * (sign * kConeSin);
        uy = chx * (sign * kConeSin) + chy * kConeCos;
    }

    out_dx = ux * target_mag;
    out_dy = uy * target_mag;
}
} // namespace motion
