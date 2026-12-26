#pragma once

#include <algorithm>
#include <cmath>

#ifdef TR1_STUDIO_SIM
#define TR1_PARAM inline
#else
#define TR1_PARAM constexpr
#endif

namespace motion {

// 底盘线速度、加速度用 m/s、m/s²，舵向规划参数用 rad/s、rad/s²。带载上限待实测。
// TR1_STUDIO_BEGIN:motion_limits
TR1_PARAM float kMaxChassisSpeed = 1.6f;
TR1_PARAM float kMaxWheelSpeed = 3.0f;
TR1_PARAM float kMaxAccel = 3.0f;
TR1_PARAM float kBrakeAccel = 1.8f;
TR1_PARAM float kMaxJerk = 60.0f;
TR1_PARAM float kMaxSteerRate = 7.0f;
TR1_PARAM float kMaxSteerAccel = 48.0f;
// TR1_STUDIO_END:motion_limits
constexpr float kDegToRad = 0.01745329252f;

// 轮心相对底盘中心的坐标，按轮号 0~3 排列，单位 m。
constexpr float kWheelX[4] = {0.25f, -0.25f, -0.25f, 0.25f};
constexpr float kWheelY[4] = {0.22125f, 0.22125f, -0.22125f, -0.22125f};

inline float stick(float delta, float span, float dead){
    float u = std::clamp((std::abs(delta) - dead) / (span - dead), 0.0f, 1.0f);
    return std::copysign(u * (0.4f + 0.6f * u * u), delta);
}

inline float wrap(float d){
    return std::remainder(d, 360.0f);
}

struct Wheel {
    float angle, speed;
};

struct Steering {
    bool valid{}, reverse{}, holding{};
    float last_angle{};

    Wheel target(float angle, float speed, float actual, bool near_centre){
        // 只保持靠近瞬心的单轮，整车微调时仍允许转舵。
        holding = near_centre && std::abs(speed) < (holding ? 0.05f : 0.02f);
        if(holding){
            if(!valid){
                last_angle = actual;
                valid = true;
            }
            return {last_angle, speed * std::cos((angle - last_angle) * kDegToRad)};
        }
        float angle_err = wrap(angle - actual);
        // 90° 两侧各留 4° 滞回，避免驱动正反反复切换。
        if(!valid || std::abs(std::abs(angle_err) - 90.0f) > 4.0f){
            reverse = std::abs(angle_err) > 90;
        }
        if(reverse){
            angle_err = wrap(angle_err + 180.0f);
        }
        valid = true;
        last_angle = actual + angle_err;
        return {last_angle, reverse ? -speed : speed};
    }
};

struct Slew {
    float position{}, rate{};
    bool valid{};

    float advance(float measured, float requested, float dt){
        if(!valid){
            position = measured;
            rate = 0;
            valid = true;
        }
        const float error = wrap(requested - position);
        const float max_rate = kMaxSteerRate / kDegToRad, max_accel = kMaxSteerAccel / kDegToRad;
        // 剩余角度越小，允许的角速度越低，保证到目标前能减速。
        float desired = std::copysign(std::min(max_rate, std::sqrt(2 * max_accel * std::abs(error))), error);
        if(std::abs(error) < max_accel * dt * dt && std::abs(rate) <= max_accel * dt){
            rate = 0;
            position = requested;
        } else {
            rate += std::clamp(desired - rate, -max_accel * dt, max_accel * dt);
            position += rate * dt;
        }
        return wrap(position - measured);
    }
};
} // namespace motion
