#pragma once

#include "motion.hpp"

namespace motion {

// 制动前瞻时间与速度斜坡响应时间。
// TR1_STUDIO_BEGIN:speed_plan_params
TR1_PARAM float kBrakeDelay = 0.13f;           // 制动建立前瞻时间 (s)
TR1_PARAM float kSpeedResponseTime = 0.04f;    // 速度斜坡响应时间常数 (s)
// TR1_STUDIO_END:speed_plan_params

inline float stopDistance(float v){
    return v * kBrakeDelay + v * v / (2.0f * kBrakeAccel);
}

inline float safeSpeed(float d){
    const float b = kBrakeAccel * kBrakeDelay;
    return std::sqrt(b * b + 2.0f * kBrakeAccel * std::max(0.0f, d)) - b;
}

struct Geometry {
    float tx, ty;               // 路径单位切线
    float kappa;                // 路径解析有符号曲率 (1/m)
    float yaw, slope;           // 航向角 (rad) 与航向对弧长的导数 (rad/m)
    float limit;                // 外部局部速度上限 (m/s)
    float accel = kMaxAccel;    // 局部可用切向加速度上限 (m/s²)
    float brake = kBrakeAccel;  // 局部可用切向减速度上限 (m/s²)
    float yaw_rate = 3.14159265f;
};

// 航向窗口按弧长定义。角度输入用度，规划器内的角度导数用 rad/m。
struct YawWindow {
    float start, length, from_deg, delta_deg;

    float band() const{ return std::abs(delta_deg) > 135.0f ? 0.17f : 0.4f; }

    float angle(float s) const{
        if(length <= 1e-6f) return from_deg;
        float u = std::clamp((s - start) / length, 0.0f, 1.0f);
        float b = band(), d = std::min(u, 1.0f - u), z = d / b;
        float area = d < b ? b * z * z * z * (1.0f - 0.5f * z) : d - 0.5f * b;
        float progress = area / (1.0f - b);
        return from_deg + delta_deg * (u < 0.5f ? progress : 1.0f - progress);
    }

    float slope(float s) const{
        if(length <= 1e-6f) return 0.0f;
        float u = (s - start) / length;
        float z = std::clamp(std::min(u, 1.0f - u) / band(), 0.0f, 1.0f);
        return z * z * (3.0f - 2.0f * z) * delta_deg * kDegToRad / (length * (1.0f - band()));
    }

    // 旋转反馈不能随意把瞬心拉到轮心附近。保留路径自身要求的旋转及终点对角能力。
    float limitCorrection(float s, float speed, float feed_deg, float request_deg) const{
        if(s <= start || s >= start + length) return request_deg;
        constexpr float kRotationRatio = 0.75f;
        const float radius = std::sqrt(kWheelX[0] * kWheelX[0] + kWheelY[0] * kWheelY[0]);
        float cap = std::max(std::abs(feed_deg), kRotationRatio * speed / (radius * kDegToRad));
        return std::clamp(request_deg, -cap, cap);
    }

    // 覆盖节点两侧的线性插值段，短窗口也不能漏掉两段角加速度峰值。
    void constrain(Geometry &g, float s, float ds, float rate, float accel) const{
        g.yaw_rate = rate;
        if(length <= 1e-6f || s + ds <= start || s - ds >= start + length) return;
        float b = band(), edge = b * length;
        float d = std::min(s - start, start + length - s);
        float lo = std::clamp((d - ds) / edge, 0.0f, 1.0f);
        float hi = std::clamp((d + ds) / edge, 0.0f, 1.0f);
        float peak = std::abs(delta_deg) * kDegToRad / (length * (1.0f - b));
        float first = peak * hi * hi * (3.0f - 2.0f * hi);
        if(first < 1e-6f) return;
        g.limit = std::min(g.limit, rate / first);
        // |ψ''| v² + |ψ'| |a| ≤ α。匀转段可把全部余量用于平移加减速。
        float z = std::clamp(0.5f, lo, hi);
        float second = peak * 6.0f * z * (1.0f - z) / edge;
        float budget = second > 0.0f ? 0.5f * accel : accel;
        g.accel = std::min(g.accel, budget / first);
        g.brake = std::min(g.brake, budget / first);
        if(second > 0.0f){
            const float used_tangential = first * std::max(g.accel, g.brake);
            g.limit = std::min(g.limit, std::sqrt(std::max(0.0f, accel - used_tangential) / second));
        }
    }
};

// 先把沿轨分量压到上限内；合速度超总限速时优先保留横向纠偏，只削减沿轨分量。
inline float limitTranslation(float &vx, float &vy, float tx, float ty, float limit,
                              float max_speed = kMaxChassisSpeed){
    float along = vx * tx + vy * ty;
    float lat = -vx * ty + vy * tx;
    if(along > limit){
        along = limit;
    }
    const float speed_sq = along * along + lat * lat;
    if(speed_sq > max_speed * max_speed){
        lat = std::clamp(lat, -max_speed, max_speed);
        const float max_along = std::sqrt(std::max(0.0f, max_speed * max_speed - lat * lat));
        along = std::clamp(along, -max_along, max_along);
    }
    vx = along * tx - lat * ty;
    vy = along * ty + lat * tx;
    return std::clamp(along, 0.0f, std::max(0.0f, limit));
}

inline float limitYawRate(float requested, float previous, float dt, float max_rate, float max_accel){
    float step = max_accel * dt;
    return std::clamp(std::clamp(requested, -max_rate, max_rate), previous - step, previous + step);
}

struct Plan {
    static constexpr int kMaxSegments = 256;
    float speed_sq[kMaxSegments + 1]{};
    float brake_sq[kMaxSegments + 1]{};
    float accel_limit[kMaxSegments + 1]{};
    float brake_limit[kMaxSegments + 1]{};
    float node_kappa[kMaxSegments + 1]{};
    float wheel_ratio[kMaxSegments + 1][4]{};
    float length{}, ds{}, terminal{}, initial{}, margin{};
    float lat_accel_budget{1.6f};
    float cmd_speed{}, cmd_accel{};
    int count{}, next{};
    float previous_angle[4]{}, previous_slope[4]{}, previous_ratio[4]{};
    bool ready{};

    void start(float distance, float v0, float end, float lat_accel = 1.6f){
        length = distance;
        initial = std::clamp(v0, 0.0f, kMaxChassisSpeed);
        terminal = std::clamp(end, 0.0f, kMaxChassisSpeed);
        lat_accel_budget = std::max(0.2f, lat_accel);
        count = std::clamp(int(std::ceil(length / 0.05f)), 2, kMaxSegments);
        ds = (length > 0.0f) ? (length / static_cast<float>(count)) : 0.0f;
        next = 0;
        ready = false;
        cmd_speed = initial;
        cmd_accel = 0.0f;
        margin = distance;
    }

    void node(int i, Geometry g){
        const float abs_kappa = std::abs(g.kappa);
        node_kappa[i] = abs_kappa;

        float limit = std::min(kMaxChassisSpeed, g.limit);
        if(abs_kappa > 1e-4f){
            limit = std::min(limit, std::sqrt(lat_accel_budget / abs_kappa));
        }
        if(std::abs(g.slope) > 0.001f){
            limit = std::min(limit, g.yaw_rate / std::abs(g.slope));
        }

        const float c = std::cos(g.yaw), s = std::sin(g.yaw);
        const float tx = c * g.tx + s * g.ty;
        const float ty = -s * g.tx + c * g.ty;

        float max_ratio = 1.0f;
        float steer_accel_cap = g.accel;
        float steer_brake_cap = g.brake;
        for(int j = 0; j < 4; j++){
            const float u = tx - kWheelY[j] * g.slope;
            const float v = ty + kWheelX[j] * g.slope;
            const float q = std::sqrt(u * u + v * v);
            max_ratio = std::max(max_ratio, q);

            const float angle = std::atan2(v, u);
            float slope = 0.0f;
            if(i > 0 && q > 0.04f && previous_ratio[j] > 0.04f && ds > 1e-6f){
                slope = std::remainder(angle - previous_angle[j], 3.14159265f) / ds;
                if(std::abs(slope) > 0.001f){
                    limit = std::min(limit, kMaxSteerRate / std::abs(slope));
                }
                const float angle_second = std::abs(slope - previous_slope[j]) / ds;
                if(i > 1 && angle_second > 0.001f){
                    // 解析切线消除了折线拐点噪声，舵角二阶导平滑分配 75% 给几何曲率、25% 给切向加减速
                    limit = std::min(limit, std::sqrt(0.75f * kMaxSteerAccel / angle_second));
                    if(std::abs(slope) > 0.001f){
                        const float tang_cap = 0.25f * kMaxSteerAccel / std::abs(slope);
                        steer_accel_cap = std::min(steer_accel_cap, tang_cap);
                        steer_brake_cap = std::min(steer_brake_cap, tang_cap);
                    }
                } else if(std::abs(slope) > 0.001f){
                    // 恒曲率段无几何二阶项占用，全部舵角加速度预算可用于切向加减速
                    const float tang_cap = kMaxSteerAccel / std::abs(slope);
                    steer_accel_cap = std::min(steer_accel_cap, tang_cap);
                    steer_brake_cap = std::min(steer_brake_cap, tang_cap);
                }
            }
            wheel_ratio[i][j] = q;
            previous_angle[j] = angle;
            previous_slope[j] = slope;
            previous_ratio[j] = q;
        }
        limit = std::min(limit, kMaxWheelSpeed / max_ratio);
        accel_limit[i] = steer_accel_cap;
        brake_limit[i] = steer_brake_cap;
        speed_sq[i] = limit * limit;
    }

    // 摩擦圆 + 单轮行程双向包络扫描：弯心优先保向心抓地，出弯立即释放满额切向加速度。
    void reachable(int from, int to, float bound, const float (&node_cap)[kMaxSegments + 1]){
        const float k_avg = 0.5f * (node_kappa[from] + node_kappa[to]);
        const float lat_ratio = std::min(0.92f, k_avg * speed_sq[from] / lat_accel_budget);
        const float friction_scale = std::sqrt(std::max(0.15f, 1.0f - lat_ratio * lat_ratio));
        const float eff_bound = bound * friction_scale;
        const float chassis_acc = std::min({eff_bound, node_cap[from], node_cap[to]});

        float b = std::min(speed_sq[to], speed_sq[from] + 2.0f * ds * chassis_acc);
        // 旋转时单轮速度比 q 周期摆动属于内部差速调速（非整车质心刹停），
        // 用轮端物理加减速上限而非保守的 kBrakeAccel 约束，避免边走边转区被死锁在 ~1 m/s。
        const float wheel_acc = std::max(eff_bound, kMaxAccel * 1.6f * friction_scale);
        for(unsigned j = 0; j < 4; j++){
            const float q0 = wheel_ratio[from][j], q1 = wheel_ratio[to][j];
            if(q1 > 0.001f){
                b = std::min(b, (q0 * q0 * speed_sq[from] + wheel_acc * ds * (q0 + q1)) / (q1 * q1));
            }
        }
        speed_sq[to] = b;
    }

    template <class Sample> bool extend(Sample geometry, int budget){
        if(length <= 0.0f){
            return false;
        }
        while(next <= count && budget-- > 0){
            node(next, geometry(next * ds));
            ++next;
        }
        if(next <= count){
            return false;
        }
        speed_sq[count] = std::min(speed_sq[count], terminal * terminal);
        // 后向刹车扫描：保证任何弯道或终点前都能在减速度预算内平顺降到目标速度
        for(int i = count - 1; i >= 0; --i){
            reachable(i + 1, i, kBrakeAccel, brake_limit);
        }
        for(int i = 0; i <= count; ++i){
            brake_sq[i] = speed_sq[i];
        }
        // 前向加速扫描：从初速出发剔除物理上加不到的速度
        speed_sq[0] = std::min(speed_sq[0], initial * initial);
        for(int i = 1; i <= count; i++){
            reachable(i - 1, i, kMaxAccel, accel_limit);
        }
        ready = true;
        return true;
    }

    template <class Sample> void build(float d, float v0, float end, Sample sample, float lat_accel = 1.6f){
        start(d, v0, end, lat_accel);
        extend(sample, kMaxSegments + 1);
    }

    float sampleTable(const float (&table)[kMaxSegments + 1], float pos) const{
        if(!ready){
            return 0.0f;
        }
        if(pos >= length){
            return std::sqrt(std::max(0.0f, table[count]));
        }
        const float f = std::max(0.0f, pos / ds);
        const int i = std::min(count - 1, int(f));
        return std::sqrt(std::max(0.0f, table[i] + (table[i + 1] - table[i]) * (f - static_cast<float>(i))));
    }

    float limit(float pos) const{
        return sampleTable(speed_sq, pos);
    }

    float brakeLimit(float pos) const{
        return sampleTable(brake_sq, pos);
    }

    float localAccelLimit(float pos) const{
        if(!ready || length <= 0.0f) return kMaxAccel;
        const int i = std::clamp(int(pos / ds + 0.5f), 0, count);
        const float lat_ratio = std::min(0.92f, node_kappa[i] * cmd_speed * cmd_speed / lat_accel_budget);
        const float friction_scale = std::sqrt(std::max(0.15f, 1.0f - lat_ratio * lat_ratio));
        return std::min(kMaxAccel * friction_scale, accel_limit[i]);
    }

    // 1 kHz 在线速度输出：前向空间窗口破除 s=0 静止死锁，后向制动前瞻抵消延迟，时间域限 Jerk/Accel 平滑
    float step(float pos, float dt){
        if(!ready || length <= 0.0f){
            cmd_speed = 0.0f;
            cmd_accel = 0.0f;
            margin = 0.0f;
            return 0.0f;
        }
        const float clamped_dt = std::clamp(dt, 0.0002f, 0.02f);
        const float s_now = std::clamp(pos, 0.0f, length);
        const float tau = std::max(0.02f, kSpeedResponseTime);

        const float s_brake = std::min(length, s_now + cmd_speed * kBrakeDelay);
        const float a_avail = localAccelLimit(s_now);
        const float s_forward = std::min(length, s_now + std::max(0.08f, cmd_speed * tau + 0.5f * a_avail * tau * tau));
        const float v_env = std::min({brakeLimit(s_now), brakeLimit(s_brake), limit(s_forward)});

        const float a_des = std::clamp((v_env - cmd_speed) / tau, -kBrakeAccel, a_avail);
        cmd_accel += std::clamp(a_des - cmd_accel, -kMaxJerk * clamped_dt, kMaxJerk * clamped_dt);

        float next_v = std::max(0.0f, cmd_speed + cmd_accel * clamped_dt);
        if(next_v > v_env){
            // 入弯或接近终点包络下降时严格贴合空间制动包络，杜绝斜坡惯性超速
            cmd_accel = std::clamp((v_env - cmd_speed) / clamped_dt, -kBrakeAccel * 1.5f, a_avail);
            next_v = v_env;
        }
        cmd_speed = next_v;
        margin = std::max(0.0f, length - s_now) + stopDistance(terminal) - stopDistance(cmd_speed);
        return cmd_speed;
    }
};
} // namespace motion
