#pragma once

#include "motion.hpp"

namespace motion {

// 制动建立延迟、速度环响应时间与 MPC 权重参数，单位见各注释。
// TR1_STUDIO_BEGIN:speed_plan_params
TR1_PARAM float kBrakeDelay = 0.1f;            // 制动建立延迟 (s)
TR1_PARAM float kSpeedResponseTime = 0.08f;    // 速度环响应时间 (s)
TR1_PARAM float kBrakeOverrunMargin = 0.1f;    // 制动超限强制归零余量 (m)
TR1_PARAM float kEnvelopeFeedDt = 0.06f;       // 包络前馈预测时间 (s)
TR1_PARAM float kForwardFeedbackGain = 0.8f;   // 制动边界连续修正增益
TR1_PARAM float kMpcOverWeight = 6.0f;         // MPC 超速代价权重
TR1_PARAM float kMpcUnderWeight = 1.0f;        // MPC 欠速代价权重
TR1_PARAM float kMpcAccelWeight = 0.0005f;     // MPC 加速度平滑权重
TR1_PARAM float kMpcBrakeExcessWeight = 40.0f; // MPC 制动不足惩罚权重
TR1_PARAM float kMpcSpeedReward = 0.015f;      // MPC 速度激励权重
// TR1_STUDIO_END:speed_plan_params

inline float stopDistance(float v){
    return v * kBrakeDelay + v * v / (2 * kBrakeAccel);
}

inline float safeSpeed(float d){
    const float b = kBrakeAccel * kBrakeDelay;
    return std::sqrt(b * b + 2 * kBrakeAccel * std::max(0.0f, d)) - b;
}

struct Geometry {
    float tx, ty, yaw, slope, limit;
    float accel = kMaxAccel;
    float yaw_rate = 3.14159265f;
}; // yaw 为航向角(rad)，slope 为航向角对弧长的导数(rad/m)

// 航向窗口按弧长定义。角度输入用度，规划器内的角度导数用 rad/m。
struct YawWindow {
    float start, length, from_deg, delta_deg;

    float band() const{ return std::abs(delta_deg) > 135.0f ? 0.17f : 0.4f; }

    float angle(float s) const{
        if(length <= 1e-6f) return from_deg;
        float u = std::clamp((s - start) / length, 0.0f, 1.0f);
        float b = band(), d = std::min(u, 1 - u), z = d / b;
        float area = d < b ? b * z * z * z * (1 - 0.5f * z) : d - 0.5f * b;
        float progress = area / (1 - b);
        return from_deg + delta_deg * (u < 0.5f ? progress : 1 - progress);
    }

    float slope(float s) const{
        if(length <= 1e-6f) return 0;
        float u = (s - start) / length;
        float z = std::clamp(std::min(u, 1 - u) / band(), 0.0f, 1.0f);
        return z * z * (3 - 2 * z) * delta_deg * kDegToRad / (length * (1 - band()));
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
        float peak = std::abs(delta_deg) * kDegToRad / (length * (1 - b));
        float first = peak * hi * hi * (3 - 2 * hi);
        if(first < 1e-6f) return;
        g.limit = std::min(g.limit, rate / first);
        // |ψ''| v² + |ψ'| |a| ≤ α。匀转段可把全部余量用于平移加减速。
        float z = std::clamp(0.5f, lo, hi);
        float second = peak * 6 * z * (1 - z) / edge;
        float budget = second > 0 ? 0.5f * accel : accel;
        g.accel = std::min(g.accel, budget / first);
        if(second > 0){
            g.limit = std::min(g.limit, std::sqrt((accel - first * g.accel) / second));
        }
    }
};

// 先把沿轨分量压到制动上限内；合速度超总限速时优先保留横向纠偏，只削减沿轨分量。
inline float limitTranslation(float &vx, float &vy, float tx, float ty, float limit){
    float along = vx * tx + vy * ty;
    float lat = -vx * ty + vy * tx;
    if(along > limit){
        along = limit;
    }
    const float speed_sq = along * along + lat * lat;
    if(speed_sq > kMaxChassisSpeed * kMaxChassisSpeed){
        lat = std::clamp(lat, -kMaxChassisSpeed, kMaxChassisSpeed);
        const float max_along = std::sqrt(std::max(0.0f, kMaxChassisSpeed * kMaxChassisSpeed - lat * lat));
        along = std::clamp(along, -max_along, max_along);
    }
    vx = along * tx - lat * ty;
    vy = along * ty + lat * tx;
    return std::clamp(along, 0.0f, limit);
}

inline float limitYawRate(float requested, float previous, float dt, float max_rate, float max_accel){
    float step = max_accel * dt;
    return std::clamp(std::clamp(requested, -max_rate, max_rate), previous - step, previous + step);
}

struct Plan {
    static constexpr int kMaxSegments = 256;
    float speed_sq[kMaxSegments + 1]{}, accel_limit[kMaxSegments + 1]{};
    float wheel_ratio[kMaxSegments + 1][4]{};
    float length{}, ds{}, terminal{}, initial{}, margin{}, last_accel{};
    int count{}, next{};
    float previous_angle[4]{}, previous_slope[4]{}, previous_ratio[4]{};
    bool ready{}, fallback{};

    void start(float distance, float v0, float end){
        length = distance;
        initial = std::clamp(v0, 0.0f, kMaxChassisSpeed);
        terminal = std::clamp(end, 0.0f, 0.1f);
        count = std::clamp(int(std::ceil(length / 0.05f)), 2, kMaxSegments);
        ds = length / count;
        next = 0;
        ready = false;
        last_accel = 0;
        fallback = false;
    }

    void node(int i, Geometry g){
        float c = std::cos(g.yaw), s = std::sin(g.yaw);
        float tx = c * g.tx + s * g.ty, ty = -s * g.tx + c * g.ty;
        float limit = std::min(kMaxChassisSpeed, g.limit);
        if(std::abs(g.slope) > 0.001f){
            limit = std::min(limit, g.yaw_rate / std::abs(g.slope));
        }
        float max_ratio = 1, steer_accel_limit = g.accel;
        for(int j = 0; j < 4; j++){
            float u = tx - kWheelY[j] * g.slope, v = ty + kWheelX[j] * g.slope;
            float q = std::sqrt(u * u + v * v);
            max_ratio = std::max(max_ratio, q);
            float angle = std::atan2(v, u);
            float slope = 0;
            if(i && q > 0.04f && previous_ratio[j] > 0.04f){
                slope = std::remainder(angle - previous_angle[j], 3.14159265f) / ds;
                if(std::abs(slope) > 0.001f){
                    limit = std::min(limit, kMaxSteerRate / std::abs(slope));
                }
                float angle_second = std::abs(slope - previous_slope[j]) / ds;
                if(i > 1 && angle_second > 0.001f){
                    // 舵向角加速度分给路径几何变化和底盘加减速两部分。
                    limit = std::min(limit, std::sqrt(0.75f * kMaxSteerAccel / angle_second));
                    if(std::abs(slope) > 0.001f){
                        steer_accel_limit = std::min(steer_accel_limit, 0.25f * kMaxSteerAccel / std::abs(slope));
                    }
                }
            }
            wheel_ratio[i][j] = q;
            previous_angle[j] = angle;
            previous_slope[j] = slope;
            previous_ratio[j] = q;
        }
        limit = std::min(limit, kMaxWheelSpeed / max_ratio);
        accel_limit[i] = steer_accel_limit;
        speed_sq[i] = limit * limit;
    }

    // 按单轮行程积分。两端轮速比取平均值，再乘底盘走过的弧长。
    void reachable(int from, int to, float bound){
        float b =
            std::min(speed_sq[to], speed_sq[from] + 2 * ds * std::min({bound, accel_limit[from], accel_limit[to]}));
        for(unsigned j = 0; j < 4; j++){
            float q0 = wheel_ratio[from][j], q1 = wheel_ratio[to][j];
            if(q1 > 0.001f){
                b = std::min(b, (q0 * q0 * speed_sq[from] + bound * ds * (q0 + q1)) / (q1 * q1));
            }
        }
        speed_sq[to] = b;
    }

    template <class Sample> bool extend(Sample geometry, int budget){
        if(length <= 0){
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
        // 从终点往前推，保证能减到下一节点的速度。
        for(int i = count - 1; i >= 0; --i){
            reachable(i + 1, i, kBrakeAccel);
        }
        // 再从起点往后推，剔除实际加速达不到的速度。
        speed_sq[0] = std::min(speed_sq[0], initial * initial);
        for(int i = 1; i <= count; i++){
            reachable(i - 1, i, kMaxAccel);
        }
        ready = true;
        return true;
    }

    template <class Sample> void build(float d, float v0, float end, Sample sample){
        start(d, v0, end);
        extend(sample, kMaxSegments + 1);
    }

    float limit(float pos) const{
        if(!ready){
            return 0;
        }
        if(pos >= length){
            return std::sqrt(speed_sq[count]);
        }
        float f = std::max(0.0f, pos / ds);
        int i = std::min(count - 1, int(f));
        return std::sqrt(std::max(0.0f, speed_sq[i] + (speed_sq[i + 1] - speed_sq[i]) * (f - i)));
    }

    float ceiling(float pos) const{
        return std::min(limit(pos), safeSpeed(length - pos + stopDistance(terminal)));
    }

    float forwardLimit(float pos, float speed, float uncertainty = 0.0f) const{
        float d = std::max(0.0f, length - pos) + stopDistance(terminal);
        float v = std::max(0.0f, speed);
        if(stopDistance(v) > d + kBrakeOverrunMargin || d <= 0){
            return 0;
        }
        float safe = safeSpeed(d);
        // 接近制动边界时连续修正速度，避免反复切换巡航和停车。
        float desired = std::max(0.0f, safe - uncertainty);
        float feed = kBrakeAccel * desired / (safe + kBrakeAccel * kBrakeDelay);
        float bound = std::clamp(desired + kForwardFeedbackGain * (desired - v) - feed * kSpeedResponseTime, 0.0f, safe);
        return std::min(bound,
                        limit(pos + std::max(0.015f, v * kSpeedResponseTime + 0.5f * kMaxAccel * kSpeedResponseTime *
                                                                                 kSpeedResponseTime)));
    }

    // 每 20 ms 枚举 11 个首步加速度，后续按速度表推演，共预测 16 步。
    float control(float pos, float speed, float uncertainty){
        constexpr float dt = 0.02f;
        float v0 = std::max(0.0f, speed);
        float left = std::max(0.0f, length - pos);
        margin = left + stopDistance(terminal) - stopDistance(v0 + uncertainty);
        float upper = forwardLimit(pos, v0, uncertainty);
        if(!ready || left <= 0 || upper <= 0){
            last_accel = -kBrakeAccel;
            return 0;
        }
        float best_cost = 1e20f, best_accel = 0;
        fallback = true;
        for(int j = -5; j <= 5; ++j){
            float a = std::clamp(last_accel + j * 0.2f * kMaxJerk * dt, -kBrakeAccel, kMaxAccel);
            float first_accel = a, v = v0, p = pos, cost = 0;
            for(int k = 0; k < 16; k++){
                float goal = ceiling(p + std::max(0.01f, v * dt));
                if(k){
                    float next = ceiling(p + std::max(0.01f, v * dt) + v * kEnvelopeFeedDt);
                    float feed = std::min(0.0f, (next - goal) / kEnvelopeFeedDt);
                    float desired = std::clamp(feed + (goal - v) / kSpeedResponseTime, -kBrakeAccel, kMaxAccel);
                    a += std::clamp(desired - a, -kMaxJerk * dt, kMaxJerk * dt);
                }
                float next_speed = std::max(0.0f, v + a * dt);
                p += (next_speed + v) * 0.5f * dt;
                v = next_speed;
                float err = v - goal;
                float brake_excess = std::max(0.0f, stopDistance(v) - stopDistance(terminal) - (length - p));
                cost += (err > 0 ? kMpcOverWeight : kMpcUnderWeight) * err * err + kMpcAccelWeight * a * a +
                        kMpcBrakeExcessWeight * brake_excess * brake_excess - kMpcSpeedReward * v;
            }
            if(cost < best_cost){
                best_cost = cost;
                best_accel = first_accel;
                fallback = false;
            }
        }
        // 速度表只给上限。提前制动时不允许再被巡航目标拉高。
        const float command = std::clamp(v0 + best_accel * kSpeedResponseTime, 0.0f, upper);
        // 限幅可能改变首步，下一拍从本层实际输出对应的加速度开始。
        last_accel = std::clamp((command - v0) / kSpeedResponseTime, -kBrakeAccel, kMaxAccel);
        return command;
    }
};
} // namespace motion
