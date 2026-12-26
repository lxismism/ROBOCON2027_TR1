#pragma once

#include "motion.hpp"
#include <cstdint>

namespace motion {

// 自适应 KF 与滑移检测参数。
// TR1_STUDIO_BEGIN:kf_params
TR1_PARAM float kInitPosVar = 0.0001f;          // 初始位置方差 (m²)
TR1_PARAM float kInitVelVar = 0.25f;            // 初始速度方差 (m²/s²)
TR1_PARAM float kProcessNoiseQ = 0.6f;          // 过程噪声谱密度 q (m²/s³)
TR1_PARAM float kRadarVar = 0.000064f;          // 雷达位置观测方差 (m²)
TR1_PARAM float kRadarNisGate = 36.0f;          // 雷达新息拒收门限
TR1_PARAM float kWheelBaseVar = 0.01f;          // 轮速基础观测方差 (m²/s²)
TR1_PARAM float kWheelNisRef = 9.21f;           // 轮速新息参考门限
TR1_PARAM float kResidualRefSq = 0.04f;         // 单轮残差平方参考值 (m²/s²)
TR1_PARAM float kSlipMismatchRefSq = 0.09f;     // 位移一致性偏差平方参考值 (m²/s²)
TR1_PARAM float kMaxInflation = 400.0f;         // 轮速方差最大放大倍数
TR1_PARAM float kInflationDecay = 0.93f;        // 轮速可信度恢复衰减系数
TR1_PARAM float kWheelResidualHuber = 0.12f;    // 单轮加权最小二乘降权门槛 (m/s)
// TR1_STUDIO_END:kf_params

// 世界系 X、Y 分轴估计。p、v 为位置和速度，pp、pv、vv 为协方差，q 的单位为 m²/s³。
struct Axis {
    float p{}, v{}, pp{}, pv{}, vv{};

    void reset(float pos, float vel){
        p = pos;
        v = vel;
        pp = kInitPosVar;
        pv = 0;
        vv = kInitVelVar;
    }

    void predict(float t, float q){
        p += v * t;
        pp += t * (2 * pv + t * (vv + q * t / 3));
        pv += t * (vv + q * t * 0.5f);
        vv += q * t;
    }

    // Joseph 形式更新协方差，每次只融合一个位置或速度观测。
    void update(float obs, float noise, bool velocity){
        float a = velocity ? pv : pp, b = velocity ? vv : pv;
        float s = (velocity ? vv : pp) + noise;
        float kp = a / s, kv = b / s, err = obs - (velocity ? v : p);
        p += kp * err;
        v += kv * err;
        pp = std::max(1e-10f, pp - 2 * kp * a + kp * kp * s);
        pv += kp * kv * s - kp * b - kv * a;
        vv = std::max(1e-9f, vv - 2 * kv * b + kv * kv * s);
    }

    void speed(float z, float r){ update(z, r, true); }

    void position(float z, float r){ update(z, r, false); }
};

struct Estimator {
    static constexpr uint32_t kRadarTimeoutMs = 200; // 静止时定位约 20 Hz，按最后一次接受的定位计时
    Axis east, north;
    uint32_t last{}, accepted{}, stamp{};
    bool ready{}, seen{};
    float inflation{1}, nis{}, radar_nis{};
    // 四轮同时打滑时，比较定位位移和轮速均值。这里只调整轮速权重，不重复融合定位。
    uint32_t anchor_ms{}, wheel_samples{};
    float anchor_x{}, anchor_y{}, sum_x{}, sum_y{}, bias_scale{1};

    void anchor(uint32_t ms, float x, float y){
        anchor_ms = ms;
        anchor_x = x;
        anchor_y = y;
        wheel_samples = 0;
        sum_x = sum_y = 0;
    }

    bool healthy(uint32_t now) const{ return ready && now - accepted <= kRadarTimeoutMs; }

    void predict(uint32_t now){
        if(!ready){
            return;
        }
        uint32_t ms = now - last;
        last = now;
        if(ms > 50 || now - accepted > kRadarTimeoutMs){
            ready = false;
            return;
        }
        float t = ms * 0.001f;
        east.predict(t, kProcessNoiseQ);
        north.predict(t, kProcessNoiseQ);
    }

    void radar(uint32_t now, uint32_t ts, float px, float py, float vx, float vy){
        if(!std::isfinite(px) || !std::isfinite(py)){
            return;
        }
        if(seen && (ts == stamp || (int32_t(ts - stamp) < 0 && ready))){
            return;
        }
        seen = true;
        stamp = ts;
        if(!ready){
            east.reset(px, vx);
            north.reset(py, vy);
            last = accepted = now;
            ready = true;
            inflation = bias_scale = 1;
            anchor(now, px, py);
            return;
        }
        float dx = px - east.p, dy = py - north.p;
        radar_nis = dx * dx / (east.pp + kRadarVar) + dy * dy / (north.pp + kRadarVar);
        if(radar_nis > kRadarNisGate){
            return;
        }
        if(now - anchor_ms >= 50){
            if(wheel_samples >= 6 && now - anchor_ms <= 70){
                float inv = 1000.0f / (now - anchor_ms);
                float ex = (px - anchor_x) * inv - sum_x / wheel_samples;
                float ey = (py - anchor_y) * inv - sum_y / wheel_samples;
                float mismatch = (ex * ex + ey * ey) / kSlipMismatchRefSq;
                bias_scale = std::clamp(mismatch * mismatch * 4.0f, 1.0f, kMaxInflation);
            } else {
                bias_scale = 1;
            }
            anchor(now, px, py);
        }
        accepted = now;
        east.position(px, kRadarVar);
        north.position(py, kRadarVar);
    }

    void wheels(float vx, float vy, float residual){
        if(!ready){
            return;
        }
        sum_x += vx;
        sum_y += vy;
        ++wheel_samples;
        const float r = kWheelBaseVar;
        float dx = vx - east.v, dy = vy - north.v;
        nis = dx * dx / (east.vv + r) + dy * dy / (north.vv + r);
        // 连续打滑时多帧轮速会一起偏，异常后逐批恢复轮速权重。
        float severity = std::max(nis / kWheelNisRef, residual * residual / kResidualRefSq);
        float scale = std::max(bias_scale, severity * severity);
        inflation = std::min(kMaxInflation, std::max(scale, 1 + kInflationDecay * (inflation - 1)));
        east.speed(vx, r * inflation);
        north.speed(vy, r * inflation);
    }
};

struct Observation {
    float vx, vy, omega, residual;
    bool valid;
};

// 第一遍求车速，第二遍降低残差较大轮子的权重。
inline Observation solve(const float (&ux)[4], const float (&uy)[4], unsigned mask){
    float w[4]{};
    for(int i = 0; i < 4; i++){
        w[i] = (mask >> i) & 1;
    }
    Observation out{};
    for(int pass = 0; pass < 2; pass++){
        float n = 0, cx = 0, cy = 0, vx = 0, vy = 0;
        for(int i = 0; i < 4; i++){
            n += w[i];
            cx += kWheelX[i] * w[i];
            cy += kWheelY[i] * w[i];
            vx += ux[i] * w[i];
            vy += uy[i] * w[i];
        }
        if(n < 0.001f){
            return {};
        }
        cx /= n;
        cy /= n;
        vx /= n;
        vy /= n;
        float num = 0, den = 0;
        for(int i = 0; i < 4; i++){
            float dx = kWheelX[i] - cx, dy = kWheelY[i] - cy;
            num += w[i] * (dx * uy[i] - dy * ux[i]);
            den += w[i] * (dx * dx + dy * dy);
        }
        if(den < 0.0001f){
            return {};
        }
        float om = num / den;
        out = {vx + om * cy, vy - om * cx, om, 0, true};
        for(int i = 0; i < 4; i++){
            if(w[i] > 0){
                float dx = ux[i] - out.vx + om * kWheelY[i], dy = uy[i] - out.vy - om * kWheelX[i];
                float err = std::sqrt(dx * dx + dy * dy);
                out.residual = std::max(out.residual, err);
                w[i] = kWheelResidualHuber / std::max(kWheelResidualHuber, err);
            }
        }
    }
    return out;
}
} // namespace motion
