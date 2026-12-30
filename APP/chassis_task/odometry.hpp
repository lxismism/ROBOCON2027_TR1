#pragma once

#include "motion.hpp"
#include <cstdint>

namespace motion {

// 纯雷达位置-速度 KF 参数。
// TR1_STUDIO_BEGIN:kf_params
TR1_PARAM float kInitPosVar = 0.0001f;         // 初始位置方差 (m²)
TR1_PARAM float kInitVelVar = 0.25f;           // 初始速度方差 (m²/s²)
TR1_PARAM float kProcessNoiseQ = 0.8f;         // 过程噪声谱密度 q (m²/s³)
TR1_PARAM float kRadarVar = 0.000064f;         // 雷达位置观测方差 (m²)
TR1_PARAM float kRadarNisGate = 36.0f;         // 雷达新息拒收门限
// TR1_STUDIO_END:kf_params

// 世界系 X、Y 分轴估计。p、v 为位置和速度，pp、pv、vv 为协方差，q 的单位为 m²/s³。
struct Axis {
    float p{}, v{}, pp{}, pv{}, vv{};

    void reset(float pos, float vel){
        p = pos;
        v = vel;
        pp = kInitPosVar;
        pv = 0.0f;
        vv = kInitVelVar;
    }

    void predict(float t, float q){
        p += v * t;
        pp += t * (2.0f * pv + t * (vv + q * t / 3.0f));
        pv += t * (vv + q * t * 0.5f);
        vv += q * t;
    }

    // Joseph 形式更新位置观测协方差，保证数值正定。
    void position(float obs, float noise){
        const float s = pp + noise;
        const float kp = pp / s;
        const float kv = pv / s;
        const float err = obs - p;
        p += kp * err;
        v += kv * err;
        const float next_pp = std::max(1e-10f, pp - 2.0f * kp * pp + kp * kp * s);
        const float next_pv = kp * kv * s - kp * pv - kv * pp;
        const float next_vv = std::max(1e-9f, vv - 2.0f * kv * pv + kv * kv * s);
        pp = next_pp;
        pv = next_pv;
        vv = next_vv;
    }
};

struct Estimator {
    static constexpr uint32_t kRadarTimeoutMs = 200; // 静止时定位约 20 Hz，按最后一次接受的定位计时
    Axis east, north;
    uint32_t last{}, accepted{}, stamp{};
    bool ready{}, seen{};
    float radar_nis{};

    bool healthy(uint32_t now) const{ return ready && now - accepted <= kRadarTimeoutMs; }

    void predict(uint32_t now){
        if(!ready){
            return;
        }
        const uint32_t ms = now - last;
        last = now;
        if(ms > 50U || now - accepted > kRadarTimeoutMs){
            ready = false;
            return;
        }
        const float t = static_cast<float>(ms) * 0.001f;
        east.predict(t, kProcessNoiseQ);
        north.predict(t, kProcessNoiseQ);
    }

    void radar(uint32_t now, uint32_t ts, float px, float py, float vx = 0.0f, float vy = 0.0f){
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
            return;
        }
        const float dx = px - east.p;
        const float dy = py - north.p;
        radar_nis = dx * dx / (east.pp + kRadarVar) + dy * dy / (north.pp + kRadarVar);
        if(radar_nis > kRadarNisGate){
            return;
        }
        accepted = now;
        east.position(px, kRadarVar);
        north.position(py, kRadarVar);
    }
};

} // namespace motion
