/**
 * @file hermite_path.hpp
 * @author Tim (2055144074@qq.com)
 * @brief 硬编码的 Hermite 路径：密采样 + 等弧长重采样，提供按弧长取点与最近点投影
 * @version 0.1
 * @date 2026-11-26
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <cmath>
#include <stdint.h>

class HermitePath{
public:

    struct PathTarget{
        float x;        // 点坐标
        float y;
        float s;        // 从起点起算的弧长
        float tx;       // 该处的单位切线
        float ty;
    };

    // 密采样 + 等弧长重采样，建立路径点表
    void init(void){
        point_num_ = 0U;
        total_length_ = 0.0f;

        float last_x = evalX(0U, 0.0f);
        float last_y = evalY(0U, 0.0f);
        pushPoint(last_x, last_y, 0.0f);

        float since_last = 0.0f;

        for(uint8_t seg = 0U; seg < kSegNum; ++seg){
            for(uint16_t i = 1U; i <= kDensePerSeg; ++i){
                const float u = static_cast<float>(i) / static_cast<float>(kDensePerSeg);
                const float x = evalX(seg, u);
                const float y = evalY(seg, u);

                const float dx = x - last_x;
                const float dy = y - last_y;
                since_last += std::sqrt(dx * dx + dy * dy);
                last_x = x;
                last_y = y;

                if(since_last >= kArcStep){
                    pushPoint(x, y, points_[point_num_ - 1U].s + since_last);
                    since_last = 0.0f;
                }
            }
        }

        // 收尾：保证终点一定在表里
        const float end_x = evalX(kSegNum - 1U, 1.0f);
        const float end_y = evalY(kSegNum - 1U, 1.0f);
        const PathPoint &last = points_[point_num_ - 1U];
        if(last.x != end_x || last.y != end_y){
            const float dx = end_x - last.x;
            const float dy = end_y - last.y;
            pushPoint(end_x, end_y, last.s + std::sqrt(dx * dx + dy * dy));
        }

        total_length_ = points_[point_num_ - 1U].s;
    }

    float getTotalLength(void) const { return total_length_; }

    // 按弧长 s 取点（含切线），s 会被截断到 [0, total_length_]
    PathTarget sample(float s) const {
        PathTarget ret{};
        if(point_num_ < 2U) return ret;

        if(s < 0.0f) s = 0.0f;
        if(s > total_length_) s = total_length_;

        uint16_t lo = 0U;
        uint16_t hi = point_num_ - 1U;
        while(lo + 1U < hi){
            const uint16_t mid = static_cast<uint16_t>((lo + hi) >> 1U);
            if(points_[mid].s <= s){ lo = mid; } else { hi = mid; }
        }

        const PathPoint &a = points_[lo];
        const PathPoint &b = points_[lo + 1U];
        const float ds = b.s - a.s;
        const float frac = (ds > 1e-6f) ? ((s - a.s) / ds) : 0.0f;

        ret.x = a.x + (b.x - a.x) * frac;
        ret.y = a.y + (b.y - a.y) * frac;
        ret.s = s;

        const float dx = b.x - a.x;
        const float dy = b.y - a.y;
        const float n = std::sqrt(dx * dx + dy * dy);
        if(n > 1e-6f){
            ret.tx = dx / n;
            ret.ty = dy / n;
        }

        return ret;
    }

    // 返回 (x,y) 在路径上最近点的弧长
    float project(float x, float y) const {
        if(point_num_ == 0U) return 0.0f;

        float best_d2 = 1.0e18f;
        float best_s = 0.0f;

        for(uint16_t i = 0U; i < point_num_; ++i){
            const float dx = points_[i].x - x;
            const float dy = points_[i].y - y;
            const float d2 = dx * dx + dy * dy;
            if(d2 < best_d2){
                best_d2 = d2;
                best_s = points_[i].s;
            }
        }

        return best_s;
    }

private:

    static constexpr uint8_t kSegNum = 5U;
    static constexpr uint16_t kDensePerSeg = 1000U;   // 每段密采样次数，只用于算弧长
    static constexpr float kArcStep = 0.02f;          // 等弧长重采样间隔，单位 m
    static constexpr uint16_t kMaxPointNum = 1600U;

    struct PathPoint{
        float x;
        float y;
        float s;
    };

            // 每段系数：{ax3, ax2, ax1, ax0, ay3, ay2, ay1, ay0}
    static constexpr float kCoef[kSegNum][8] = {
        {  1.6f, -2.4f,  -1.0f,   0.0f,   0.0f,   0.0f, 0.0f, 0.0f},   // P0 -> P1
        { -1.0f,  2.0f,  -1.0f,  -1.8f,  -1.6f,   2.9f, 0.0f, 0.0f},   // P1 -> P2
        { -2.2f,  3.8f,   0.0f,  -1.8f,   0.4f,  -0.6f, 1.0f, 1.3f},   // P2 -> P3
        {  1.0f, -2.0f,   1.0f,  -0.2f,  -0.4f,   0.6f, 1.0f, 2.1f},   // P3 -> P4
        {  2.2f, -3.8f,   0.0f,  -0.2f,  -0.4f,   0.1f, 1.0f, 3.3f},   // P4 -> P5
    };

    PathPoint points_[kMaxPointNum]{};
    uint16_t point_num_{};
    float total_length_{};

    static float evalX(uint8_t seg, float u){
        return ((kCoef[seg][0] * u + kCoef[seg][1]) * u + kCoef[seg][2]) * u + kCoef[seg][3];
    }

    static float evalY(uint8_t seg, float u){
        return ((kCoef[seg][4] * u + kCoef[seg][5]) * u + kCoef[seg][6]) * u + kCoef[seg][7];
    }

    void pushPoint(float x, float y, float s){
        if(point_num_ >= kMaxPointNum) return;
        points_[point_num_].x = x;
        points_[point_num_].y = y;
        points_[point_num_].s = s;
        ++point_num_;
    }
};