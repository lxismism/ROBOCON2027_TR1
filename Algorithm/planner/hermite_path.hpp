/**
 * @file hermite_path.hpp
 * @author Tim (2055144074@qq.com)
 * @brief Hermite 路径：支持 2~8 个控制点（1~7 段）
 *        可用现成多项式系数或点位+方向向量建表，也可以写死点位
 *        密采样 + 等弧长重采样后，提供按弧长取点与最近点投影
 * @version 0.2
 * @date 2026-11-30
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <cmath>
#include <stdint.h>

class HermitePath{
public:

    static constexpr uint8_t kMaxSegNum = 7U;        // 最多 8 个点，即 7 段

    struct Point{
        float x;
        float y;
    };

    struct Direction{
        float x;
        float y;
    };

    struct PathTarget{
        float x;        // 点坐标
        float y;
        float s;        // 从起点起算的弧长
        float tx;       // 该处的单位切线
        float ty;
    };

    // 用现成的多项式系数建表：coef[i] = {ax3, ax2, ax1, ax0, ay3, ay2, ay1, ay0}
    void setCoef(const float (&coef)[kMaxSegNum][8], uint8_t seg_num){
        if(seg_num == 0U || seg_num > kMaxSegNum){
            clear();
            return;
        }

        seg_num_ = seg_num;
        for(uint8_t i = 0U; i < seg_num_; ++i){
            for(uint8_t j = 0U; j < 8U; ++j){
                coef_[i][j] = coef[i][j];
            }
        }

        init();
    }

    // 用点位和方向向量算系数再建表：point_num 取 2~8，directions 是每个点处的切线向量
    void setPath(const Point *points, const Direction *directions, uint8_t point_num){
        if(points == nullptr || directions == nullptr ||
           point_num < 2U || point_num > (kMaxSegNum + 1U)){
            clear();
            return;
        }

        seg_num_ = point_num - 1U;
        for(uint8_t i = 0U; i < seg_num_; ++i){
            calcCoef(points[i], directions[i], points[i + 1U], directions[i + 1U], coef_[i]);
        }

        init();
    }

    bool isValid(void) const { return (seg_num_ > 0U) && (point_num_ >= 2U); }

    void clear(void){
        seg_num_ = 0U;
        point_num_ = 0U;
        total_length_ = 0.0f;
        for(uint8_t i = 0U; i <= kMaxSegNum; ++i){
            point_s_[i] = 0.0f;
        }
    }

    float getTotalLength(void) const { return total_length_; }

    float getPointS(uint8_t i) const {
        if(i > seg_num_) return total_length_;
        return point_s_[i];
    }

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

    static constexpr uint16_t kDensePerSeg = 1000U;   // 每段密采样次数，只用于算弧长
    static constexpr float kArcStep = 0.02f;          // 等弧长重采样间隔，单位 m
    static constexpr uint16_t kMaxPointNum = 1600U;

    struct PathPoint{
        float x;
        float y;
        float s;
    };

    float coef_[kMaxSegNum][8]{};
    uint8_t seg_num_{};

    PathPoint points_[kMaxPointNum]{};
    uint16_t point_num_{};
    float total_length_{};
    float point_s_[kMaxSegNum + 1U]{};
    

    // 由两端点 a、b 和两处切线 m0、m1 算一段三次式的系数
    static void calcCoef(const Point &a, const Direction &m0,
                         const Point &b, const Direction &m1, float *coef){
        coef[0] =  2.0f * a.x + m0.x - 2.0f * b.x + m1.x;      // u³
        coef[1] = -3.0f * a.x - 2.0f * m0.x + 3.0f * b.x - m1.x; // u²
        coef[2] = m0.x;                                        // u
        coef[3] = a.x;                                         // 常数

        coef[4] =  2.0f * a.y + m0.y - 2.0f * b.y + m1.y;
        coef[5] = -3.0f * a.y - 2.0f * m0.y + 3.0f * b.y - m1.y;
        coef[6] = m0.y;
        coef[7] = a.y;
    }

    float evalX(uint8_t seg, float u) const {
        return ((coef_[seg][0] * u + coef_[seg][1]) * u + coef_[seg][2]) * u + coef_[seg][3];
    }

    float evalY(uint8_t seg, float u) const {
        return ((coef_[seg][4] * u + coef_[seg][5]) * u + coef_[seg][6]) * u + coef_[seg][7];
    }

    void pushPoint(float x, float y, float s){
        if(point_num_ >= kMaxPointNum) return;
        points_[point_num_].x = x;
        points_[point_num_].y = y;
        points_[point_num_].s = s;
        ++point_num_;
    }

    // 密采样 + 等弧长重采样，建立路径点表
    void init(void){
        point_num_ = 0U;
        total_length_ = 0.0f;

        if(seg_num_ == 0U) return;

        float last_x = evalX(0U, 0.0f);
        float last_y = evalY(0U, 0.0f);
        pushPoint(last_x, last_y, 0.0f);
        point_s_[0] = 0.0f;

        float since_last = 0.0f;

        for(uint8_t seg = 0U; seg < seg_num_; ++seg){
            point_s_[seg] = points_[point_num_ - 1U].s + since_last;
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
        const float end_x = evalX(seg_num_ - 1U, 1.0f);
        const float end_y = evalY(seg_num_ - 1U, 1.0f);
        const PathPoint &last = points_[point_num_ - 1U];
        if(last.x != end_x || last.y != end_y){
            const float dx = end_x - last.x;
            const float dy = end_y - last.y;
            pushPoint(end_x, end_y, last.s + std::sqrt(dx * dx + dy * dy));
        }

        total_length_ = points_[point_num_ - 1U].s;
        point_s_[seg_num_] = total_length_;
    }
};