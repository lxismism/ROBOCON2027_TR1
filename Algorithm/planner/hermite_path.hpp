/**
 * @file hermite_path.hpp
 * @author Tim (2055144074@qq.com)
 * @brief Hermite 路径：支持 2~8 个控制点（1~7 段）
 *        可用现成多项式系数或点位+方向向量建表
 *        弧长反查表 + 三次多项式解析求值，提供连续切线、解析曲率与连续正交投影
 * @version 0.3
 * @date 2026-12-30
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <algorithm>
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
        float x;        // 点坐标 (m)
        float y;
        float s;        // 从起点起算的弧长 (m)
        float tx;       // 解析单位切线
        float ty;
        float kappa;    // 解析有符号曲率 (1/m，左拐为正)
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

    bool isValid(void) const { return (seg_num_ > 0U) && (point_num_ >= 2U) && (total_length_ > 1e-4f); }

    void clear(void){
        seg_num_ = 0U;
        point_num_ = 0U;
        total_length_ = 0.0f;
        for(uint8_t i = 0U; i <= kMaxSegNum; ++i){
            point_s_[i] = 0.0f;
        }
        for(uint8_t i = 0U; i < kMaxSegNum; ++i){
            for(uint8_t k = 0U; k <= kArcLutBins; ++k){
                seg_arc_[i][k] = 0.0f;
            }
        }
    }

    float getTotalLength(void) const { return total_length_; }

    float getPointS(uint8_t i) const {
        if(i > seg_num_) return total_length_;
        return point_s_[i];
    }

    // 按弧长 s 反查参数 u 并解析计算位置、单位切线与曲率
    PathTarget sample(float s) const {
        PathTarget ret{};
        if(!isValid()) return ret;

        s = std::clamp(s, 0.0f, total_length_);
        ret.s = s;

        uint8_t seg = 0U;
        while(seg + 1U < seg_num_ && s > seg_arc_[seg][kArcLutBins]){
            ++seg;
        }

        uint8_t lo = 0U;
        uint8_t hi = kArcLutBins;
        while(lo + 1U < hi){
            const uint8_t mid = static_cast<uint8_t>((lo + hi) >> 1U);
            if(seg_arc_[seg][mid] <= s){ lo = mid; } else { hi = mid; }
        }

        const float s0 = seg_arc_[seg][lo];
        const float s1 = seg_arc_[seg][hi];
        const float frac = (s1 - s0 > 1e-7f) ? std::clamp((s - s0) / (s1 - s0), 0.0f, 1.0f) : 0.0f;
        const float u = (static_cast<float>(lo) + frac) * (1.0f / static_cast<float>(kArcLutBins));

        ret.x = evalX(seg, u);
        ret.y = evalY(seg, u);

        float dx = evalDx(seg, u);
        float dy = evalDy(seg, u);
        float speed_u = std::sqrt(dx * dx + dy * dy);
        if(speed_u <= 1e-6f){
            // 端点零切线退化保护：向段内微移取值
            const float u_safe = std::clamp(u, 1e-3f, 0.999f);
            dx = evalDx(seg, u_safe);
            dy = evalDy(seg, u_safe);
            speed_u = std::sqrt(dx * dx + dy * dy);
        }

        if(speed_u > 1e-6f){
            ret.tx = dx / speed_u;
            ret.ty = dy / speed_u;
            const float ddx = evalDdx(seg, u);
            const float ddy = evalDdy(seg, u);
            ret.kappa = (dx * ddy - dy * ddx) / (speed_u * speed_u * speed_u);
        } else {
            const float chord_x = evalX(seg, 1.0f) - evalX(seg, 0.0f);
            const float chord_y = evalY(seg, 1.0f) - evalY(seg, 0.0f);
            const float chord_n = std::sqrt(chord_x * chord_x + chord_y * chord_y);
            ret.tx = (chord_n > 1e-6f) ? (chord_x / chord_n) : 1.0f;
            ret.ty = (chord_n > 1e-6f) ? (chord_y / chord_n) : 0.0f;
            ret.kappa = 0.0f;
        }

        return ret;
    }

    // 返回 (x,y) 在路径上的连续最近点弧长（相邻折线段正交投影插值，消除 2 cm 阶梯跳变）
    float project(float x, float y) const {
        if(point_num_ == 0U) return 0.0f;
        if(point_num_ == 1U) return points_[0].s;

        float best_d2 = 1.0e18f;
        uint16_t best_i = 0U;

        for(uint16_t i = 0U; i < point_num_; ++i){
            const float dx = points_[i].x - x;
            const float dy = points_[i].y - y;
            const float d2 = dx * dx + dy * dy;
            if(d2 < best_d2){
                best_d2 = d2;
                best_i = i;
            }
        }

        float best_s = points_[best_i].s;
        const uint16_t start_seg = (best_i > 0U) ? static_cast<uint16_t>(best_i - 1U) : 0U;
        const uint16_t end_seg = (best_i + 1U < point_num_) ? best_i : static_cast<uint16_t>(point_num_ - 2U);

        for(uint16_t i = start_seg; i <= end_seg; ++i){
            const PathPoint &a = points_[i];
            const PathPoint &b = points_[i + 1U];
            const float abx = b.x - a.x;
            const float aby = b.y - a.y;
            const float ab2 = abx * abx + aby * aby;
            if(ab2 <= 1e-10f) continue;

            const float t = std::clamp(((x - a.x) * abx + (y - a.y) * aby) / ab2, 0.0f, 1.0f);
            const float px = a.x + abx * t - x;
            const float py = a.y + aby * t - y;
            const float d2 = px * px + py * py;
            if(d2 < best_d2){
                best_d2 = d2;
                best_s = a.s + (b.s - a.s) * t;
            }
        }

        return best_s;
    }

private:

    static constexpr uint8_t kArcLutBins = 64U;       // 每段弧长反查表区间数（1024 / 64 = 16 步一格）
    static constexpr uint16_t kDensePerSeg = 1024U;   // 每段密采样次数，用于积分弧长
    static constexpr float kArcStep = 0.02f;          // 投影粗定位采样间隔，单位 m
    static constexpr uint16_t kMaxPointNum = 1600U;

    struct PathPoint{
        float x;
        float y;
        float s;
    };

    float coef_[kMaxSegNum][8]{};
    float seg_arc_[kMaxSegNum][kArcLutBins + 1U]{};   // ~1.8 KB，精确映射 s -> u
    uint8_t seg_num_{};

    PathPoint points_[kMaxPointNum]{};
    uint16_t point_num_{};
    float total_length_{};
    float point_s_[kMaxSegNum + 1U]{};

    // 由两端点 a、b 和两处切线 m0、m1 算一段三次式的系数
    static void calcCoef(const Point &a, const Direction &m0,
                         const Point &b, const Direction &m1, float *coef){
        coef[0] =  2.0f * a.x + m0.x - 2.0f * b.x + m1.x;        // u³
        coef[1] = -3.0f * a.x - 2.0f * m0.x + 3.0f * b.x - m1.x; // u²
        coef[2] = m0.x;                                          // u
        coef[3] = a.x;                                           // 常数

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

    float evalDx(uint8_t seg, float u) const {
        return (3.0f * coef_[seg][0] * u + 2.0f * coef_[seg][1]) * u + coef_[seg][2];
    }

    float evalDy(uint8_t seg, float u) const {
        return (3.0f * coef_[seg][4] * u + 2.0f * coef_[seg][5]) * u + coef_[seg][6];
    }

    float evalDdx(uint8_t seg, float u) const {
        return 6.0f * coef_[seg][0] * u + 2.0f * coef_[seg][1];
    }

    float evalDdy(uint8_t seg, float u) const {
        return 6.0f * coef_[seg][4] * u + 2.0f * coef_[seg][5];
    }

    void pushPoint(float x, float y, float s){
        if(point_num_ >= kMaxPointNum) return;
        points_[point_num_].x = x;
        points_[point_num_].y = y;
        points_[point_num_].s = s;
        ++point_num_;
    }

    // 密采样建立投影点表与每段弧长反查表
    void init(void){
        point_num_ = 0U;
        total_length_ = 0.0f;

        if(seg_num_ == 0U) return;

        float last_x = evalX(0U, 0.0f);
        float last_y = evalY(0U, 0.0f);
        pushPoint(last_x, last_y, 0.0f);
        point_s_[0] = 0.0f;

        float cur_s = 0.0f;
        float last_pushed_s = 0.0f;
        constexpr uint16_t kStride = kDensePerSeg / kArcLutBins; // 16

        for(uint8_t seg = 0U; seg < seg_num_; ++seg){
            point_s_[seg] = cur_s;
            seg_arc_[seg][0] = cur_s;
            for(uint16_t i = 1U; i <= kDensePerSeg; ++i){
                const float u = static_cast<float>(i) * (1.0f / static_cast<float>(kDensePerSeg));
                const float x = evalX(seg, u);
                const float y = evalY(seg, u);

                const float dx = x - last_x;
                const float dy = y - last_y;
                cur_s += std::sqrt(dx * dx + dy * dy);
                last_x = x;
                last_y = y;

                if((i % kStride) == 0U){
                    seg_arc_[seg][i / kStride] = cur_s;
                }

                if(cur_s - last_pushed_s >= kArcStep){
                    pushPoint(x, y, cur_s);
                    last_pushed_s = cur_s;
                }
            }
        }

        const float end_x = evalX(seg_num_ - 1U, 1.0f);
        const float end_y = evalY(seg_num_ - 1U, 1.0f);
        const PathPoint &last = points_[point_num_ - 1U];
        if(last.x != end_x || last.y != end_y){
            pushPoint(end_x, end_y, cur_s);
        }

        total_length_ = cur_s;
        point_s_[seg_num_] = total_length_;
    }
};
