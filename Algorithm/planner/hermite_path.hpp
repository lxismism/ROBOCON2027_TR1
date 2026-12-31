/**
 * @file hermite_path.hpp
 * @author Tim (2055144074@qq.com)
 * @brief 保形 G² 五次 Hermite 路径：支持 2~8 个控制点（1~7 段）
 *        保留原切向方向与模长及切向二阶导，内部节点法向二阶导均值平滑以实现曲率连续，
 *        同时兼容旧 8 系数三次 setCoef，提供弧长反查表、解析曲率与局部窗口连续正交投影
 * @version 0.4
 * @date 2026-12-31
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

    // 兼容旧 8 系数三次多项式建表：coef[i] = {ax3, ax2, ax1, ax0, ay3, ay2, ay1, ay0}
    void setCoef(const float (&coef)[kMaxSegNum][8], uint8_t seg_num){
        if(seg_num == 0U || seg_num > kMaxSegNum){
            clear();
            return;
        }

        seg_num_ = seg_num;
        for(uint8_t i = 0U; i < seg_num_; ++i){
            coef_[i][0] = 0.0f;
            coef_[i][1] = 0.0f;
            coef_[i][2] = coef[i][0];
            coef_[i][3] = coef[i][1];
            coef_[i][4] = coef[i][2];
            coef_[i][5] = coef[i][3];

            coef_[i][6] = 0.0f;
            coef_[i][7] = 0.0f;
            coef_[i][8] = coef[i][4];
            coef_[i][9] = coef[i][5];
            coef_[i][10] = coef[i][6];
            coef_[i][11] = coef[i][7];
        }

        init();
    }

    // 用点位和方向向量构造保形 G² 五次 Hermite 路径：point_num 取 2~8
    void setPath(const Point *points, const Direction *directions, uint8_t point_num){
        if(points == nullptr || directions == nullptr ||
           point_num < 2U || point_num > (kMaxSegNum + 1U)){
            clear();
            return;
        }

        seg_num_ = point_num - 1U;
        Point a0[kMaxSegNum]{};
        Point a1[kMaxSegNum]{};
        for(uint8_t i = 0U; i < seg_num_; ++i){
            const Point &p0 = points[i];
            const Direction &t0 = directions[i];
            const Point &p1 = points[i + 1U];
            const Direction &t1 = directions[i + 1U];
            a0[i] = {
                6.0f * (p1.x - p0.x) - 4.0f * t0.x - 2.0f * t1.x,
                6.0f * (p1.y - p0.y) - 4.0f * t0.y - 2.0f * t1.y
            };
            a1[i] = {
                -6.0f * (p1.x - p0.x) + 2.0f * t0.x + 4.0f * t1.x,
                -6.0f * (p1.y - p0.y) + 2.0f * t0.y + 4.0f * t1.y
            };
        }

        // 内部节点保留各自切向二阶导以保形，仅抹平法向二阶导实现严格 G² 曲率连续
        for(uint8_t i = 1U; i < seg_num_; ++i){
            const Direction &ti = directions[i];
            const float norm = std::sqrt(ti.x * ti.x + ti.y * ti.y);
            if(norm <= 1e-6f) continue;

            const float ux = ti.x / norm;
            const float uy = ti.y / norm;
            const float nx = -uy;
            const float ny = ux;
            const float n_left = a1[i - 1U].x * nx + a1[i - 1U].y * ny;
            const float n_right = a0[i].x * nx + a0[i].y * ny;
            const float n_avg = 0.5f * (n_left + n_right);
            const float t_left = a1[i - 1U].x * ux + a1[i - 1U].y * uy;
            const float t_right = a0[i].x * ux + a0[i].y * uy;

            a1[i - 1U] = {t_left * ux + n_avg * nx, t_left * uy + n_avg * ny};
            a0[i] = {t_right * ux + n_avg * nx, t_right * uy + n_avg * ny};
        }

        for(uint8_t i = 0U; i < seg_num_; ++i){
            calcQuinticCoef(points[i], directions[i], a0[i],
                            points[i + 1U], directions[i + 1U], a1[i], coef_[i]);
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

        float u_eval = u;
        float dx = evalDx(seg, u_eval);
        float dy = evalDy(seg, u_eval);
        float speed_u = std::sqrt(dx * dx + dy * dy);
        if(speed_u <= 1e-6f){
            // 端点零切线退化保护：一二阶导统一向段内微移取值
            u_eval = std::clamp(u, 1e-3f, 0.999f);
            dx = evalDx(seg, u_eval);
            dy = evalDy(seg, u_eval);
            speed_u = std::sqrt(dx * dx + dy * dy);
        }

        if(speed_u > 1e-6f){
            ret.tx = dx / speed_u;
            ret.ty = dy / speed_u;
            const float ddx = evalDdx(seg, u_eval);
            const float ddy = evalDdy(seg, u_eval);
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

    // 全局连续正交投影（保留给离线/无先验进度场景）
    float project(float x, float y) const {
        if(point_num_ == 0U) return 0.0f;
        if(point_num_ == 1U) return points_[0].s;
        return projectRange(x, y, 0U, static_cast<uint16_t>(point_num_ - 1U), 0.0f, total_length_);
    }

    // 围绕 hint_s 的局部窗口连续正交投影，防止 U 形回环或定位毛刺跨段误跳并被单向进度锁死
    float project(float x, float y, float hint_s,
                  float back_window = 0.3f, float forward_window = 1.5f) const {
        if(point_num_ == 0U) return 0.0f;
        if(point_num_ == 1U) return points_[0].s;

        const float s_center = std::clamp(hint_s, 0.0f, total_length_);
        const float s_min = std::max(0.0f, s_center - std::max(0.0f, back_window));
        const float s_max = std::min(total_length_, s_center + std::max(0.0f, forward_window));

        // 在单调弧长表上二分定位覆盖 [s_min, s_max] 的索引范围
        uint16_t lo_idx = 0U;
        uint16_t hi_search = static_cast<uint16_t>(point_num_ - 1U);
        while(lo_idx < hi_search){
            const uint16_t mid = static_cast<uint16_t>((lo_idx + hi_search + 1U) >> 1U);
            if(points_[mid].s <= s_min){ lo_idx = mid; } else { hi_search = static_cast<uint16_t>(mid - 1U); }
        }

        uint16_t lo_search = lo_idx;
        uint16_t hi_idx = static_cast<uint16_t>(point_num_ - 1U);
        while(lo_search < hi_idx){
            const uint16_t mid = static_cast<uint16_t>((lo_search + hi_idx) >> 1U);
            if(points_[mid].s >= s_max){ hi_idx = mid; } else { lo_search = static_cast<uint16_t>(mid + 1U); }
        }

        return projectRange(x, y, lo_idx, hi_idx, s_min, s_max);
    }

private:

    static constexpr uint8_t kArcLutBins = 64U;       // 每段弧长反查表区间数（512 / 64 = 8 步一格）
    static constexpr uint16_t kDensePerSeg = 512U;    // 每段密采样次数，用于积分弧长
    static constexpr float kArcStep = 0.02f;          // 投影粗定位采样间隔，单位 m
    static constexpr uint16_t kMaxPointNum = 1600U;

    struct PathPoint{
        float x;
        float y;
        float s;
    };

    float coef_[kMaxSegNum][12]{};                    // 每段 {ax5..ax0, ay5..ay0}
    float seg_arc_[kMaxSegNum][kArcLutBins + 1U]{};   // ~1.8 KB，精确映射 s -> u
    uint8_t seg_num_{};

    PathPoint points_[kMaxPointNum]{};
    uint16_t point_num_{};
    float total_length_{};
    float point_s_[kMaxSegNum + 1U]{};

    float projectRange(float x, float y, uint16_t lo_idx, uint16_t hi_idx,
                       float s_min, float s_max) const {
        if(lo_idx >= hi_idx){
            return std::clamp(points_[lo_idx].s, s_min, s_max);
        }

        float best_d2 = 1.0e18f;
        uint16_t best_i = lo_idx;
        for(uint16_t i = lo_idx; i <= hi_idx; ++i){
            const float dx = points_[i].x - x;
            const float dy = points_[i].y - y;
            const float d2 = dx * dx + dy * dy;
            if(d2 < best_d2){
                best_d2 = d2;
                best_i = i;
            }
        }

        best_d2 = 1.0e18f;
        float best_s = std::clamp(points_[best_i].s, s_min, s_max);
        const uint16_t start_seg = (best_i > lo_idx) ? static_cast<uint16_t>(best_i - 1U) : lo_idx;
        const uint16_t end_seg = (best_i < hi_idx) ? best_i : static_cast<uint16_t>(hi_idx - 1U);

        for(uint16_t i = start_seg; i <= end_seg; ++i){
            const PathPoint &a = points_[i];
            const PathPoint &b = points_[i + 1U];
            const float abx = b.x - a.x;
            const float aby = b.y - a.y;
            const float ab2 = abx * abx + aby * aby;
            if(ab2 <= 1e-10f) continue;

            const float seg_ds = b.s - a.s;
            const float t_lo = (seg_ds > 1e-7f) ? std::clamp((s_min - a.s) / seg_ds, 0.0f, 1.0f) : 0.0f;
            const float t_hi = (seg_ds > 1e-7f) ? std::clamp((s_max - a.s) / seg_ds, 0.0f, 1.0f) : 1.0f;
            const float t = std::clamp(((x - a.x) * abx + (y - a.y) * aby) / ab2, t_lo, t_hi);
            const float px = a.x + abx * t - x;
            const float py = a.y + aby * t - y;
            const float d2 = px * px + py * py;
            if(d2 < best_d2){
                best_d2 = d2;
                best_s = a.s + seg_ds * t;
            }
        }

        return std::clamp(best_s, s_min, s_max);
    }

    // 由两端位置、一阶导、二阶导算一段五次 Hermite 系数：{ax5..ax0, ay5..ay0}
    static void calcQuinticCoef(const Point &p0, const Direction &t0, const Point &a0,
                                const Point &p1, const Direction &t1, const Point &a1, float *coef){
        coef[0] = -6.0f * p0.x - 3.0f * t0.x - 0.5f * a0.x + 6.0f * p1.x - 3.0f * t1.x + 0.5f * a1.x;
        coef[1] = 15.0f * p0.x + 8.0f * t0.x + 1.5f * a0.x - 15.0f * p1.x + 7.0f * t1.x - a1.x;
        coef[2] = -10.0f * p0.x - 6.0f * t0.x - 1.5f * a0.x + 10.0f * p1.x - 4.0f * t1.x + 0.5f * a1.x;
        coef[3] = 0.5f * a0.x;
        coef[4] = t0.x;
        coef[5] = p0.x;

        coef[6] = -6.0f * p0.y - 3.0f * t0.y - 0.5f * a0.y + 6.0f * p1.y - 3.0f * t1.y + 0.5f * a1.y;
        coef[7] = 15.0f * p0.y + 8.0f * t0.y + 1.5f * a0.y - 15.0f * p1.y + 7.0f * t1.y - a1.y;
        coef[8] = -10.0f * p0.y - 6.0f * t0.y - 1.5f * a0.y + 10.0f * p1.y - 4.0f * t1.y + 0.5f * a1.y;
        coef[9] = 0.5f * a0.y;
        coef[10] = t0.y;
        coef[11] = p0.y;
    }

    float evalX(uint8_t seg, float u) const {
        const float *c = coef_[seg];
        return ((((c[0] * u + c[1]) * u + c[2]) * u + c[3]) * u + c[4]) * u + c[5];
    }

    float evalY(uint8_t seg, float u) const {
        const float *c = coef_[seg] + 6;
        return ((((c[0] * u + c[1]) * u + c[2]) * u + c[3]) * u + c[4]) * u + c[5];
    }

    float evalDx(uint8_t seg, float u) const {
        const float *c = coef_[seg];
        return (((5.0f * c[0] * u + 4.0f * c[1]) * u + 3.0f * c[2]) * u + 2.0f * c[3]) * u + c[4];
    }

    float evalDy(uint8_t seg, float u) const {
        const float *c = coef_[seg] + 6;
        return (((5.0f * c[0] * u + 4.0f * c[1]) * u + 3.0f * c[2]) * u + 2.0f * c[3]) * u + c[4];
    }

    float evalDdx(uint8_t seg, float u) const {
        const float *c = coef_[seg];
        return ((20.0f * c[0] * u + 12.0f * c[1]) * u + 6.0f * c[2]) * u + 2.0f * c[3];
    }

    float evalDdy(uint8_t seg, float u) const {
        const float *c = coef_[seg] + 6;
        return ((20.0f * c[0] * u + 12.0f * c[1]) * u + 6.0f * c[2]) * u + 2.0f * c[3];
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
