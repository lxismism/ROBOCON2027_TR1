/**
 * @file led_indicator.cpp
 * @brief 整车自动/手动/故障灯带状态渲染实现
 *
 * 状态灯色速查（两条灯带对称同步显示，高对比易远距离识别）：
 *   RC_OFFLINE          : 红灯慢闪 (1 Hz)                — 遥控器未连/掉线
 *   AUTO_FAULT          : 红灯急促快闪 (5 Hz)            — 全局状态机故障（夹爪报错等）
 *   AUTO_PATH_FAULT     : 红紫交替快闪 + 头部5段白光编码 — 底盘路径故障锁停
 *                         (段0=几何 段1=雷达 段2=轮速 段3=IMU 段4=电机)
 *   MANUAL              : 低亮彩虹流光                   — 手动模式 (swD = UP)
 *   AUTO_READY          : 绿色平滑呼吸                   — 自动就绪，按 swE 发车
 *   AUTO_PATH_RUNNING   : 青色路径进度条 + 流动光头      — 自动路径跟踪中
 *   AUTO_WAIT_FINE_TUNE : 明黄色双闪（间歇暗黄打底）     — 路径到位，可微调后按 swE
 *   AUTO_CLAW_RUNNING   : 紫色流动波纹                   — 夹爪自动动作执行中
 *   AUTO_WAIT_CONFIRM   : 暖橙黄常亮                     — 本步机构完成，按 swE 进下一步
 *   AUTO_FINISHED       : 高亮绿色/彩虹庆功流光          — 整套自动流程完成
 */

#include "led_indicator.hpp"

namespace {

constexpr uint8_t kStatusBri = 40U;      // 自动/故障主亮度（57+50 颗板载 5V 安全明亮）
constexpr uint8_t kFaultPeakBri = 56U;   // 严重故障峰值亮度
constexpr uint8_t kManualBri = 32U;      // 手动模式彩虹亮度
constexpr uint16_t kRainbowPeriod = 57U; // 与灯带一保持一致的彩虹色彩密度

// 2 秒三角波呼吸：返回 [min_val, max_val]
uint8_t triangleWave(uint32_t now_ms, uint32_t period_ms, uint8_t min_val, uint8_t max_val)
{
    const uint32_t half = period_ms / 2U;
    const uint32_t phase = now_ms % period_ms;
    const uint32_t level = (phase < half) ? phase : (period_ms - phase);
    const uint32_t span = static_cast<uint32_t>(max_val - min_val);
    return static_cast<uint8_t>(min_val + (span * level) / half);
}

void renderPathFault(Ws2812& strip, uint8_t fault_bits, uint32_t now_ms)
{
    const bool red_phase = ((now_ms / 125U) % 2U) == 0U;
    if (red_phase) {
        strip.setAll(kStatusBri, 0U, 0U);
    } else {
        strip.setAll(kStatusBri, 0U, kStatusBri);
    }

    // 头部前 20 颗分 5 组（每组 3 颗指示 + 1 颗暗分隔），白灯亮起表示对应 PathFault 置位：
    // bit0=badGeometry, bit1=radarStale, bit2=wheelStale, bit3=imuStale, bit4=actuatorStale
    const uint16_t n = strip.count();
    for (uint8_t bit = 0U; bit < 5U; ++bit) {
        const uint16_t base = static_cast<uint16_t>(bit * 4U);
        if (base + 3U >= n) {
            break;
        }
        const bool active = ((fault_bits >> bit) & 1U) != 0U;
        for (uint16_t k = 0U; k < 3U; ++k) {
            if (active) {
                strip.setColor(static_cast<uint16_t>(base + k), kFaultPeakBri, kFaultPeakBri, kFaultPeakBri);
            } else {
                strip.setColor(static_cast<uint16_t>(base + k), 4U, 0U, 0U);
            }
        }
        strip.setColor(static_cast<uint16_t>(base + 3U), 0U, 0U, 0U);
    }
}

void renderPathProgress(Ws2812& strip, float progress, uint32_t now_ms)
{
    const uint16_t n = strip.count();
    if (n == 0U) {
        return;
    }

    if (progress < 0.0f) progress = 0.0f;
    if (progress > 1.0f) progress = 1.0f;

    uint16_t lit = static_cast<uint16_t>(progress * static_cast<float>(n) + 0.5f);
    if (lit == 0U) {
        lit = 1U;
    }
    if (lit > n) {
        lit = n;
    }

    // 未走完段：暗蓝打底；已走过段：青色进度条
    strip.setAll(0U, 0U, 6U);
    for (uint16_t i = 0U; i < lit; ++i) {
        strip.setColorHsv(i, 180U, 255U, kStatusBri);
    }

    // 进度条内叠加 3 颗亮白青流光头，直观提示底盘处于活跃跟踪态
    const uint16_t head = static_cast<uint16_t>((now_ms / 30U) % lit);
    for (uint16_t k = 0U; k < 3U && k < lit; ++k) {
        const uint16_t idx = static_cast<uint16_t>((head + lit - k) % lit);
        const uint8_t sat = (k == 0U) ? 80U : 160U;
        strip.setColorHsv(idx, 180U, sat, kFaultPeakBri);
    }
}

void renderClawRunning(Ws2812& strip, uint32_t now_ms)
{
    const uint16_t n = strip.count();
    const uint16_t shift = static_cast<uint16_t>((now_ms / 35U) % 12U);
    for (uint16_t i = 0U; i < n; ++i) {
        // 每 12 颗一个紫色追逐波峰
        const uint16_t pos = static_cast<uint16_t>((i + 12U - shift) % 12U);
        const uint8_t bri = (pos < 4U) ? kStatusBri : (pos < 6U ? static_cast<uint8_t>(kStatusBri / 2U) : 6U);
        strip.setColorHsv(i, 280U, 255U, bri);
    }
}

} // namespace

void renderRobotLed(Ws2812& strip, const pub_robot_led_state& state, uint32_t now_ms)
{
    switch (state.mode) {
        case RobotLedMode::RC_OFFLINE: {
            if (((now_ms / 500U) % 2U) == 0U) {
                strip.setAll(kStatusBri, 0U, 0U);
            } else {
                strip.clear();
            }
        } break;

        case RobotLedMode::AUTO_FAULT: {
            if (((now_ms / 100U) % 2U) == 0U) {
                strip.setAll(kFaultPeakBri, 0U, 0U);
            } else {
                strip.clear();
            }
        } break;

        case RobotLedMode::AUTO_PATH_FAULT: {
            renderPathFault(strip, state.path_fault, now_ms);
        } break;

        case RobotLedMode::MANUAL: {
            const uint16_t hue = static_cast<uint16_t>((now_ms / 7U) % 360U);
            strip.setRainbow(hue, kManualBri, 255U, kRainbowPeriod);
        } break;

        case RobotLedMode::AUTO_READY: {
            const uint8_t bri = triangleWave(now_ms, 2000U, 6U, kStatusBri);
            strip.setAll(0U, bri, 0U);
        } break;

        case RobotLedMode::AUTO_PATH_RUNNING: {
            renderPathProgress(strip, state.path_progress, now_ms);
        } break;

        case RobotLedMode::AUTO_WAIT_FINE_TUNE: {
            // 1 秒周期内明黄双闪（0~140 ms、260~400 ms），其余时间保持暗黄底色
            const uint32_t phase = now_ms % 1000U;
            const bool flash = (phase < 140U) || (phase >= 260U && phase < 400U);
            if (flash) {
                strip.setAll(kFaultPeakBri, static_cast<uint8_t>((kFaultPeakBri * 85U) / 100U), 0U);
            } else {
                strip.setAll(8U, 6U, 0U);
            }
        } break;

        case RobotLedMode::AUTO_CLAW_RUNNING: {
            renderClawRunning(strip, now_ms);
        } break;

        case RobotLedMode::AUTO_WAIT_CONFIRM: {
            // 暖橙黄常亮（与“路径到位明黄双闪”清晰区分）
            const uint16_t n = strip.count();
            for (uint16_t i = 0U; i < n; ++i) {
                strip.setColorHsv(i, 36U, 255U, kStatusBri);
            }
        } break;

        case RobotLedMode::AUTO_FINISHED: {
            // 快速彩虹庆功流光
            const uint16_t hue = static_cast<uint16_t>((now_ms / 3U) % 360U);
            strip.setRainbow(hue, kFaultPeakBri, 255U, kRainbowPeriod);
        } break;
    }
}

