#pragma once

#include <cstdint>

namespace motion {

// 底盘任务单独写入，最后更新序号。导出前置 motionFreeze=1，按 motionCount 判断有效范围。
struct Trace {
    uint32_t sequence, ms, radarMs, flags;
    float px, py, progress, reference, fkx, fky, vx, vy, varianceX, varianceY, nis, radarNis, inflation, margin;

    struct Module {
        uint32_t rxMs;
        float targetAngle, actualAngle, driveRef, drive, current, duty;
    } wheels[4];
};

static_assert(sizeof(Trace) == 184);
constexpr unsigned kTraceSize = 800;
} // namespace motion
