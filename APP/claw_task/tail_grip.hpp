#pragma once

#include "topic_pool.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>

namespace tail_grip {
// Set true only for position-only experiments.
inline constexpr bool position_only = false;
inline constexpr float closed = -135.0f;
inline constexpr float open = 0.0f;
inline constexpr float max_mA = 2000.0f;
inline constexpr float hold_mA = 2000.0f;
inline constexpr float contact_mA = 1200.0f;
inline constexpr float contact_error_deg = 6.0f;
inline constexpr float stall_speed_deg_s = 5.0f;
inline constexpr uint32_t contact_ms = 100U;
inline constexpr float slip_deg = 5.0f;
static_assert(hold_mA > 0 && hold_mA <= max_mA && contact_mA <= max_mA);

inline float limit(float deg) { return std::clamp(deg, closed, open); }

// Single writer in can2SendTask. clawTask only reads the published state.
inline std::atomic<GripHoldState> published{GripHoldState::TRACKING};

struct Contact {
    GripHoldState state{GripHoldState::TRACKING};
    float contact_deg{};
    bool checking{};
    uint32_t since_ms{};
    uint32_t previous_ms{};

    GripHoldState update(const TailGripCmd &cmd, float deg, float speed, float measured_mA,
                         uint32_t rx_ms) {
        if (position_only || cmd.intent == TailIntent::Open) {
            *this = {};
            return state;
        }
        if (state == GripHoldState::HOLDING &&
            (deg <= closed || deg <= contact_deg - slip_deg))
            state = GripHoldState::RELEASE_REQUIRED;
        if (state != GripHoldState::TRACKING) return state;

        const bool blocked = cmd.intent == TailIntent::Close && deg > closed && deg <= open &&
            deg - limit(cmd.grip_deg) >= contact_error_deg &&
            std::abs(speed) <= stall_speed_deg_s && measured_mA <= -contact_mA;
        if (!blocked) {
            checking = false;
        } else {
            // Count elapsed feedback time, never repeated reads of one CAN frame.
            if (!checking || rx_ms - previous_ms > 10U) since_ms = rx_ms;
            checking = true;
            previous_ms = rx_ms;
            if (rx_ms - since_ms >= contact_ms) {
                contact_deg = deg;
                state = GripHoldState::HOLDING;
            }
        }
        return state;
    }

    float output(float deg, float position_mA) const {
        if (state == GripHoldState::RELEASE_REQUIRED) return 0.0f;
        const float mA = state == GripHoldState::HOLDING ? -hold_mA : position_mA;
        if (!std::isfinite(mA) || !std::isfinite(deg) ||
            (deg <= closed && mA < 0) || (deg >= open && mA > 0)) return 0.0f;
        return std::clamp(mA, -max_mA, max_mA);
    }
};
} // namespace tail_grip
