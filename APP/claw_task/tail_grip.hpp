#pragma once

#include "topic_pool.hpp"
#include "math_utils.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>

namespace tail_grip {
// Set true only for position-only experiments.
inline constexpr bool position_only = false;
inline constexpr float open = 0.0f;
inline constexpr float closed = 2.29f * kRadToDeg;
inline constexpr float speed_deg_s = 90.0f;
inline constexpr float kp = 10.0f;
inline constexpr float kd = 0.8f;
inline constexpr float hold_torque_nm = 1.5f;
inline constexpr float contact_torque_nm = 0.8f;
inline constexpr float contact_error_deg = 6.0f;
inline constexpr float stall_speed_deg_s = 5.0f;
inline constexpr uint32_t contact_ms = 100U;
inline constexpr float slip_deg = 15.0f;
static_assert(open < closed && contact_torque_nm > 0 && hold_torque_nm > 0 && hold_torque_nm <= 6.0f);

inline float limit(float deg) { return std::clamp(deg, open, closed); }

// Single writer in can2SendTask. clawTask only reads the published state.
inline std::atomic<GripHoldState> published{GripHoldState::TRACKING};

struct Contact {
    GripHoldState state{GripHoldState::TRACKING};
    float contact_deg{};
    bool checking{};
    uint32_t since_ms{};
    uint32_t previous_ms{};

    GripHoldState update(const TailGripCmd &cmd, float deg, float speed, float torque_nm,
                         uint32_t rx_ms) {
        if (position_only || cmd.intent == TailIntent::Open) {
            *this = {};
            return state;
        }
        if (state == GripHoldState::HOLDING &&
            (deg >= closed || deg >= contact_deg + slip_deg))
            state = GripHoldState::RELEASE_REQUIRED;
        if (state != GripHoldState::TRACKING) return state;

        const bool blocked = cmd.intent == TailIntent::Close && deg < closed && deg >= open &&
            limit(cmd.grip_deg) - deg >= contact_error_deg &&
            std::abs(speed) <= stall_speed_deg_s && torque_nm >= contact_torque_nm;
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

    void stop() {
        if (state == GripHoldState::HOLDING || checking)
            state = GripHoldState::RELEASE_REQUIRED;
        checking = false;
    }
};
} // namespace tail_grip
