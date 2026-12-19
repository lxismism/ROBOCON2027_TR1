/**
 * @file claw_task.cpp
 * @brief 夹爪执行任务：订阅 claw_cmd 并发布 claw_state
 *        - claw1：3508(0x202) + 高擎新版(ID=1) + 灵足 EL05(ID=2)
 *        - claw2：3508(0x203) + 高擎新版(ID=5) + 灵足 EL05(ID=7)
 *        - middle：CAN3 上的 3508(0x201) 和 2006(0x204)，CAN2 上的 DM4310(0x06)
 */

#include "claw_task.hpp"
#include "tail_grip.hpp"

#include "djiMotor.hpp"
#include "dmMotor.hpp"
#include "htdwMoter.hpp"
#include "robstrideMotor.hpp"

#include "topics.hpp"
#include "topic_pool.hpp"

#include <cmath>

extern C620Motor rise_motor;
extern HtdwMotor rotate_motor;
extern EL05Motor grip_motor;

extern C620Motor rise2_motor;
extern HtdwMotor rotate2_motor;
extern EL05Motor grip2_motor;

extern EL05Motor tail_grip_motor;
extern C620Motor middle_rise_motor;
extern C610Motor middle_rotate_motor;
extern DM4310Motor middle_grip_motor;

osThreadId_t Claw_TaskHandle;

static TypedTopicPublisher<pub_claw_state> claw_state_pub("claw_state");
static TypedTopicSubscriber<pub_claw_cmd> claw_cmd_sub("claw_cmd", 8U);

static pub_claw_state claw_state_msg{};
static pub_claw_cmd claw_cmd_msg{};

TailGripCmd getTailGripCommand() {
    taskENTER_CRITICAL();
    const auto command = claw_cmd_msg.tail;
    taskEXIT_CRITICAL();
    return command;
}

ClawUnitCmd getMiddleClawCommand() {
    taskENTER_CRITICAL();
    const ClawUnitCmd command = claw_cmd_msg.middle;
    taskEXIT_CRITICAL();
    return command;
}

//位置模式的控制参数
static constexpr float kRotateKp           = 16.0f;
static constexpr float kRotateKd           = 1.0f;
static constexpr float kGripKp             = 10.0f;
static constexpr float kGripKd             = 0.8f;

static constexpr float kRotate2Kp          = 16.0f;
static constexpr float kRotate2Kd          = 1.0f;
static constexpr float kGrip2Kp            = 10.0f;
static constexpr float kGrip2Kd            = 0.8f;

static constexpr bool kUseRotatePositionMode         = true;
static constexpr float kRotatePositionSpeedLimitDegS = 360.0f;
static constexpr float kRotatePositionTorqueLimitNm  = 4.0f;
static_assert(sizeof(pub_claw_state) <= TOPICS_MAX_MESSAGE_SIZE);
static_assert(sizeof(pub_claw_cmd) <= TOPICS_MAX_MESSAGE_SIZE);

static const grip_config::Pair &gripParams(GripProfile profile) {
    switch (profile) {
    case GripProfile::Up:   return grip_config::up;
    default:                return grip_config::normal;
    }
}

//维护单个夹爪的这个夹住状态
struct GripContact {
    GripHoldState state{GripHoldState::TRACKING};
    const grip_config::Params *params{};
    uint8_t samples{0};
    float contact_deg{0.0f};
};
//内外夹爪夹取的行动函数
static void applyGripCommand(EL05Motor &motor, GripContact &contact, ClawUnitState &state,
                             const ClawUnitCmd &cmd, float max_deg, float kp, float kd,
                             const grip_config::Params &requested, bool position_only) {
    taskENTER_CRITICAL();
    state.grip_ready = motor.getLastRxTick() != 0U && !motor.isOffline() &&
                       motor.isEnabled() && motor.getFaultState() == 0U;
    state.grip_deg = motor.getSumDeg();
    const float speed_deg_s = motor.getDegSpeed();
    const float torque_nm = motor.getTorque();
    taskEXIT_CRITICAL();

    state.grip_ready &= std::isfinite(state.grip_deg) && std::isfinite(speed_deg_s) && std::isfinite(torque_nm);
    if (!cmd.grip_active || !state.grip_ready) {
        if (cmd.grip_active) {
            contact.state = GripHoldState::RELEASE_REQUIRED;
        }
        contact.samples = 0;
        state.grip_hold_state = contact.state;
        motor.setMIT(std::isfinite(state.grip_deg) ? state.grip_deg : 0.0f, 0.0f, 0.0f);
        return;
    }

    // 只引用静态配置。切换判据不沿用旧采样，已夹稳时保持原参数直到松爪。
    if (cmd.grip_opening || contact.state != GripHoldState::HOLDING) {
        if (contact.params != &requested) contact.samples = 0;
        contact.params = &requested;
    }
    const auto &params = *contact.params;
    if (cmd.grip_opening) {
        contact.state = GripHoldState::TRACKING;
        contact.samples = 0;
    } else if (position_only) {
        // 位置模式不检测接触，掉线后仍需张开复位。
        contact.samples = 0;
        if (contact.state == GripHoldState::HOLDING) contact.state = GripHoldState::RELEASE_REQUIRED;
    } else if (contact.state == GripHoldState::TRACKING) {
        const bool touching = cmd.grip_deg - state.grip_deg >= params.error_deg &&
                              std::abs(speed_deg_s) <= params.max_speed_deg_s &&
                              torque_nm >= params.contact_torque_nm && state.grip_deg < max_deg;
        contact.samples = touching ? contact.samples + 1 : 0;
        if (contact.samples >= params.samples) {
            contact.contact_deg = state.grip_deg;
            contact.state = GripHoldState::HOLDING;
        }
    }

    if (contact.state == GripHoldState::HOLDING &&
        (state.grip_deg >= max_deg || state.grip_deg >= contact.contact_deg + params.slip_deg)) {
        // 方块滑脱后，限制力矩模式能继续合拢的距离。
        contact.state = GripHoldState::RELEASE_REQUIRED;
    }

    state.grip_hold_state = contact.state;
    switch (contact.state) {
    case GripHoldState::TRACKING: {
        const float target = cmd.grip_opening && cmd.grip_deg > state.grip_deg ?
                             state.grip_deg : cmd.grip_deg;
        motor.setMIT(target, kp, kd);
        break;
    }
    case GripHoldState::HOLDING:
        motor.setMIT(contact.contact_deg, 0.0f, 0.0f, params.hold_torque_nm);
        break;
    case GripHoldState::RELEASE_REQUIRED:
        motor.setMIT(std::isfinite(state.grip_deg) ? state.grip_deg : 0.0f, 0.0f, 0.0f);
        break;
    }
}
//升降旋转读写
static void readAxes(C620Motor &rise, HtdwMotor &rotate, ClawUnitState &state) {
    taskENTER_CRITICAL();
    state.rise_ready = rise.getLastRxTick() != 0U && !rise.isOffline();
    state.rotate_ready = rotate.hasFeedback() && rotate.getFaultState() == 0U;
    state.rise_deg = rise.getSumDeg();
    state.rotate_deg = rotate.getSumDeg();
    taskEXIT_CRITICAL();
    state.rise_ready &= std::isfinite(state.rise_deg);
    state.rotate_ready &= std::isfinite(state.rotate_deg);
}

static void applyAxes(C620Motor &rise, HtdwMotor &rotate, const ClawUnitState &state,
                      const ClawUnitCmd &cmd, float kp, float kd) {
    if (std::isfinite(state.rise_deg)) {
        rise.setDeg(cmd.rise_active && state.rise_ready ? cmd.rise_deg : state.rise_deg);
    }
    if (!cmd.rotate_active || !state.rotate_ready) {
        rotate.setMIT(state.rotate_ready ? state.rotate_deg : 0.0f, 0.0f, 0.0f);
    } else if constexpr (kUseRotatePositionMode) {
        rotate.setPosition(cmd.rotate_deg, kRotatePositionSpeedLimitDegS, kRotatePositionTorqueLimitNm);
    } else {
        rotate.setMIT(cmd.rotate_deg, kp, kd);
    }
}

void clawTask(void *argument) {
    (void)argument;
    TickType_t current = xTaskGetTickCount();
    GripContact grip1_contact{};
    GripContact grip2_contact{};

    for (;;) {
        pub_claw_cmd command{};
        if (claw_cmd_sub.TryGet(&command)) {
            while (claw_cmd_sub.TryGet(&command)) {}
            taskENTER_CRITICAL();
            claw_cmd_msg = command;
            taskEXIT_CRITICAL();
        }

        // -------------------- 采集夹爪状态并统一发布 --------------------
        readAxes(rise_motor, rotate_motor, claw_state_msg.claw1);
        readAxes(rise2_motor, rotate2_motor, claw_state_msg.claw2);

        applyGripCommand(grip_motor, grip1_contact, claw_state_msg.claw1, claw_cmd_msg.claw1,
                         claw1_limits::kGripMaxDeg, kGripKp, kGripKd,
                         gripParams(claw_cmd_msg.outer_profile).outer, claw_cmd_msg.outer_profile == GripProfile::Down);
        applyGripCommand(grip2_motor, grip2_contact, claw_state_msg.claw2, claw_cmd_msg.claw2,
                         claw2_limits::kGripMaxDeg, kGrip2Kp, kGrip2Kd,
                         gripParams(claw_cmd_msg.inner_profile).inner, claw_cmd_msg.inner_profile == GripProfile::Down);

        auto &tail = claw_state_msg.tail;
        auto &middle = claw_state_msg.middle;
        taskENTER_CRITICAL();
        middle.rise_ready = middle_rise_motor.getLastRxTick() != 0U && !middle_rise_motor.isOffline();
        middle.rotate_ready = middle_rotate_motor.getLastRxTick() != 0U && !middle_rotate_motor.isOffline();
        middle.grip_ready = middle_grip_motor.getLastRxTick() != 0U && !middle_grip_motor.isOffline() &&
                            middle_grip_motor.isEnabled();
        middle.rise_deg = middle_rise_motor.getSumDeg();
        middle.rotate_deg = middle_rotate_motor.getSumDeg();
        middle.grip_deg = middle_grip_motor.getSumDeg();
        tail.grip_ready = tail_grip_motor.getLastRxTick() != 0U && !tail_grip_motor.isOffline() &&
                          tail_grip_motor.isEnabled() && tail_grip_motor.getFaultState() == 0U;
        tail.grip_deg = tail_grip_motor.getSumDeg();
        taskEXIT_CRITICAL();

        middle.rise_ready &= std::isfinite(middle.rise_deg);
        middle.rotate_ready &= std::isfinite(middle.rotate_deg);
        middle.grip_ready &= std::isfinite(middle.grip_deg);
        tail.grip_ready &= std::isfinite(tail.grip_deg);
        tail.grip_hold_state = tail_grip::published.load(std::memory_order_relaxed);
        tail.rise_ready = middle.rise_ready;
        tail.rise_deg = middle.rise_deg;
        claw_state_pub.Publish(claw_state_msg);

        applyAxes(rise_motor, rotate_motor, claw_state_msg.claw1, claw_cmd_msg.claw1, kRotateKp, kRotateKd);
        applyAxes(rise2_motor, rotate2_motor, claw_state_msg.claw2, claw_cmd_msg.claw2, kRotate2Kp, kRotate2Kd);

        vTaskDelayUntil(&current, 5);
    }
}

