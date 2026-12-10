/**
 * @file claw_task.cpp
 * @brief 双夹爪执行任务：订阅 claw_cmd 并发布 claw_state
 *        - claw1：3508(0x202) + 高擎新版(ID=1) + 灵足 EL05(ID=2)
 *        - claw2：3508(0x203) + 高擎新版(ID=5) + 灵足 EL05(ID=7)
 */

#include "claw_task.hpp"

#include "djiMotor.hpp"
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

osThreadId_t Claw_TaskHandle;

static TypedTopicPublisher<pub_claw_state> claw_state_pub("claw_state");
static TypedTopicSubscriber<pub_claw_cmd> claw_cmd_sub("claw_cmd", 8U);

pub_claw_state claw_state_msg{};
pub_claw_cmd claw_cmd_msg{};


static constexpr float kRotateKp           = 16.0f;
static constexpr float kRotateKd           = 1.0f;
static constexpr float kGripKp             = 5.0f;
static constexpr float kGripKd             = 0.5f;

static constexpr float kRotate2Kp          = 16.0f;
static constexpr float kRotate2Kd          = 1.0f;
static constexpr float kGrip2Kp            = 5.0f;
static constexpr float kGrip2Kd            = 0.5f;

static constexpr bool kUseRotatePositionMode         = true;
static constexpr float kRotatePositionSpeedLimitDegS = 45.0f;
static constexpr float kRotatePositionTorqueLimitNm  = 4.0f;

static constexpr float kGripHoldTorqueNm          = 1.5f;
static constexpr float kGripContactTorqueNm       = 0.8f;
static constexpr float kGripContactSpeedDegS      = 5.0f;
static constexpr float kGripContactErrorDeg       = 8.0f;
static constexpr float kGripHoldTravelDeg         = 5.0f;
static constexpr uint8_t kGripContactSamples      = 20;  // 夹爪任务每 5 ms 采样一次

struct GripContact {
    GripHoldState state{GripHoldState::TRACKING};
    uint8_t samples{0};
    float contact_deg{0.0f};
};

static void applyGripCommand(EL05Motor &motor, GripContact &contact, ClawUnitState &state,
                             const ClawUnitCmd &cmd, float max_deg, float kp, float kd) {
    taskENTER_CRITICAL();
    state.grip_ready = motor.getLastRxTick() != 0U && !motor.isOffline() &&
                       motor.isEnabled() && motor.getFaultState() == 0U;
    state.grip_deg = motor.getSumDeg();
    const float speed_deg_s = motor.getDegSpeed();
    const float torque_nm = motor.getTorque();
    taskEXIT_CRITICAL();

    if (!cmd.grip_active || !state.grip_ready) {
        if (cmd.grip_active) {
            contact.state = GripHoldState::RELEASE_REQUIRED;
        }
        contact.samples = 0;
        state.grip_hold_state = contact.state;
        motor.setMIT(state.grip_deg, 0.0f, 0.0f);
        return;
    }

    if (cmd.grip_opening) {
        contact.state = GripHoldState::TRACKING;
        contact.samples = 0;
    } else if (contact.state == GripHoldState::TRACKING) {
        const bool touching = cmd.grip_deg - state.grip_deg >= kGripContactErrorDeg &&
                              std::abs(speed_deg_s) <= kGripContactSpeedDegS &&
                              torque_nm >= kGripContactTorqueNm && state.grip_deg < max_deg;
        contact.samples = touching ? contact.samples + 1 : 0;
        if (contact.samples >= kGripContactSamples) {
            contact.contact_deg = state.grip_deg;
            contact.state = GripHoldState::HOLDING;
        }
    }

    if (contact.state == GripHoldState::HOLDING &&
        (state.grip_deg >= max_deg || state.grip_deg >= contact.contact_deg + kGripHoldTravelDeg)) {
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
        motor.setMIT(contact.contact_deg, 0.0f, 0.0f, kGripHoldTorqueNm);
        break;
    case GripHoldState::RELEASE_REQUIRED:
        motor.setMIT(state.grip_deg, 0.0f, 0.0f);
        break;
    }
}

void clawTask(void *argument) {
    (void)argument;
    TickType_t current = xTaskGetTickCount();
    GripContact grip1_contact{};
    GripContact grip2_contact{};

    for (;;) {
        while (claw_cmd_sub.TryGet(&claw_cmd_msg)) {
        }

        // -------------------- 采集两套夹爪状态并统一发布 --------------------
        claw_state_msg.claw1.rise_ready   = (rise_motor.getLastRxTick() != 0U);
        claw_state_msg.claw1.rotate_ready = rotate_motor.hasFeedback() && rotate_motor.getFaultState() == 0U;
        claw_state_msg.claw1.rise_deg     = rise_motor.getSumDeg();
        claw_state_msg.claw1.rotate_deg   = rotate_motor.getSumDeg();

        claw_state_msg.claw2.rise_ready   = (rise2_motor.getLastRxTick() != 0U) && !rise2_motor.isOffline();
        claw_state_msg.claw2.rotate_ready = rotate2_motor.hasFeedback() && rotate2_motor.getFaultState() == 0U;
        claw_state_msg.claw2.rise_deg     = rise2_motor.getSumDeg();
        claw_state_msg.claw2.rotate_deg   = rotate2_motor.getSumDeg();

        applyGripCommand(grip_motor, grip1_contact, claw_state_msg.claw1, claw_cmd_msg.claw1,
                         claw1_limits::kGripMaxDeg, kGripKp, kGripKd);
        applyGripCommand(grip2_motor, grip2_contact, claw_state_msg.claw2, claw_cmd_msg.claw2,
                         claw2_limits::kGripMaxDeg, kGrip2Kp, kGrip2Kd);

        claw_state_pub.Publish(claw_state_msg);

        // -------------------- 夹爪 1 执行 --------------------
        rise_motor.setDeg(claw_cmd_msg.claw1.rise_active
                              ? claw_cmd_msg.claw1.rise_deg
                              : claw_state_msg.claw1.rise_deg);

        if (claw_cmd_msg.claw1.rotate_active && claw_state_msg.claw1.rotate_ready) {
            if constexpr (kUseRotatePositionMode) {
                rotate_motor.setPosition(claw_cmd_msg.claw1.rotate_deg,
                                         kRotatePositionSpeedLimitDegS, kRotatePositionTorqueLimitNm);
            } else {
                rotate_motor.setMIT(claw_cmd_msg.claw1.rotate_deg, kRotateKp, kRotateKd);
            }
        } else {
            rotate_motor.setMIT(claw_state_msg.claw1.rotate_deg, 0.0f, 0.0f);
        }

        // -------------------- 夹爪 2 执行 --------------------
        rise2_motor.setDeg(claw_cmd_msg.claw2.rise_active
                               ? claw_cmd_msg.claw2.rise_deg
                               : claw_state_msg.claw2.rise_deg);

        if (claw_cmd_msg.claw2.rotate_active && claw_state_msg.claw2.rotate_ready) {
            if constexpr (kUseRotatePositionMode) {
                rotate2_motor.setPosition(claw_cmd_msg.claw2.rotate_deg,
                                          kRotatePositionSpeedLimitDegS, kRotatePositionTorqueLimitNm);
            } else {
                rotate2_motor.setMIT(claw_cmd_msg.claw2.rotate_deg, kRotate2Kp, kRotate2Kd);
            }
        } else {
            rotate2_motor.setMIT(claw_state_msg.claw2.rotate_deg, 0.0f, 0.0f);
        }

        vTaskDelayUntil(&current, 5);
    }
}

