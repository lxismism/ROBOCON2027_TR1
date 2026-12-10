#include "claw_control.hpp"

#include "claw_task.hpp"
#include "math_utils.hpp"

#include <algorithm>
#include <cmath>

namespace {
//速度限制
constexpr float kRiseStickSpeedDegS = 360.0f;
constexpr float kRotateStickSpeedDegS = 90.0f;
constexpr float kGripStickSpeedDegS = 90.0f;
//高擎限位
constexpr float kOuterRotateMinDeg = -180.0f;
constexpr float kOuterRotateMaxDeg = 180.0f;

constexpr float kOuterTurnDeg = 0.0f;
constexpr float kOuterGripDeg = -150.0f;

//自动化流程的参数
constexpr float kFirstLiftDeg = 430.0f;
constexpr float kFinalLiftDeg = 1100.0f;
constexpr float kInnerTurnDeg = -100.0f;
constexpr float kInnerReturnDeg = 0.0f;
constexpr float kInnerGripOpenDeg = -200.0f;

constexpr float kSeq2InnerLiftDeg = 1190.0f;
constexpr float kSeq2OuterLiftDeg = -85.0f;
constexpr float kSeq2OuterTurnDeg = -20.0f;
constexpr float kSeq2InnerTurnDeg = 20.0f;

constexpr float kLiftMaxRateDegS = 200.0f;
constexpr float kMaxLeadDeg = 20.0f;
constexpr float kLiftToleranceDeg = 5.0f;
constexpr float kAngleToleranceDeg = 3.0f;
constexpr uint32_t kSettleMs = 80U;
constexpr uint32_t kSeq2StepIntervalMs = 1000U;
constexpr uint32_t kStepTimeoutMs = 12000U;

static_assert(kOuterGripDeg >= claw1_limits::kGripMinDeg &&
              kOuterGripDeg <= claw1_limits::kGripMaxDeg);
static_assert(kInnerTurnDeg >= claw2_limits::kRotateMinDeg &&
              kInnerReturnDeg <= claw2_limits::kRotateMaxDeg);
static_assert(kInnerGripOpenDeg >= claw2_limits::kGripMinDeg &&
              kInnerGripOpenDeg <= claw2_limits::kGripMaxDeg);
static_assert(kSeq2OuterTurnDeg >= kOuterRotateMinDeg &&
              kSeq2OuterTurnDeg <= kOuterRotateMaxDeg);
static_assert(kSeq2InnerTurnDeg >= claw2_limits::kRotateMinDeg &&
              kSeq2InnerTurnDeg <= claw2_limits::kRotateMaxDeg);

//死区判断
float stickSpeed(uint16_t raw, float max_speed_deg_s) {
    if (std::abs(static_cast<int>(raw) - RmPocket::kChannelValueMid) < RmPocket::kJoyDeadBand) {
        return 0.0f;
    }
    return math_utils::Map(static_cast<float>(raw), RmPocket::kChannelValueMin,
                          RmPocket::kChannelValueMax, -max_speed_deg_s, max_speed_deg_s);
}

//检查
bool syncAxis(bool active, bool ready, bool &synced, float actual, float &target) {
    if (active || !ready || synced) {
        return false;
    }
    target = actual;
    synced = true;
    return true;
}

//用于抬升和翻转
bool moveAxis(bool synced, bool &active, float &target, float delta) {
    if (!synced) {
        return false;
    }
    active = true;
    target += delta;
    return true;
}

void moveGrip(bool synced, ClawUnitCmd &cmd, const ClawUnitState &feedback,
              float delta_deg, float min_deg, float max_deg) {
    cmd.grip_opening = delta_deg < 0.0f;
    if (!synced || !feedback.grip_ready) {
        return;
    }

    if (feedback.grip_hold_state != GripHoldState::TRACKING) {
        cmd.grip_deg = std::clamp(feedback.grip_deg, min_deg, max_deg);
        if (!cmd.grip_opening) {
            return;
        }
    }

    if (cmd.grip_opening) {
        cmd.grip_deg = std::min(cmd.grip_deg, feedback.grip_deg);
    }
    cmd.grip_active = true;
    cmd.grip_deg = std::clamp(cmd.grip_deg + delta_deg, min_deg, max_deg);
}

void holdAxis(bool ready, float actual, bool &active, bool &synced, float &target) {
    target = actual;
    active = ready;
    synced = ready;
}

bool reached(float actual, float target, float tolerance) {
    return std::abs(actual - target) <= tolerance;
}

bool downSequenceReady(const pub_claw_state &feedback) {
    return feedback.claw1.rotate_ready && feedback.claw1.grip_ready &&
           feedback.claw2.rise_ready && feedback.claw2.rotate_ready &&
           feedback.claw2.grip_ready;
}

bool upSequenceReady(const pub_claw_state &feedback) {
    return feedback.claw1.rise_ready && downSequenceReady(feedback);
}

float nextRampTarget(float command, float actual, float end,
                     float max_rate_deg_s, float max_lead_deg, float dt_s) {
    const float remaining = end - command;
    const float direction = std::copysign(1.0f, remaining);
    const float lead = (command - actual) * direction;
    const float step = std::clamp(max_lead_deg - lead, 0.0f, max_rate_deg_s * dt_s);
    if (std::abs(remaining) <= step) {
        return end;
    }
    return command + direction * step;
}

void updateAutoGripClose(ClawUnitCmd &cmd, const ClawUnitState &actual,
                         float min_deg, float max_deg, float dt_s) {
    cmd.grip_active = true;
    cmd.grip_opening = false;
    if (actual.grip_hold_state != GripHoldState::TRACKING) {
        cmd.grip_deg = std::clamp(actual.grip_deg, min_deg, max_deg);
        return;
    }
    cmd.grip_deg = nextRampTarget(cmd.grip_deg, actual.grip_deg, max_deg,
                                  kGripStickSpeedDegS, kMaxLeadDeg, dt_s);
}

}  // namespace

void ClawControl::observeFeedback(const pub_claw_state &feedback) {
    auto &outer = command_.claw1;
    auto &inner = command_.claw2;
    const auto &outer_actual = feedback.claw1;
    const auto &inner_actual = feedback.claw2;

    syncAxis(outer.rise_active, outer_actual.rise_ready, outer_sync_.rise,
             outer_actual.rise_deg, outer.rise_deg);
    if (syncAxis(outer.rotate_active, outer_actual.rotate_ready, outer_sync_.rotate,
                 outer_actual.rotate_deg, outer.rotate_deg)) {
        math_utils::Clamp(outer.rotate_deg, kOuterRotateMinDeg, kOuterRotateMaxDeg);
    }
    if (syncAxis(outer.grip_active, outer_actual.grip_ready, outer_sync_.grip,
                 outer_actual.grip_deg, outer.grip_deg)) {
        math_utils::Clamp(outer.grip_deg, claw1_limits::kGripMinDeg, claw1_limits::kGripMaxDeg);
    }

    syncAxis(inner.rise_active, inner_actual.rise_ready, inner_sync_.rise,
             inner_actual.rise_deg, inner.rise_deg);
    if (syncAxis(inner.rotate_active, inner_actual.rotate_ready, inner_sync_.rotate,
                 inner_actual.rotate_deg, inner.rotate_deg)) {
        math_utils::Clamp(inner.rotate_deg, claw2_limits::kRotateMinDeg, claw2_limits::kRotateMaxDeg);
    }
    if (syncAxis(inner.grip_active, inner_actual.grip_ready, inner_sync_.grip,
                 inner_actual.grip_deg, inner.grip_deg)) {
        math_utils::Clamp(inner.grip_deg, claw2_limits::kGripMinDeg, claw2_limits::kGripMaxDeg);
    }
}

pub_claw_cmd ClawControl::update(const pub_rc_data &rc, const pub_claw_state &feedback,
                                float dt_s, uint32_t now_ms) {
    command_.claw1.grip_opening = false;
    command_.claw2.grip_opening = false;

    const bool swc_down = rc.online && rc.swC == RC_3_Pos_SW_State_t::DOWN;
    const bool swc_up = rc.online && rc.swC == RC_3_Pos_SW_State_t::UP;
    const bool start_down = swc_down && swc_down_armed_;
    const bool start_up = swc_up && swc_up_armed_;
    swc_down_armed_ = rc.online && !swc_down;
    swc_up_armed_ = rc.online && !swc_up;

    if (!swc_down && !swc_up) {
        if (running()) {
            abort(feedback);
        } else {
            step_ = Step::Idle;
            sequence_ = Sequence::None;
            if (rc.online) {
                updateManual(rc, feedback, dt_s);
            }
        }
        return command_;
    }

    if (running() && ((sequence_ == Sequence::Down && !swc_down) ||
                      (sequence_ == Sequence::Up && !swc_up))) {
        abort(feedback);
    }

    const Sequence target_sequence = swc_down ? Sequence::Down : Sequence::Up;
    const bool ready = target_sequence == Sequence::Down ? downSequenceReady(feedback)
                                                         : upSequenceReady(feedback);
    if (start_down || start_up) {
        if (!ready) {
            sequence_ = target_sequence;
            enter(Step::Aborted, now_ms);
            return command_;
        }
        start(target_sequence, feedback, now_ms);
    }

    if (running()) {
        const bool timed_out = !step_settled_ && (now_ms - step_started_ms_ >= kStepTimeoutMs);
        if (timed_out || !ready) {
            abort(feedback);
        } else {
            runStep(feedback, dt_s, now_ms);
        }
    } else if (step_ == Step::Idle || step_ == Step::Aborted) {
        updateManual(rc, feedback, dt_s);
    }

    return command_;
}

void ClawControl::updateManual(const pub_rc_data &rc, const pub_claw_state &feedback, float dt_s) {
    if (rc.swA != RC_2_Pos_SW_State_t::DOWN) {
        return;
    }

    const float rise_delta = stickSpeed(rc.joyLVert, kRiseStickSpeedDegS) * dt_s;
    const float rotate_delta = stickSpeed(rc.joyRVert, kRotateStickSpeedDegS) * dt_s;
    const float grip_delta = -stickSpeed(rc.joyRHori, kGripStickSpeedDegS) * dt_s;

    if (rc.swB == RC_3_Pos_SW_State_t::UP || rc.swB == RC_3_Pos_SW_State_t::MIDDLE) {
        auto &outer = command_.claw1;
        moveAxis(outer_sync_.rise, outer.rise_active, outer.rise_deg, -rise_delta);
        if (moveAxis(outer_sync_.rotate, outer.rotate_active, outer.rotate_deg, -rotate_delta)) {
            math_utils::Clamp(outer.rotate_deg, kOuterRotateMinDeg, kOuterRotateMaxDeg);
        }
        moveGrip(outer_sync_.grip, outer, feedback.claw1, grip_delta,
                 claw1_limits::kGripMinDeg, claw1_limits::kGripMaxDeg);
    }

    if (rc.swB == RC_3_Pos_SW_State_t::DOWN || rc.swB == RC_3_Pos_SW_State_t::MIDDLE) {
        auto &inner = command_.claw2;
        moveAxis(inner_sync_.rise, inner.rise_active, inner.rise_deg, rise_delta);
        if (moveAxis(inner_sync_.rotate, inner.rotate_active, inner.rotate_deg, rotate_delta)) {
            math_utils::Clamp(inner.rotate_deg, claw2_limits::kRotateMinDeg, claw2_limits::kRotateMaxDeg);
        }
        moveGrip(inner_sync_.grip, inner, feedback.claw2, grip_delta,
                 claw2_limits::kGripMinDeg, claw2_limits::kGripMaxDeg);
    }
}

void ClawControl::start(Sequence sequence, const pub_claw_state &feedback, uint32_t now_ms) {
    auto &outer = command_.claw1;
    auto &inner = command_.claw2;

    sequence_ = sequence;
    if (sequence == Sequence::Down) {
        outer.rotate_active = true;
        outer.rotate_deg = kOuterTurnDeg;
        outer.grip_active = true;
        outer.grip_deg = kOuterGripDeg;

        inner.rise_active = true;
        inner.rise_deg = feedback.claw2.rise_deg;
        inner.rotate_active = true;
        inner.rotate_deg = feedback.claw2.rotate_deg;

        enter(Step::PositionOuter, now_ms);
        return;
    }

    outer.rise_active = true;
    outer.rise_deg = feedback.claw1.rise_deg;
    outer.rotate_active = true;
    outer.rotate_deg = std::clamp(feedback.claw1.rotate_deg, kOuterRotateMinDeg, kOuterRotateMaxDeg);
    outer.grip_active = true;
    outer.grip_deg = std::clamp(feedback.claw1.grip_deg,
                                claw1_limits::kGripMinDeg, claw1_limits::kGripMaxDeg);

    inner.rise_active = true;
    inner.rise_deg = feedback.claw2.rise_deg;
    inner.rotate_active = true;
    inner.rotate_deg = std::clamp(feedback.claw2.rotate_deg,
                                  claw2_limits::kRotateMinDeg, claw2_limits::kRotateMaxDeg);
    inner.grip_active = true;
    inner.grip_deg = std::clamp(feedback.claw2.grip_deg,
                                claw2_limits::kGripMinDeg, claw2_limits::kGripMaxDeg);

    enter(Step::CloseBoth, now_ms);
}

void ClawControl::abort(const pub_claw_state &feedback) {
    auto &outer = command_.claw1;
    auto &inner = command_.claw2;
    const auto &outer_actual = feedback.claw1;
    const auto &inner_actual = feedback.claw2;

    if (sequence_ == Sequence::Up) {
        holdAxis(outer_actual.rise_ready, outer_actual.rise_deg,
                 outer.rise_active, outer_sync_.rise, outer.rise_deg);
    }
    holdAxis(outer_actual.rotate_ready, outer_actual.rotate_deg,
             outer.rotate_active, outer_sync_.rotate, outer.rotate_deg);
    holdAxis(outer_actual.grip_ready, outer_actual.grip_deg,
             outer.grip_active, outer_sync_.grip, outer.grip_deg);
    holdAxis(inner_actual.rise_ready, inner_actual.rise_deg,
             inner.rise_active, inner_sync_.rise, inner.rise_deg);
    holdAxis(inner_actual.rotate_ready, inner_actual.rotate_deg,
             inner.rotate_active, inner_sync_.rotate, inner.rotate_deg);
    holdAxis(inner_actual.grip_ready, inner_actual.grip_deg,
             inner.grip_active, inner_sync_.grip, inner.grip_deg);

    step_ = Step::Aborted;
    step_settled_ = false;
}

void ClawControl::runStep(const pub_claw_state &feedback, float dt_s, uint32_t now_ms) {
    auto &outer = command_.claw1;
    auto &inner = command_.claw2;
    const auto &outer_actual = feedback.claw1;
    const auto &inner_actual = feedback.claw2;

    switch (step_) {
    case Step::PositionOuter: {
        outer.grip_opening = outer_actual.grip_deg >= kOuterGripDeg;
        const bool at_pose = outer_actual.grip_hold_state == GripHoldState::TRACKING &&
                             reached(outer_actual.rotate_deg, kOuterTurnDeg, kAngleToleranceDeg) &&
                             reached(outer_actual.grip_deg, kOuterGripDeg, kAngleToleranceDeg);
        if (settled(at_pose, now_ms)) {
            enter(Step::LiftTo430, now_ms);
        }
        break;
    }
    case Step::LiftTo430: {
        inner.rise_deg = nextRampTarget(inner.rise_deg, inner_actual.rise_deg, kFirstLiftDeg,
                                        kLiftMaxRateDegS, kMaxLeadDeg, dt_s);
        const bool at_height = inner.rise_deg == kFirstLiftDeg &&
                               reached(inner_actual.rise_deg, kFirstLiftDeg, kLiftToleranceDeg);
        if (settled(at_height, now_ms)) {
            enter(Step::RotateInner, now_ms);
        }
        break;
    }
    case Step::RotateInner:
        inner.rotate_deg = kInnerTurnDeg;
        if (settled(reached(inner_actual.rotate_deg, kInnerTurnDeg, kAngleToleranceDeg), now_ms)) {
            enter(Step::LiftTo1100, now_ms);
        }
        break;
    case Step::LiftTo1100: {
        inner.rise_deg = nextRampTarget(inner.rise_deg, inner_actual.rise_deg, kFinalLiftDeg,
                                        kLiftMaxRateDegS, kMaxLeadDeg, dt_s);
        const bool at_height = inner.rise_deg == kFinalLiftDeg &&
                               reached(inner_actual.rise_deg, kFinalLiftDeg, kLiftToleranceDeg);
        if (settled(at_height, now_ms)) {
            enter(Step::ReturnInner, now_ms);
        }
        break;
    }
    case Step::ReturnInner: {
        inner.rotate_deg = kInnerReturnDeg;
        const bool lift_done = reached(inner_actual.rise_deg, kFinalLiftDeg, kLiftToleranceDeg);
        const bool turn_done = reached(inner_actual.rotate_deg, kInnerReturnDeg, kAngleToleranceDeg);
        if (settled(lift_done && turn_done, now_ms)) {
            inner.grip_active = true;
            inner.grip_deg = kInnerGripOpenDeg;
            enter(Step::OpenInner, now_ms);
        }
        break;
    }
    case Step::OpenInner: {
        inner.grip_active = true;
        inner.grip_deg = kInnerGripOpenDeg;
        inner.grip_opening = inner_actual.grip_deg >= kInnerGripOpenDeg ||
                             inner_actual.grip_hold_state != GripHoldState::TRACKING;
        const bool lift_done = reached(inner_actual.rise_deg, kFinalLiftDeg, kLiftToleranceDeg);
        const bool turn_done = reached(inner_actual.rotate_deg, kInnerReturnDeg, kAngleToleranceDeg);
        const bool grip_done = inner_actual.grip_hold_state == GripHoldState::TRACKING &&
                               reached(inner_actual.grip_deg, kInnerGripOpenDeg, kAngleToleranceDeg);
        if (settled(lift_done && turn_done && grip_done, now_ms)) {
            enter(Step::Complete, now_ms);
        }
        break;
    }
    case Step::CloseBoth: {
        updateAutoGripClose(outer, outer_actual,
                            claw1_limits::kGripMinDeg, claw1_limits::kGripMaxDeg, dt_s);
        updateAutoGripClose(inner, inner_actual,
                            claw2_limits::kGripMinDeg, claw2_limits::kGripMaxDeg, dt_s);
        const bool both_holding = outer_actual.grip_hold_state == GripHoldState::HOLDING &&
                                  inner_actual.grip_hold_state == GripHoldState::HOLDING;
        if (readyToAdvance(both_holding, kSeq2StepIntervalMs, now_ms)) {
            enter(Step::LiftInnerTo1190, now_ms);
        }
        break;
    }
    case Step::LiftInnerTo1190: {
        inner.rise_deg = nextRampTarget(inner.rise_deg, inner_actual.rise_deg, kSeq2InnerLiftDeg,
                                        kLiftMaxRateDegS, kMaxLeadDeg, dt_s);
        const bool at_height = inner.rise_deg == kSeq2InnerLiftDeg &&
                               reached(inner_actual.rise_deg, kSeq2InnerLiftDeg, kLiftToleranceDeg);
        if (readyToAdvance(at_height, kSeq2StepIntervalMs, now_ms)) {
            enter(Step::LowerOuterToMinus85, now_ms);
        }
        break;
    }
    case Step::LowerOuterToMinus85: {
        outer.rise_deg = nextRampTarget(outer.rise_deg, outer_actual.rise_deg, kSeq2OuterLiftDeg,
                                        kLiftMaxRateDegS, kMaxLeadDeg, dt_s);
        const bool at_height = outer.rise_deg == kSeq2OuterLiftDeg &&
                               reached(outer_actual.rise_deg, kSeq2OuterLiftDeg, kLiftToleranceDeg);
        if (readyToAdvance(at_height, kSeq2StepIntervalMs, now_ms)) {
            enter(Step::RotateInnerTo20, now_ms);
        }
        break;
    }
    case Step::RotateInnerTo20: {
        inner.rotate_deg = kSeq2InnerTurnDeg;
        const bool inner_done = reached(inner_actual.rotate_deg, kSeq2InnerTurnDeg, kAngleToleranceDeg);
        if (readyToAdvance(inner_done, kSeq2StepIntervalMs, now_ms)) {
            enter(Step::RotateOuterToMinus20, now_ms);
        }
        break;
    }
    case Step::RotateOuterToMinus20: {
        outer.rotate_deg = kSeq2OuterTurnDeg;
        const bool outer_done = reached(outer_actual.rotate_deg, kSeq2OuterTurnDeg, kAngleToleranceDeg);
        if (settled(outer_done, now_ms)) {
            enter(Step::Complete, now_ms);
        }
        break;
    }
    case Step::Idle:
    case Step::Complete:
    case Step::Aborted:
        break;
    }
}

bool ClawControl::running() const {
    return step_ != Step::Idle && step_ != Step::Complete && step_ != Step::Aborted;
}

void ClawControl::enter(Step step, uint32_t now_ms) {
    step_ = step;
    step_started_ms_ = now_ms;
    last_outside_tolerance_ms_ = now_ms;
    step_settled_ = false;
    step_settled_ms_ = now_ms;
}

bool ClawControl::settled(bool in_tolerance, uint32_t now_ms) {
    if (!in_tolerance) {
        last_outside_tolerance_ms_ = now_ms;
        return false;
    }
    return now_ms - last_outside_tolerance_ms_ >= kSettleMs;
}

bool ClawControl::readyToAdvance(bool in_tolerance, uint32_t delay_ms, uint32_t now_ms) {
    if (!step_settled_) {
        if (!settled(in_tolerance, now_ms)) {
            return false;
        }
        step_settled_ = true;
        step_settled_ms_ = now_ms;
    }
    return now_ms - step_settled_ms_ >= delay_ms;
}
