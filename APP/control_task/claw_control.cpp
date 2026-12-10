#include "claw_control.hpp"

#include "claw_task.hpp"
#include "math_utils.hpp"

#include <algorithm>
#include <cmath>

namespace {
//升降速度限制
constexpr float kRiseStickSpeedDegS = 360.0f;
//旋转速度限制
constexpr float kRotateStickSpeedDegS = 90.0f;
//夹爪速度限制
constexpr float kGripStickSpeedDegS = 90.0f;
//高擎限位
constexpr float kOuterRotateMinDeg = -180.0f;
constexpr float kOuterRotateMaxDeg = 180.0f;
//自动启动的目标角度
constexpr float kOuterTurnDeg = 0.0f;
constexpr float kOuterGripDeg = -150.0f;

//自动化流程的参数
//自动启动内爪的上升目标角度
constexpr float kFirstLiftDeg = 430.0f;
constexpr float kFinalLiftDeg = 1100.0f;
constexpr float kInnerTurnDeg = -100.0f;
constexpr float kInnerReturnDeg = 0.0f;
constexpr float kInnerGripOpenDeg = -200.0f;

//自动夹取大地方块的目标角度
constexpr float kSeq2InnerLiftDeg = 1190.0f;
constexpr float kSeq2OuterLiftDeg = -85.0f;
constexpr float kSeq2OuterTurnDeg = -20.0f;
constexpr float kSeq2InnerTurnDeg = 20.0f;

//自动升降的最大推进速度
constexpr float kLiftMaxRateDegS = 200.0f;
//自动升降和自动合爪都用 20° 作为目标沿运动方向领先实测位置的阈值。
constexpr float kMaxLeadDeg = 20.0f;
//升降的到位容差为 5°
constexpr float kLiftToleranceDeg = 5.0f;
//旋转和夹爪到位容差为 3°
constexpr float kAngleToleranceDeg = 3.0f;
//自动升降的等待时间
constexpr uint32_t kSettleMs = 80U;
//自动夹取大地方块的等待时间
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

/**
 * @brief 将摇杆通道原值换算为带方向的目标角速度。
 *
 * @param raw 摇杆通道原值。
 * @param max_speed_deg_s 摇杆满量程对应的目标角速度绝对值，单位为 °/s。
 * @return 死区内返回 0，死区外按通道量程线性映射为带符号的角速度，单位为 °/s。
 */
float stickSpeed(uint16_t raw, float max_speed_deg_s) {
    if (std::abs(static_cast<int>(raw) - RmPocket::kChannelValueMid) < RmPocket::kJoyDeadBand) {
        return 0.0f;
    }
    return math_utils::Map(static_cast<float>(raw), RmPocket::kChannelValueMin,
                          RmPocket::kChannelValueMax, -max_speed_deg_s, max_speed_deg_s);
}

/**
 * @brief 用实测角度初始化已就绪、未激活且尚未同步的轴。
 *
 * @param active 轴的命令是否已激活。
 * @param ready 轴反馈的就绪状态。
 * @param synced 轴的同步标志，同步成功时置为 true。
 * @param actual 轴的实测角度，单位为 °。
 * @param target 轴的目标角度引用，同步成功时写入实测角度。
 * @return 更新目标和同步标志后返回 true，跳过同步时返回 false。
 */
bool syncAxis(bool active, bool ready, bool &synced, float actual, float &target) {
    if (active || !ready || synced) {
        return false;
    }
    target = actual;
    synced = true;
    return true;
}

/**
 * @brief 激活已同步的升降或翻转轴，并累加本帧的角度增量。
 *
 * @param synced 轴是否已完成初始同步。
 * @param active 轴的命令激活标志，更新时置为 true。
 * @param target 轴的目标角度引用，单位为 °。
 * @param delta 本帧带方向的目标角度增量，单位为 °。
 * @return 完成更新时返回 true，轴尚未同步时返回 false。
 */
bool moveAxis(bool synced, bool &active, float &target, float delta) {
    if (!synced) {
        return false;
    }
    active = true;
    target += delta;
    return true;
}

/**
 * @brief 根据手动增量更新单爪的夹取目标和张开标志。
 *
 * @param synced 夹取轴是否已完成初始同步。
 * @param cmd 待更新的单爪命令，包含夹取目标、激活和张开标志。
 * @param feedback 该爪的实测夹取角度、就绪和夹持状态。
 * @param delta_deg 本帧目标角度增量，负值张开，正值合拢，单位为 °。
 * @param min_deg 夹取目标角度下限，单位为 °。
 * @param max_deg 夹取目标角度上限，单位为 °。
 *
 * @note 处于非 TRACKING 状态时，用实测角度重设目标，收到张开请求才继续累加增量。
 */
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
/**
 * @brief 中止自动动作时，用当前位置重设轴目标。
 *
 * @param ready 轴反馈的就绪状态，用于更新激活和同步标志。
 * @param actual 轴的实测角度，单位为 °。
 * @param active 待更新的轴命令激活标志。
 * @param synced 待更新的轴同步标志。
 * @param target 待写入实测角度的目标引用，单位为 °。
 */
void holdAxis(bool ready, float actual, bool &active, bool &synced, float &target) {
    target = actual;
    active = ready;
    synced = ready;
}

/**
 * @brief 判断实测角度是否落在目标角度的容差范围内。
 *
 * @param actual 实测角度，单位为 °。
 * @param target 目标角度，单位为 °。
 * @param tolerance 允许的绝对角度误差，单位为 °。
 * @return 绝对误差小于或等于容差时返回 true，否则返回 false。
 */
bool reached(float actual, float target, float tolerance) {
    return std::abs(actual - target) <= tolerance;
}

/**
 * @brief 检查下档自动流程所需的五个轴是否就绪。
 *
 * @param feedback 双爪反馈，用于读取外爪翻转、夹取以及内爪全部三轴的就绪状态。
 * @return 所需的五个轴都就绪时返回 true，否则返回 false。
 */
bool downSequenceReady(const pub_claw_state &feedback) {
    return feedback.claw1.rotate_ready && feedback.claw1.grip_ready &&
           feedback.claw2.rise_ready && feedback.claw2.rotate_ready &&
           feedback.claw2.grip_ready;
}

/**
 * @brief 检查上档自动流程所需的六个轴是否就绪。
 *
 * @param feedback 双爪反馈，用于读取外爪和内爪各轴的就绪状态。
 * @return 外爪升降就绪且下档流程所需的五个轴也就绪时返回 true，否则返回 false。
 */
bool upSequenceReady(const pub_claw_state &feedback) {
    return feedback.claw1.rise_ready && downSequenceReady(feedback);
}

/**
 * @brief 计算本帧的斜坡目标，同时限制每帧步长和运动方向上的目标领先量。
 *
 * @param command 当前保存的目标角度，单位为 °。
 * @param actual 本帧实测角度，单位为 °。
 * @param end 本次动作的终点角度，单位为 °。
 * @param max_rate_deg_s 目标角度的最大变化率，单位为 °/s。
 * @param max_lead_deg 沿运动方向的目标领先阈值，单位为 °。
 * @param dt_s 本次更新的时间间隔，单位为 s。
 * @return 本帧的新目标角度，单位为 °。剩余距离小于或等于允许步长时直接返回终点。
 *
 * @note 目标领先量达到阈值时暂停推进，等待实测位置追上。
 */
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
/**
 * @brief 更新单爪的自动合拢指令。
 *
 * @param cmd 待更新的单爪命令，包含夹取目标、激活和张开标志。
 * @param actual 该爪当前的实测夹取角度和夹持状态。
 * @param min_deg 夹取目标角度下限，单位为 °。
 * @param max_deg 夹取目标角度上限，也是自动合拢斜坡的终点，单位为 °。
 * @param dt_s 本次更新的时间间隔，单位为 s。
 *
 * @note 跟踪中向闭合上限推进目标，进入夹持或等待释放状态后将目标重设为限幅后的实测角度。
 */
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

/**
 * @brief 用反馈同步外爪和内爪尚未初始化的轴目标。
 *
 * @param feedback 双爪最新反馈，包含各轴的实测角度和就绪标志。
 *
 * @note 同步成功后对翻转和夹取目标做限幅。
 */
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

/**
 * @brief 根据遥控帧和夹爪反馈更新手动或自动控制，并生成本帧双爪命令。
 *
 * @param rc 当前遥控数据，包含在线状态、开关档位和摇杆值。
 * @param feedback 双爪最新反馈，用于检查就绪、到位及夹持状态。
 * @param dt_s 本次更新的时间间隔，单位为 s。
 * @param now_ms 当前毫秒时间，用于步骤判稳、等待和超时。
 * @return 本帧要发布的双爪控制命令。
 */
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

/**
 * @brief 在 swA 允许手动控制时，按 swB 选爪并用摇杆更新各轴目标。
 *
 * @param rc 当前遥控数据，包含手动开关、选爪档位和三个摇杆轴的值。
 * @param feedback 双爪反馈，用于处理夹取轴的就绪、实测角度和夹持状态。
 * @param dt_s 本次更新的时间间隔，单位为 s，用于把角速度换算成角度增量。
 */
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

/**
 * @brief 初始化所选自动流程的轴目标，并进入第一步。
 *
 * @param sequence 要启动的自动流程，取 Down 或 Up。
 * @param feedback 启动时刻的双爪反馈，为相关轴提供初始目标角度。
 * @param now_ms 当前毫秒时间，用于初始化首步计时。
 */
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

/**
 * @brief 中止当前自动流程，并用实测位置重设相关轴的目标。
 *
 * @param feedback 当前双爪反馈，用于回写目标角度和更新各轴的激活、同步标志。
 *
 * @note 上档流程中止时额外重设外爪升降目标，最终步骤置为 Aborted。
 */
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

/**
 * @brief 执行当前自动步骤，更新目标并按反馈条件决定是否切换步骤。
 *
 * @param feedback 本帧双爪反馈，用于读取轴位置和夹持状态。
 * @param dt_s 本次更新的时间间隔，单位为 s，用于推进斜坡目标。
 * @param now_ms 当前毫秒时间，用于判稳、延时和初始化下一步。
 */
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

/**
 * @brief 判断自动状态机当前是否处于动作步骤。
 *
 * @return 执行自动动作步骤时返回 true，处于 Idle、Complete 或 Aborted 时返回 false。
 */
bool ClawControl::running() const {
    return step_ != Step::Idle && step_ != Step::Complete && step_ != Step::Aborted;
}

/**
 * @brief 切换到指定步骤，并重置该步骤的超时、判稳和等待计时。
 *
 * @param step 要进入的步骤。
 * @param now_ms 当前毫秒时间，用作新步骤的计时基准。
 */
void ClawControl::enter(Step step, uint32_t now_ms) {
    step_ = step;
    step_started_ms_ = now_ms;
    last_outside_tolerance_ms_ = now_ms;
    step_settled_ = false;
    step_settled_ms_ = now_ms;
}

/**
 * @brief 判断当前步骤是否达到判稳时间。
 *
 * @param in_tolerance 本帧到位条件是否成立，为 false 时刷新判稳基准。
 * @param now_ms 当前毫秒时间。
 * @return 条件成立且距入步或最近一次条件不成立已满 kSettleMs 时返回 true。
 */
bool ClawControl::settled(bool in_tolerance, uint32_t now_ms) {
    if (!in_tolerance) {
        last_outside_tolerance_ms_ = now_ms;
        return false;
    }
    return now_ms - last_outside_tolerance_ms_ >= kSettleMs;
}

/**
 * @brief 首次判稳后锁存到位状态，等待指定时间再允许换步。
 *
 * @param in_tolerance 本帧到位条件，供首次判稳使用。
 * @param delay_ms 首次判稳后还需等待的时间，单位为 ms。
 * @param now_ms 当前毫秒时间。
 * @return 已锁存到位且额外等待时间已满时返回 true，否则返回 false。
 *
 * @note 锁存后，后续的到位条件变化不会重新开始计时。
 */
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
