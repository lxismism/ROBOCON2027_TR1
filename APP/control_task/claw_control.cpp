#include "claw_control.hpp"

#include "claw_task.hpp"
#include "tail_grip.hpp"
#include "host_msgs.hpp"
#include "rm_pocket.hpp"
#include "math_utils.hpp"

#include <algorithm>
#include <cmath>
#include <cfloat>

namespace {
constexpr uint32_t kKfsReplyTimeoutMs = 3000U;
constexpr uint8_t kTargetRed = 1U;
constexpr uint8_t kTargetBlue = 2U;

constexpr float kSkyFlipMotorLimitDeg = 360.0f * claw::gearRatio;
constexpr float kSkyFlipRiseDeg = claw::flipHeight;
constexpr float kSkyFlipRiseToleranceDeg = 5.0f;
static_assert(claw::gearRatio > 0 && kSkyFlipRiseToleranceDeg > 0);

static bool kfsSticksCentered(const pub_rc_data &rc){
    return std::abs(static_cast<int>(rc.joyLHori) - RmPocket::kChannelValueMid) < RmPocket::kJoyDeadBand &&
           std::abs(static_cast<int>(rc.joyLVert) - RmPocket::kChannelValueMid) < RmPocket::kJoyDeadBand &&
           std::abs(static_cast<int>(rc.joyRVert) - RmPocket::kChannelValueMid) < RmPocket::kJoyDeadBand &&
           std::abs(static_cast<int>(rc.joyRHori) - RmPocket::kChannelValueMid) < RmPocket::kJoyDeadBand;
}

//升降速度限制
constexpr float kRiseStickSpeedDegS = 360.0f;
//旋转速度限制
constexpr float kRotateStickSpeedDegS = 180.0f;
//夹爪速度限制
constexpr float kGripStickSpeedDegS =360.0f;
//高擎限位
constexpr float kOuterRotateMinDeg = -180.0f;
constexpr float kOuterRotateMaxDeg = 180.0f;
//自动升降的最大推进速度
constexpr float kLiftMaxRateDegS = 720.0f;
//自动升降单独使用的目标领先上限（720 °/s ÷ 位置环 kp 20 = 36°，留余量取 50°）
constexpr float kLiftMaxLeadDeg = 50.0f;
//自动合爪等其他轴用 20° 作为目标沿运动方向领先实测位置的阈值。
constexpr float kMaxLeadDeg = 20.0f;
//升降的到位容差为 5°
constexpr float kLiftToleranceDeg = 5.0f;
//旋转和夹爪到位容差为 3°
constexpr float kAngleToleranceDeg = 3.0f;
//自动升降的等待时间
constexpr uint32_t kSettleMs = 80U;
constexpr uint32_t kStepTimeoutMs = 12000U;

// 将摇杆通道原值换算为带方向的目标角速度。
float stickSpeed(uint16_t raw, float max_speed_deg_s) {
    if (std::abs(static_cast<int>(raw) - RmPocket::kChannelValueMid) < RmPocket::kJoyDeadBand) {
        return 0.0f;
    }
    return math_utils::Map(static_cast<float>(raw), RmPocket::kChannelValueMin,
                          RmPocket::kChannelValueMax, -max_speed_deg_s, max_speed_deg_s);
}

// 用实测角度初始化已就绪、未激活且尚未同步的轴。
bool syncAxis(bool &active, bool ready, bool &synced, float actual, float &target) {
    if (!ready || !std::isfinite(actual)) {
        active = synced = false;
        return false;
    }
    if (active || synced) {
        return false;
    }
    target = actual;
    synced = true;
    return true;
}

// 激活已同步的升降或翻转轴，并累加本帧的角度增量。
bool moveAxis(bool synced, bool &active, float &target, float delta) {
    if (!synced) {
        return false;
    }
    active = true;
    target += delta;
    return true;
}

void moveMiddleAxis(bool ready, float actual, bool &active, float &target, float delta) {
    if (!ready || !std::isfinite(actual) || delta == 0.0f) {
        return;
    }
    const float start = active ? target : actual;
    target = std::clamp(start + delta, actual - kMaxLeadDeg, actual + kMaxLeadDeg);
    active = true;
}

// 根据手动增量更新单爪的夹取目标和张开标志。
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
// 判断实测角度是否落在目标角度的容差范围内。
bool reached(float actual, float target, float tolerance) {
    return std::abs(actual - target) <= tolerance;
}

// 计算本帧的斜坡目标，同时限制每帧步长和运动方向上的目标领先量。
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
// 更新单爪的自动合拢指令。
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

// Ozone 修改下一次请求的目标颜色，当前请求使用 kfs_.target_color。
volatile uint8_t kfs_target_color = kTargetBlue;

namespace {
using namespace claw;

// 每行一个步骤。并行动作全部到位后才判稳、计时和换步。
// 手动 SC 下档与全局 Action::Down 共用，每个步骤都需要一次新的 E 按下沿。
constexpr Stage down[] = {
    parallel(outer.open(), outer.rotateTo(0), inner.gripTo(claw2_limits::kGripMaxDeg), inner.rotateTo(-180)),
    outer.close(GripProfile::Down),
    parallel(outer.riseTo(-1200), outer.rotateTo(-90)),
    parallel(inner.rotateTo(-360), inner.openAtOrBelow(-300)),
    inner.close(GripProfile::Down),
    inner.riseTo(160),
    outer.riseTo(-580),
    parallel(outer.rotateTo(-180), middle.riseTo(-400)),
};
constexpr Stage up[] = {
    parallel(outer.close(GripProfile::Up), inner.close(GripProfile::Up)).wait(1000),
    inner.riseTo(1190).wait(1000),
    outer.riseTo(-85).wait(1000),
    inner.rotateTo(20).wait(1000),
    outer.rotateTo(-20),
};

// 每爪三个轴位，按升降、旋转、夹持排列。开、合占用同一轴。
constexpr unsigned riseBit = 1, rotateBit = 2, gripBit = 4;
constexpr unsigned bit(Unit u, unsigned axis) {
    return axis << (3U * static_cast<unsigned>(u));
}
constexpr unsigned axisOf(Move m) {
    return bit(m.unit, m.op == Op::Rise ? riseBit : m.op == Op::Rotate ? rotateBit : gripBit);
}
constexpr unsigned tailGrip = bit(Unit::Tail, gripBit);
constexpr unsigned midRise = bit(Unit::Middle, riseBit), midTurn = bit(Unit::Middle, rotateBit);

struct Limits {
    float turnMin, turnMax, gripMin, gripMax;
};
//限位表
constexpr Limits limits[] = {
    {kOuterRotateMinDeg, kOuterRotateMaxDeg, claw1_limits::kGripMinDeg, claw1_limits::kGripMaxDeg},
    {claw2_limits::kRotateMinDeg, claw2_limits::kRotateMaxDeg, claw2_limits::kGripMinDeg, claw2_limits::kGripMaxDeg},
    {-kSkyFlipMotorLimitDeg, kSkyFlipMotorLimitDeg, middle_claw_limits::kGripMinDeg, middle_claw_limits::kGripMaxDeg},
};

template<class T>
auto &unitOf(T &data, Unit u) {
    return u == Unit::Outer ? data.claw1 : u == Unit::Inner ? data.claw2 : data.middle;
}
//编译期/运行期动作表合法性校验函数
//启动前检查整张表，避免执行到一半才发现后续目标越界。
constexpr unsigned validate(const Stage *stages, unsigned count) {
    unsigned axes = 0;
    for (unsigned i = 0; i < count; ++i) {
        const auto &stage = stages[i];
        if (stage.dwell_ms >= kStepTimeoutMs - kSettleMs) return 0;
        unsigned used = 0;
        for (auto m : stage.moves) {
            if (m.op == Op::None) continue;
            if (m.unit == Unit::Tail) {
                if (used & tailGrip) return 0;
                if (m.op == Op::GripTo) {
                    if (!(m.deg >= tail_grip::open && m.deg <= tail_grip::closed)) return 0;
                } else if (m.op != Op::Open && m.op != Op::Close) return 0;
                used |= tailGrip;
                continue;
            }
            if (m.unit > Unit::Middle || m.op > Op::OpenAtOrBelow || !(m.deg >= -FLT_MAX && m.deg <= FLT_MAX)) return 0;
            const auto &l = limits[static_cast<unsigned>(m.unit)];
            if (m.op == Op::Rotate && (m.deg < l.turnMin || m.deg > l.turnMax)) return 0;
            if (m.op == Op::GripTo && (m.deg < l.gripMin || m.deg > l.gripMax)) return 0;
            if (m.unit == Unit::Middle && (m.op == Op::Open || m.op == Op::Close)) return 0;
            if (m.op == Op::OpenAtOrBelow) {
                if (m.unit == Unit::Middle || m.deg < l.turnMin || m.deg > l.turnMax) return 0;
                bool reachable = false;
                for (auto turn : stage.moves)
                    if (turn.unit == m.unit && turn.op == Op::Rotate && turn.deg <= m.deg) reachable = true;
                if (!reachable) return 0;
            }
            if (used & axisOf(m)) return 0;
            used |= axisOf(m);
        }
        if (!used || ((used & midTurn) && (used & midRise))) return 0;
        axes |= used;
    }
    return axes;
}
static_assert(validate(down, std::size(down)) && validate(up, std::size(up)));

bool axesReady(unsigned axes, const pub_claw_state &fb) {
    if ((axes & tailGrip) && (!fb.tail.grip_ready || !std::isfinite(fb.tail.grip_deg))) return false;
    for (Unit u : {Unit::Outer, Unit::Inner, Unit::Middle}) {
        const auto &f = unitOf(fb, u);
        if ((axes & bit(u, riseBit)) && (!f.rise_ready || !std::isfinite(f.rise_deg))) return false;
        if ((axes & bit(u, rotateBit)) && (!f.rotate_ready || !std::isfinite(f.rotate_deg))) return false;
        if ((axes & bit(u, gripBit)) && (!f.grip_ready || !std::isfinite(f.grip_deg))) return false;
    }
    return true;
}
} // namespace

//动作加载
bool ClawControl::loadPlan(Action action, const claw::Stage *stages, unsigned count) {
    const unsigned axes = validate(stages, count);
    if (!axes) return false;
    stages_ = stages;
    stage_count_ = count;
    axes_ = axes;
    triggered_open_ = touched_ = holding_ = stage_index_ = 0;
    step_ = action == Action::Down ? Step::WaitingForE : Step::Idle;
    action_ = action;
    action_status_ = ActionStatus::Running;
    return true;
}

bool ClawControl::startAction(Action action) {
    if (!automatic_ || action_status_ != ActionStatus::Idle) return false;
    if (action == Action::Down) return loadPlan(action, down, std::size(down));
    if (action == Action::Up) return loadPlan(action, up, std::size(up));
    if (action != Action::SkyFlip || kfs_.phase != KfsPhase::Idle) return false;
    action_ = action;
    action_status_ = ActionStatus::Running;
    return true;
}

bool ClawControl::startAction(claw::Plan plan) {
    return automatic_ && action_status_ == ActionStatus::Idle &&
           loadPlan(Action::Custom, plan.stages, plan.count);
}

bool ClawControl::startAction(const claw::Stage &stage) {
    if (!automatic_ || action_status_ != ActionStatus::Idle) return false;
    single_ = stage;
    return loadPlan(Action::Custom, &single_, 1);
}

bool ClawControl::matches(const claw::Stage &stage) const {
    if (action_ != Action::Custom || stages_ != &single_ || stage.dwell_ms != single_.dwell_ms) return false;
    for (unsigned i = 0; i < std::size(stage.moves); ++i) {
        const auto a = stage.moves[i], b = single_.moves[i];
        if (a.unit != b.unit || a.op != b.op || a.deg != b.deg || a.profile != b.profile) return false;
    }
    return true;
}

void ClawControl::cancelAction(const pub_claw_state &feedback) {
    if (action_status_ != ActionStatus::Running) return;
    if (running()) abort(feedback);
    if (kfsActive()) {
        const auto next = kfs_.phase == KfsPhase::Waiting ? KfsPhase::DiscardReply : KfsPhase::Idle;
        finishKfsRun(feedback.middle, KfsResult::Cancelled, next);
    }
    command_.claw1.grip_opening = command_.claw2.grip_opening = false;
    command_.outer_profile = command_.inner_profile = GripProfile::Default;
    action_status_ = ActionStatus::Cancelled;
}

void ClawControl::resetAction() {
    if (action_status_ == ActionStatus::Running) return;
    // 全局流程收尾后仍保持 Down 的位置指令，直到对应轴收到新动作。
    if (command_.outer_profile != GripProfile::Down) command_.outer_profile = GripProfile::Default;
    if (command_.inner_profile != GripProfile::Down) command_.inner_profile = GripProfile::Default;
    action_ = Action::None;
    action_status_ = ActionStatus::Idle;
    step_ = Step::Idle;
    stages_ = nullptr;
    stage_count_ = stage_index_ = 0;
    // 已取消的视觉请求仍需等待旧回复，不能清掉 DiscardReply。
}

void ClawControl::setAutomatic(bool automatic, const pub_claw_state &feedback) {
    if (automatic_ == automatic) return;
    cancelAction(feedback);
    resetAction();
    automatic_ = automatic;
    swc_down_armed_ = swc_up_armed_ = false;
    command_.claw1.grip_opening = command_.claw2.grip_opening = false;
}

bool ClawControl::tick(const Input &input, const pub_rc_data &rc, const pub_claw_state &feedback,
                       float dt_s, uint32_t now_ms, bool (*send_request)()) {
    auto &tail = command_.tail;
    const bool expired = now_ms - tail.rc_ms >= TailGripCmd::timeout_ms;
    if (input.new_rc && rc.online) tail.rc_ms = now_ms;
    if (expired || !rc.online || !feedback.tail.grip_ready || input.feedback_age_ms >= kFeedbackTimeoutMs) {
        tail.grip_active = false;
        tail_centered_ = false;
        if (isBusy() && (axes_ & tailGrip)) {
            cancelAction(feedback);
            tail.grip_active = false;
            action_status_ = ActionStatus::Failed;
        }
    }
    if (rc.swA != RC_2_Pos_SW_State_t::DOWN || rc.swB != RC_3_Pos_SW_State_t::MIDDLE ||
        rc.swC != RC_3_Pos_SW_State_t::MIDDLE || rc.swD != RC_2_Pos_SW_State_t::UP || kfsActive())
        tail_centered_ = false;
    if (input.new_rc) setAutomatic(rc.online && rc.swD == RC_2_Pos_SW_State_t::DOWN, feedback);
    const bool publish = updateActions(input, rc, feedback, dt_s, now_ms, send_request);
    if (input.new_rc && !automatic_) update(rc, feedback, input.rc_dt, now_ms, input.down_press);
    if (!rc.online || input.feedback_age_ms >= kFeedbackTimeoutMs) command_.tail.grip_active = false;
    return input.new_rc || publish;
}

// 全局动作使用控制周期，手动 SC 流程仍使用遥控帧间隔。
bool ClawControl::updateActions(const Input &input, const pub_rc_data &rc,
                                const pub_claw_state &feedback, float dt_s, uint32_t now_ms,
                                bool (*send_request)()) {
    const bool active = automatic_ && isBusy();
    if (active && !rc.online) {
        cancelAction(feedback);
        return true;
    }
    if (!automatic_ && running() && input.feedback_age_ms >= kFeedbackTimeoutMs) {
        cancelAction(feedback);
        action_status_ = ActionStatus::Failed;
        return true;
    }
    // 没有视觉动作时无需反复检查摇杆、角度和视觉超时。
    if (kfs_.phase == KfsPhase::DiscardReply) {
        // 协议没有请求号，旧终态未到达前不接受新的视觉请求。
        if (input.reply) kfs_.phase = KfsPhase::Idle;
    } else if (kfsActive() || (!automatic_ && input.trigger) || (active && action_ == Action::SkyFlip)) {
        return updateKfs(input, rc, feedback.middle, dt_s, now_ms, send_request);
    }
    if (!active || action_ == Action::SkyFlip) return active;

    command_.claw1.grip_opening = command_.claw2.grip_opening = false;
    if (input.feedback_age_ms >= kFeedbackTimeoutMs) {
        if (running()) abort(feedback);
        action_status_ = ActionStatus::Failed;
    } else {
        advanceSequence(feedback, dt_s, now_ms, input.new_rc && input.down_press);
    }
    return true;
}

// 只同步流程涉及的轴，未参与的夹爪继续保持原来的命令。
void ClawControl::captureAxes(const pub_claw_state &feedback, unsigned mask) {
    if (mask & tailGrip) {
        command_.tail.grip_active = feedback.tail.grip_ready && std::isfinite(feedback.tail.grip_deg);
        command_.tail.intent = TailIntent::Position;
        if (command_.tail.grip_active) command_.tail.grip_deg = tail_grip::limit(feedback.tail.grip_deg);
    }
    for (auto u : {Unit::Outer, Unit::Inner, Unit::Middle}) {
        const auto &f = unitOf(feedback, u);
        auto &c = unitOf(command_, u);
        const auto &l = limits[static_cast<unsigned>(u)];
        if (mask & bit(u, riseBit)) {
            c.rise_active = f.rise_ready && std::isfinite(f.rise_deg);
            if (c.rise_active) c.rise_deg = f.rise_deg;
        }
        if (mask & bit(u, rotateBit)) {
            c.rotate_active = f.rotate_ready && std::isfinite(f.rotate_deg);
            if (c.rotate_active) c.rotate_deg = std::clamp(f.rotate_deg, l.turnMin, l.turnMax);
        }
        if (mask & bit(u, gripBit)) {
            c.grip_opening = false;
            c.grip_active = f.grip_ready && std::isfinite(f.grip_deg);
            if (c.grip_active) c.grip_deg = std::clamp(f.grip_deg, l.gripMin, l.gripMax);
        }
    }
}

void ClawControl::abort(const pub_claw_state &feedback) {
    captureAxes(feedback, touched_);
    command_.outer_profile = command_.inner_profile = GripProfile::Default;
    step_ = Step::Aborted;
}

void ClawControl::advanceSequence(const pub_claw_state &feedback, float dt_s, uint32_t now_ms,
                                  bool down_press) {
    const bool waiting = step_ == Step::WaitingForE;
    const auto &stage = stages_[stage_index_];
    const bool entering = step_ != Step::Running;
    unsigned current = 0;
    bool valid = axesReady(axes_ | ((axes_ & midTurn) ? midRise : 0), feedback);
    for (auto m : stage.moves) {
        if (m.op == Op::None) continue;
        if (m.op == Op::OpenAtOrBelow) {
            const float angle = unitOf(feedback, m.unit).rotate_deg;
            if (valid && (!waiting || down_press) && angle <= m.deg) triggered_open_ |= axisOf(m);
            if (!(triggered_open_ & axisOf(m))) continue;
        }
        current |= axisOf(m);
        if (m.op == Op::Open || m.op == Op::OpenAtOrBelow) holding_ &= ~axisOf(m);
        if (m.unit == Unit::Tail) {
            if constexpr (tail_grip::position_only) continue;
            const auto state = feedback.tail.grip_hold_state;
            if (m.op == Op::GripTo && state != GripHoldState::TRACKING) valid = false;
            if (m.op == Op::Close && (state == GripHoldState::RELEASE_REQUIRED ||
                feedback.tail.grip_deg >= tail_grip::closed)) valid = false;
            continue;
        }
        if (m.op == Op::GripTo && (m.unit == Unit::Outer || m.unit == Unit::Inner) &&
            unitOf(feedback, m.unit).grip_hold_state != GripHoldState::TRACKING) valid = false;
        if (m.op == Op::Close && unitOf(feedback, m.unit).grip_hold_state == GripHoldState::RELEASE_REQUIRED)
            valid = false;
    }
    for (auto u : {Unit::Outer, Unit::Inner}) {
        const auto profile = u == Unit::Outer ? command_.outer_profile : command_.inner_profile;
        if (profile == GripProfile::Down && (touched_ & bit(u, gripBit)) &&
            unitOf(feedback, u).grip_hold_state == GripHoldState::RELEASE_REQUIRED &&
            !unitOf(command_, u).grip_opening && !(current & bit(u, gripBit))) valid = false;
        if ((holding_ & bit(u, gripBit)) && unitOf(feedback, u).grip_hold_state != GripHoldState::HOLDING)
            valid = false;
    }
    if ((holding_ & tailGrip) && !claw::tail.isHolding(feedback)) valid = false;
    if (current & midTurn) {
        const auto &f = feedback.middle;
        valid &= reached(f.rise_deg, kSkyFlipRiseDeg, kSkyFlipRiseToleranceDeg) &&
                 std::abs(f.rotate_deg) <= kSkyFlipMotorLimitDeg;
        current |= midRise; // 旋转期间保持安全高度
    }
    if (!valid || (!entering && now_ms - step_started_ms_ >= kStepTimeoutMs)) {
        abort(feedback);
        action_status_ = ActionStatus::Failed;
        return;
    }
    // 等待不占动作超时，仍检查掉线与已夹持方块的滑脱。运动中按 E 不排队。
    if (waiting && !down_press) return;
    if (entering) {
        step_ = Step::Running;
        step_started_ms_ = last_outside_tolerance_ms_ = now_ms;
        // Up 保持原起始姿态。Down 仅在首次用到某轴时接管该轴。
        if (action_ == Action::Up) current |= axes_;
    }
    if (current & ~touched_) {
        captureAxes(feedback, current & ~touched_);
        touched_ |= current;
    }
    // 每个并行轴都要更新，不能用短路求值跳过未到位轴之后的动作。
    bool settled = true;
    for (auto move : stage.moves) {
        if (move.op != Op::None) settled &= runMove(move, feedback, dt_s);
    }
    if (!settled) last_outside_tolerance_ms_ = now_ms;
    if (!settled || now_ms - last_outside_tolerance_ms_ < kSettleMs + stage.dwell_ms) return;

    for (auto move : stage.moves)
        if (move.op == Op::Close && move.profile != GripProfile::Down &&
            (move.unit != Unit::Tail || !tail_grip::position_only)) holding_ |= axisOf(move);
    if (stage_index_ + 1 < stage_count_) {
        ++stage_index_;
        triggered_open_ = 0;
        if (action_ == Action::Down) {
            step_ = Step::WaitingForE;
            command_.claw1.grip_opening = command_.claw2.grip_opening = false;
        } else {
            step_started_ms_ = last_outside_tolerance_ms_ = now_ms;
        }
    } else {
        command_.claw1.grip_opening = command_.claw2.grip_opening = false;
        step_ = Step::Complete;
        action_status_ = ActionStatus::Complete;
    }
}

bool ClawControl::runMove(claw::Move m, const pub_claw_state &feedback, float dt_s) {
    if (m.unit == Unit::Tail) {
        auto &cmd = command_.tail;
        const float actual = feedback.tail.grip_deg;
        const auto intent = m.op == Op::Close ? TailIntent::Close :
                            m.op == Op::Open ? TailIntent::Open : TailIntent::Position;
        if (cmd.intent != intent) cmd.grip_deg = tail_grip::limit(actual);
        cmd.intent = intent;
        const bool wait_for_hold = !tail_grip::position_only && m.op == Op::Close;
        if (wait_for_hold && claw::tail.isHolding(feedback)) {
            cmd.grip_deg = tail_grip::limit(actual);
            return true;
        }
        const float end = m.op == Op::Close ? tail_grip::closed : m.op == Op::Open ? tail_grip::open : m.deg;
        cmd.grip_deg = nextRampTarget(cmd.grip_deg, actual, end, tail_grip::speed_deg_s, kMaxLeadDeg, dt_s);
        return !wait_for_hold && feedback.tail.grip_hold_state == GripHoldState::TRACKING &&
               cmd.grip_deg == end && reached(actual, end, kAngleToleranceDeg);
    }
    const auto &f = unitOf(feedback, m.unit);
    auto &c = unitOf(command_, m.unit);
    const auto &l = limits[static_cast<unsigned>(m.unit)];
    auto &profile = m.unit == Unit::Outer ? command_.outer_profile : command_.inner_profile;
    switch (m.op) {
    case Op::Rise:
        c.rise_deg = nextRampTarget(c.rise_deg, f.rise_deg, m.deg, kLiftMaxRateDegS, kLiftMaxLeadDeg, dt_s);
        return c.rise_deg == m.deg && reached(f.rise_deg, m.deg, kLiftToleranceDeg);
    case Op::Rotate:
        c.rotate_deg = m.unit == Unit::Middle
            ? nextRampTarget(c.rotate_deg, f.rotate_deg, m.deg, kRotateStickSpeedDegS, kMaxLeadDeg, dt_s)
            : m.deg;
        return c.rotate_deg == m.deg && reached(f.rotate_deg, m.deg, kAngleToleranceDeg);
    case Op::OpenAtOrBelow:
        if (!(triggered_open_ & axisOf(m))) return false;
        [[fallthrough]];
    case Op::Open:
        profile = action_ == Action::Down ? GripProfile::Down : GripProfile::Default;
        c.grip_deg = l.gripMin;
        c.grip_opening = f.grip_deg >= l.gripMin || f.grip_hold_state != GripHoldState::TRACKING;
        return f.grip_hold_state == GripHoldState::TRACKING && reached(f.grip_deg, l.gripMin, kAngleToleranceDeg);
    case Op::Close:
        profile = m.profile;
        updateAutoGripClose(c, f, l.gripMin, l.gripMax, dt_s);
        // 方块可能挡住末端行程。仅确认位置斜坡完成，保留指令领先限制。
        if (profile == GripProfile::Down)
            return f.grip_hold_state == GripHoldState::TRACKING && c.grip_deg == l.gripMax &&
                   reached(f.grip_deg, l.gripMax, kMaxLeadDeg);
        return f.grip_hold_state == GripHoldState::HOLDING;
    case Op::GripTo:
        if (m.unit != Unit::Middle) profile = action_ == Action::Down ? GripProfile::Down : GripProfile::Default;
        c.grip_deg = nextRampTarget(c.grip_deg, f.grip_deg, m.deg, kGripStickSpeedDegS, kMaxLeadDeg, dt_s);
        return c.grip_deg == m.deg && reached(f.grip_deg, m.deg, kAngleToleranceDeg);
    default: return false;
    }
}

bool ClawControl::kfsActive() const {
    return kfs_.phase == KfsPhase::Waiting || kfs_.phase == KfsPhase::Lifting ||
           kfs_.phase == KfsPhase::Turning;
}

void ClawControl::finishKfsRun(const ClawUnitState &feedback, KfsResult result, KfsPhase next) {
    releaseSkyBlock(feedback,
        kfs_.motion_result == SkyFlipResult::Complete);
    kfs_.result = result;
    kfs_.phase = next;
    action_status_ = kfs_.motion_result == SkyFlipResult::Complete
        ? ActionStatus::Complete : ActionStatus::Failed;
}

void ClawControl::handleKfsReply(const ClawUnitState &feedback, uint8_t status, uint32_t now_ms) {
    using Reply = kfs_status::Status;
    const auto reply = static_cast<Reply>(status);
    kfs_.last_reply = status;
    float delta = 0; // 机械相对角，正值对应上推
    switch (reply) {
    case Reply::RightBlueLeftRed:
    case Reply::RightRedLeftBlue: {
        const bool right = reply == Reply::RightBlueLeftRed;
        kfs_.result = right ? KfsResult::RightBlue : KfsResult::LeftBlue;
        delta = (right == (kfs_.target_color == kTargetBlue)) ? -90.0f : 90.0f;
        break;
    }
    case Reply::FullRed:
    case Reply::FullBlue: {
        const bool red = reply == Reply::FullRed;
        if (kfs_.target_color == (red ? kTargetRed : kTargetBlue)) {
            kfs_.result = red ? KfsResult::AlreadyRed : KfsResult::AlreadyBlue;
        } else {
            kfs_.result = red ? KfsResult::FullRed : KfsResult::FullBlue;
            delta = 180.0f;
        }
        break;
    }
    case Reply::UpBlueDownRed:
    case Reply::UpRedDownBlue:
        kfs_.result = KfsResult::NoFlipRequired;
        break;
    case Reply::Timeout:    return finishKfsRun(feedback, KfsResult::VisionTimeout);
    case Reply::NoResponse: return finishKfsRun(feedback, KfsResult::NoResponse);
    default:                return finishKfsRun(feedback, KfsResult::InvalidReply);
    }
    const float target = feedback.rotate_deg + claw::gearRatio * delta;
    if (delta == 0.0f) {
        kfs_.motion_result = SkyFlipResult::Complete;
    } else if (std::abs(feedback.rotate_deg) > kSkyFlipMotorLimitDeg || std::abs(target) > kSkyFlipMotorLimitDeg) {
        kfs_.motion_result = SkyFlipResult::OutOfRange;
    } else if (!reached(feedback.rotate_deg, command_.middle.rotate_deg, kAngleToleranceDeg)) {
        kfs_.motion_result = SkyFlipResult::NotReady; // 识别期间姿态变动
    } else {
        holdSkyBlock(feedback);
        command_.middle.rise_active = true;
        kfs_.rotate_target_deg = target;
        kfs_.step_started_ms = now_ms;
        kfs_.settling = false;
        kfs_.phase = KfsPhase::Lifting;
        kfs_.motion_result = SkyFlipResult::Lifting;
        return;
    }
    finishKfsRun(feedback, kfs_.result);
}

bool ClawControl::updateKfs(const Input &input, const pub_rc_data &rc, const ClawUnitState &feedback,
                            float dt_s, uint32_t now_ms, bool (*send_request)()) {
    const bool enabled = automatic_ ? action_ == Action::SkyFlip && isBusy()
                                    : input.selected && kfsSticksCentered(rc);
    const bool ready = rc.online && enabled && input.feedback_age_ms < kFeedbackTimeoutMs && skyBlockReady(feedback);
    if (kfs_.phase == KfsPhase::Idle) {
        if (running() || !(automatic_ ? enabled : input.trigger)) return false;
        step_ = Step::Idle;
        stage_index_ = 0;
        action_ = Action::SkyFlip;
        action_status_ = ActionStatus::Failed;
        kfs_.last_reply = 0;
        kfs_.rotate_target_deg = feedback.rotate_deg;
        kfs_.motion_result = SkyFlipResult::NotReady;
        const uint8_t color = kfs_target_color;
        if (!ready) kfs_.result = KfsResult::NotReady;
        else if (color != kTargetRed && color != kTargetBlue) kfs_.result = KfsResult::InvalidColor;
        else if (!send_request || !send_request()) kfs_.result = KfsResult::SendFailed;
        else {
            kfs_.target_color = color;
            holdSkyBlock(feedback);
            kfs_.request_ms = now_ms;
            action_status_ = ActionStatus::Running;
            kfs_.result = KfsResult::Waiting;
            kfs_.phase = KfsPhase::Waiting;
        }
        return isBusy();
    }

    const bool waiting = kfs_.phase == KfsPhase::Waiting;
    if (!ready || (waiting && now_ms - kfs_.request_ms >= kKfsReplyTimeoutMs)) {
        kfs_.motion_result = SkyFlipResult::NotReady;
        finishKfsRun(feedback, ready ? KfsResult::VisionTimeout : KfsResult::Cancelled,
                     waiting && !input.reply ? KfsPhase::DiscardReply : KfsPhase::Idle);
        return true;
    }
    if (waiting) {
        if (!input.reply) return false;
        handleKfsReply(feedback, input.reply->status, now_ms);
        if (!kfsActive()) return true;
    }
    const auto result = advanceSkyFlip(feedback, dt_s, now_ms);
    kfs_.motion_result = result;
    if (result == SkyFlipResult::Moving) kfs_.phase = KfsPhase::Turning;
    else if (result != SkyFlipResult::Lifting) finishKfsRun(feedback, kfs_.result);
    return true;
}

bool ClawControl::skyBlockReady(const ClawUnitState &feedback) {
    return feedback.rise_ready && feedback.rotate_ready && feedback.grip_ready &&
           std::isfinite(feedback.rise_deg) && std::isfinite(feedback.rotate_deg) &&
           std::isfinite(feedback.grip_deg);
}

void ClawControl::holdSkyBlock(const ClawUnitState &feedback) {
    command_.middle.rise_deg = feedback.rise_deg;
    command_.middle.rotate_deg = feedback.rotate_deg;
}

void ClawControl::releaseSkyBlock(const ClawUnitState &feedback, bool completed) {
    if (completed) return; // 保留升降和翻转的最终目标，夹持指令始终不变
    if (feedback.rise_ready && std::isfinite(feedback.rise_deg)) {
        command_.middle.rise_deg = feedback.rise_deg;
    } else {
        command_.middle.rise_active = false;
    }
    if (feedback.rotate_ready && std::isfinite(feedback.rotate_deg)) {
        command_.middle.rotate_deg = feedback.rotate_deg;
    } else {
        command_.middle.rotate_active = false;
    }
}

bool ClawControl::skySettled(bool at_target, uint32_t now_ms) {
    if (!at_target) {
        kfs_.settling = false;
        return false;
    }
    if (!kfs_.settling) {
        kfs_.settle_start_ms = now_ms;
        kfs_.settling = true;
    }
    return now_ms - kfs_.settle_start_ms >= kSettleMs;
}

ClawControl::SkyFlipResult ClawControl::advanceSkyFlip(
    const ClawUnitState &feedback, float dt_s, uint32_t now_ms) {
    if (std::abs(feedback.rotate_deg) > kSkyFlipMotorLimitDeg) {
        return SkyFlipResult::OutOfRange;
    }
    if (now_ms - kfs_.step_started_ms >= kStepTimeoutMs) {
        return SkyFlipResult::TimedOut;
    }

    auto &middle = command_.middle;
    const bool at_height = reached(feedback.rise_deg, kSkyFlipRiseDeg, kSkyFlipRiseToleranceDeg);
    if (kfs_.phase == KfsPhase::Lifting) {
        // 升降时不推进翻转目标，防止方块姿态偏离识别时的位置。
        if (std::abs(feedback.rotate_deg - middle.rotate_deg) > kAngleToleranceDeg) {
            return SkyFlipResult::NotReady;
        }
        constexpr float height = kSkyFlipRiseDeg;
        middle.rise_deg = nextRampTarget(middle.rise_deg, feedback.rise_deg, height,
                                        kLiftMaxRateDegS, kMaxLeadDeg, std::clamp(dt_s, 0.0f, 0.02f));
        if (!skySettled(middle.rise_deg == height && at_height, now_ms)) {
            return SkyFlipResult::Lifting;
        }
        middle.rotate_active = true;
        kfs_.step_started_ms = now_ms;
        kfs_.settling = false;
        return SkyFlipResult::Moving;
    }
    if (!at_height) return SkyFlipResult::OutOfRange;
    middle.rotate_deg = nextRampTarget(middle.rotate_deg, feedback.rotate_deg,
                                      kfs_.rotate_target_deg, kRotateStickSpeedDegS,
                                      kMaxLeadDeg, std::clamp(dt_s, 0.0f, 0.02f));
    const bool turned = middle.rotate_deg == kfs_.rotate_target_deg &&
                        std::abs(feedback.rotate_deg - kfs_.rotate_target_deg) <= kAngleToleranceDeg;
    return skySettled(turned, now_ms)
        ? SkyFlipResult::Complete : SkyFlipResult::Moving;
}

// 用反馈同步外爪和内爪尚未初始化的轴目标。
void ClawControl::observeFeedback(const pub_claw_state &feedback) {
    if (!feedback.tail.grip_ready || !std::isfinite(feedback.tail.grip_deg)) {
        command_.tail.grip_active = false;
        tail_centered_ = false;
    }
    command_.middle.rise_active &= feedback.middle.rise_ready;
    command_.middle.rotate_active &= feedback.middle.rotate_ready;
    command_.middle.grip_active &= feedback.middle.grip_ready;
    for (auto u : {Unit::Outer, Unit::Inner}) {
        auto &sync = u == Unit::Outer ? outer_sync_ : inner_sync_;
        auto &c = unitOf(command_, u);
        const auto &f = unitOf(feedback, u);
        const auto &l = limits[static_cast<unsigned>(u)];
        syncAxis(c.rise_active, f.rise_ready, sync.rise, f.rise_deg, c.rise_deg);
        if (syncAxis(c.rotate_active, f.rotate_ready, sync.rotate, f.rotate_deg, c.rotate_deg))
            math_utils::Clamp(c.rotate_deg, l.turnMin, l.turnMax);
        if (syncAxis(c.grip_active, f.grip_ready, sync.grip, f.grip_deg, c.grip_deg))
            math_utils::Clamp(c.grip_deg, l.gripMin, l.gripMax);
    }
}

// 根据遥控帧和夹爪反馈更新手动或自动控制，并生成本帧双爪命令。
void ClawControl::update(const pub_rc_data &rc, const pub_claw_state &feedback,
                         float dt_s, uint32_t now_ms, bool down_press) {
    command_.claw1.grip_opening = false;
    command_.claw2.grip_opening = false;

    if (!rc.online && middle_rc_online_ && skyBlockReady(feedback.middle)) {
        auto &middle = command_.middle;
        middle.rise_deg = feedback.middle.rise_deg;
        middle.rotate_deg = feedback.middle.rotate_deg;
        middle.grip_deg = feedback.middle.grip_deg;
    }
    middle_rc_online_ = rc.online;

    const bool swc_down = rc.online && rc.swC == RC_3_Pos_SW_State_t::DOWN;
    const bool swc_up = rc.online && rc.swC == RC_3_Pos_SW_State_t::UP;
    const bool start_down = swc_down && (swc_down_armed_ || (down_press && step_ == Step::Idle));
    const bool start_up = swc_up && swc_up_armed_;
    swc_down_armed_ = rc.online && !swc_down;
    swc_up_armed_ = rc.online && !swc_up;

    if (kfsActive()) return;
    if (!swc_down && !swc_up) {
        if (running()) {
            cancelAction(feedback);
        } else {
            if (action_ != Action::SkyFlip) resetAction();
            if (rc.online) updateManual(rc, feedback, dt_s);
        }
        return;
    }

    const Action target = swc_down ? Action::Down : Action::Up;
    if (running() && action_ != target) cancelAction(feedback);
    if (start_down || start_up) {
        if (start_down) loadPlan(target, down, std::size(down));
        else loadPlan(target, up, std::size(up));
    }
    if (action_status_ == ActionStatus::Running) {
        advanceSequence(feedback, dt_s, now_ms, down_press);
    } else if (step_ == Step::Idle || step_ == Step::Aborted) {
        updateManual(rc, feedback, dt_s);
    }
}

// 在 swA 允许手动控制时，按 swB 选爪。手动档按住 swE 时联动外爪和内爪。
void ClawControl::updateManual(const pub_rc_data &rc, const pub_claw_state &feedback, float dt_s) {
    if (rc.swA != RC_2_Pos_SW_State_t::DOWN) {
        return;
    }

    const float rise_delta = stickSpeed(rc.joyLVert, kRiseStickSpeedDegS) * dt_s;
    const float rotate_delta = stickSpeed(rc.joyRVert, kRotateStickSpeedDegS) * dt_s;
    const float grip_delta = -stickSpeed(rc.joyRHori, kGripStickSpeedDegS) * dt_s;

    const bool move_both = rc.swD == RC_2_Pos_SW_State_t::UP &&
                           rc.swC == RC_3_Pos_SW_State_t::MIDDLE &&
                           rc.swE == RC_BTN_SW_State_t::PRESSED;
    if (!move_both && rc.swB == RC_3_Pos_SW_State_t::MIDDLE) {
        auto &middle = command_.middle;
        if (rc.swC == RC_3_Pos_SW_State_t::MIDDLE && rc.swD == RC_2_Pos_SW_State_t::UP &&
            feedback.tail.grip_ready) {
            const float speed = stickSpeed(rc.joyLHori, tail_grip::speed_deg_s);
            if (speed == 0.0f) tail_centered_ = true;
            if (tail_centered_ && speed != 0.0f) {
                auto &cmd = command_.tail;
                const auto &actual = feedback.tail;
                const bool opening = speed > 0.0f;
                const auto intent = opening ? TailIntent::Open : TailIntent::Close;
                if (opening || actual.grip_hold_state == GripHoldState::TRACKING) {
                    // Reverse from the measured position, discarding the previous position lead.
                    if (cmd.intent != intent) cmd.grip_deg = actual.grip_deg;
                    cmd.intent = intent;
                    moveMiddleAxis(true, actual.grip_deg, cmd.grip_active, cmd.grip_deg, -speed * dt_s);
                    cmd.grip_deg = tail_grip::limit(cmd.grip_deg);
                }
            }
        }
        const auto &actual = feedback.middle;
        moveMiddleAxis(actual.rise_ready, actual.rise_deg, middle.rise_active, middle.rise_deg, -rise_delta);
        moveMiddleAxis(actual.rotate_ready, actual.rotate_deg, middle.rotate_active, middle.rotate_deg, rotate_delta);
        if (middle.rotate_active && rotate_delta != 0.0f) {
            middle.rotate_deg = std::clamp(middle.rotate_deg,
                std::min(actual.rotate_deg, -kSkyFlipMotorLimitDeg),
                std::max(actual.rotate_deg, kSkyFlipMotorLimitDeg));
        }
        moveMiddleAxis(actual.grip_ready, actual.grip_deg, middle.grip_active, middle.grip_deg, -grip_delta);
        if (middle.grip_active) {
            middle.grip_deg = std::clamp(middle.grip_deg,
                std::min(actual.grip_deg, middle_claw_limits::kGripMinDeg),
                std::max(actual.grip_deg, middle_claw_limits::kGripMaxDeg));
        }
        return;
    }

    for (auto u : {Unit::Outer, Unit::Inner}) {
        const bool outside = u == Unit::Outer;
        const auto select = outside ? RC_3_Pos_SW_State_t::UP : RC_3_Pos_SW_State_t::DOWN;
        if (!move_both && rc.swB != select) continue;
        auto &c = unitOf(command_, u);
        const auto &sync = outside ? outer_sync_ : inner_sync_;
        const auto &l = limits[static_cast<unsigned>(u)];
        const float sign = outside ? -1.0f : 1.0f;
        moveAxis(sync.rise, c.rise_active, c.rise_deg, sign * rise_delta);
        if (moveAxis(sync.rotate, c.rotate_active, c.rotate_deg, sign * rotate_delta))
            math_utils::Clamp(c.rotate_deg, l.turnMin, l.turnMax);
        if (grip_delta != 0.0f)
            (outside ? command_.outer_profile : command_.inner_profile) = GripProfile::Default;
        moveGrip(sync.grip, c, unitOf(feedback, u), grip_delta, l.gripMin, l.gripMax);
    }
}

bool ClawControl::running() const {
    return step_ == Step::Running || step_ == Step::WaitingForE;
}
