#pragma once

#include "topic_pool.hpp"
#include <iterator>
#include <type_traits>

// 描述动作，不直接操作电机。角度均为绝对输出轴角度，机械角接口另标。
namespace claw {
enum class Unit : uint8_t { 
    Outer,//外夹爪即claw1
    Inner,//内夹爪即claw2
    Middle,//中间夹爪即middle
    Tail
};
//原子操作类型
enum class Op : uint8_t { 
    None, 
    Rise, 
    Rotate, 
    Open, 
    Close, 
    GripTo,
    OpenAtOrBelow
};
struct Stage;
//单轴动作
struct Move {
    Unit unit{};    //目标对象
    Op op{};        //操作类型
    GripProfile profile{};
    float deg{};    //目标角度
    constexpr Move() = default;
    constexpr Move(Unit u, Op operation, float target = 0, GripProfile params = GripProfile::Default)
        : unit(u), op(operation), profile(params), deg(target) {}
    constexpr Stage wait(uint32_t ms) const;//等待ms毫秒
};
//多轴动作
struct Stage {
    Move moves[4]{};
    uint32_t dwell_ms{};//等待ms毫秒
    constexpr Stage(Move a, Move b = {}, Move c = {}, Move d = {}) : moves{a, b, c, d} {}
    constexpr Stage wait(uint32_t ms) const {
        auto stage = *this;
        stage.dwell_ms = ms;
        return stage;
    }
};
constexpr Stage Move::wait(uint32_t ms) const { 
    return Stage(*this).wait(ms); 
}
//辅助函数，把 2~4 个单轴动作组合成并行 Stage
constexpr Stage parallel(Move a, Move b, Move c = {}, Move d = {}) {
    return {a, b, c, d};
}
//轻量基类
struct Axes {
    Unit unit;//哪个机构对象
    const ClawUnitState &state(const pub_claw_state &fb) const {
        return unit == Unit::Outer ? fb.claw1 : unit == Unit::Inner ? fb.claw2 : fb.middle;
    }
    //三轴检查
    bool isReady(const pub_claw_state &fb) const {
        const auto &f = state(fb);
        return f.rise_ready && f.rotate_ready && f.grip_ready;
    }
    // 位置到位与 close() 的夹持确认分开判断。
    constexpr Move gripTo(float deg) const { return {unit, Op::GripTo, deg}; }
    //动作构造器
    constexpr Move riseTo(float deg) const { 
        return {unit, Op::Rise, deg}; 
    }
    constexpr Move rotateTo(float deg) const { 
        return {unit, Op::Rotate, deg}; 
    }
};
//夹取电机的聚合体
struct Gripper : Axes {
    bool isHolding(const pub_claw_state &fb) const {
        const auto &f = state(fb);
        return f.grip_ready && f.grip_hold_state == GripHoldState::HOLDING;
    }
    //开关动作构造器
    constexpr Move open() const { 
        return {unit, Op::Open}; 
    }
    // 同步旋转时，实测角度首次小于等于阈值才张开。
    constexpr Move openAtOrBelow(float rotate_deg) const {
        return {unit, Op::OpenAtOrBelow, rotate_deg};
    }
    constexpr Move close(GripProfile profile = GripProfile::Default) const {
        return {unit, Op::Close, 0, profile};
    }
};
//中爪运动常量
inline constexpr float gearRatio = 3.0f;
inline constexpr float flipHeight = -433.0f;
struct Middle : Axes {
    constexpr Move rotateMechanicalTo(float deg) const { 
        return rotateTo(deg * gearRatio); 
    }
};
inline constexpr Gripper outer{{Unit::Outer}}, inner{{Unit::Inner}};
inline constexpr Middle middle{{Unit::Middle}};

struct Tail {
    // Route through Middle so conflicting moves share a single physical axis bit.
    constexpr Move riseTo(float deg) const { return middle.riseTo(deg); }
    constexpr Move gripTo(float deg) const { return {Unit::Tail, Op::GripTo, deg}; }
    constexpr Move open() const { return {Unit::Tail, Op::Open}; }
    constexpr Move close() const { return {Unit::Tail, Op::Close}; }
    bool isHolding(const pub_claw_state &fb) const {
        return fb.tail.grip_ready && fb.tail.grip_hold_state == GripHoldState::HOLDING;
    }
    const ClawUnitState &state(const pub_claw_state &fb) const { return fb.tail; }
    bool isReady(const pub_claw_state &fb) const { return fb.middle.rise_ready && fb.tail.grip_ready; }
};
inline constexpr Tail tail{};

// 仅允许引用静态数组，防止下一周期使用已失效的局部步骤表。
class Plan {
    constexpr Plan(const Stage *data, unsigned size) : stages(data), count(size) {}
public:
    const Stage *const stages;
    const unsigned count;
    template<auto &table> static constexpr Plan from() {
        static_assert(std::size(table) > 0 && std::is_const_v<std::remove_reference_t<decltype(table[0])>>);
        return {table, std::size(table)};
    }
};
template<auto &table> inline constexpr Plan plan = Plan::from<table>();
} // namespace claw

class ClawControl {
public:
    //反馈超时
    static constexpr uint32_t kFeedbackTimeoutMs = 20U; // 夹爪任务每 5 ms 发布一次
    //高层类型动作
    enum class Action : uint8_t { 
        None, 
        Down, //启动
        Up,   //夹大地方块
        SkyFlip, //天空块翻转
        Custom 
    };
    enum class ActionStatus : uint8_t { 
        Idle, //空闲
        Running, //运行中
        Complete, //完成
        Failed, //失败
        Cancelled 
    };

    //仅由 controlTask 调用。启动只登记请求，下一周期检查反馈并执行。
    //三个启动动作的重载，分别是这个预设动作，plan多步表和单步表
    bool startAction(Action action);
    bool startAction(claw::Plan plan);
    bool startAction(const claw::Stage &stage);
    //检查是否匹配当前动作的三个重载函数
    bool matches(Action action) const { 
        return action != Action::Custom && action_ == action; 
    }
    bool matches(claw::Plan plan) const { return action_ == Action::Custom && stages_ == plan.stages; }
    bool matches(const claw::Stage &stage) const;
    bool isBusy() const { 
        return action_status_ == ActionStatus::Running; 
    }
    bool isComplete() const { 
        return action_status_ == ActionStatus::Complete; 
    }
    unsigned stageIndex() const { 
        return stage_index_; 
    }
    Action currentAction() const { 
        return action_; 
    }
    ActionStatus actionStatus() const { 
        return action_status_; 
    }
    void cancelAction(const pub_claw_state &feedback);
    void resetAction();

    enum class SkyFlipResult : uint8_t {
        Moving, 
        Complete,
        NotReady, 
        Uncalibrated, 
        OutOfRange, 
        TimedOut, 
        Lifting,
    };

    void observeFeedback(const pub_claw_state &feedback);
    struct Input {
        bool new_rc; // 是否有新的RC数据
        float rc_dt; // RC数据的时间间隔
        bool selected;// 是否选择了当前动作
        bool trigger; //是否触发KFS请求
        uint32_t feedback_age_ms; //反馈距今时长
        const pub_kfs_status *reply;//指向本周期收到的视觉回复指针
        bool down_press{}; // 本帧分配给 Down 的 E 按下沿，不能跨帧保留
    };
    // 每个控制周期调用，返回是否需要发布夹爪命令。
    bool tick(const Input &input, const pub_rc_data &rc, const pub_claw_state &feedback,
                       float dt_s, uint32_t now_ms, bool (*send_request)());
    const pub_claw_cmd &command() const { return command_; }

private:
    void setAutomatic(bool automatic, const pub_claw_state &feedback);
    void update(const pub_rc_data &rc, const pub_claw_state &feedback, float dt_s, uint32_t now_ms, bool down_press);
    bool updateActions(const Input &input, const pub_rc_data &rc, const pub_claw_state &feedback,
                       float dt_s, uint32_t now_ms, bool (*send_request)());
    enum class KfsPhase : uint8_t { 
        Idle, 
        Waiting, 
        Turning, 
        DiscardReply, 
        Lifting,
    };
    enum class KfsResult : uint8_t {
        Idle, 
        Waiting, 
        LeftBlue, 
        RightBlue, 
        AlreadyBlue, 
        NoFlipRequired,
        NoResponse, 
        VisionTimeout, 
        InvalidReply, 
        NotReady, 
        SendFailed, 
        Cancelled,
        InvalidColor, 
        AlreadyRed, 
        FullRed, 
        FullBlue,
    };

    struct KfsState {
        KfsPhase phase{KfsPhase::Idle};
        volatile KfsResult result{KfsResult::Idle};
        volatile SkyFlipResult motion_result{SkyFlipResult::NotReady};
        uint8_t target_color{};
        volatile uint8_t last_reply{};
        uint32_t request_ms{};
        float rotate_target_deg{};
        uint32_t step_started_ms{};
        bool settling{};
        uint32_t settle_start_ms{};
    };

    bool updateKfs(const Input &input, const pub_rc_data &rc, const ClawUnitState &feedback,
                   float dt_s, uint32_t now_ms, bool (*send_request)());
    void advanceSequence(const pub_claw_state &feedback, float dt_s, uint32_t now_ms, bool down_press);
    bool kfsActive() const;
    void finishKfsRun(const ClawUnitState &feedback, KfsResult result, KfsPhase next = KfsPhase::Idle);
    void handleKfsReply(const ClawUnitState &feedback, uint8_t status, uint32_t now_ms);
    static bool skyBlockReady(const ClawUnitState &feedback);
    void holdSkyBlock(const ClawUnitState &feedback);
    void releaseSkyBlock(const ClawUnitState &feedback, bool completed);
    SkyFlipResult advanceSkyFlip(const ClawUnitState &feedback, float dt_s,
                                 uint32_t now_ms);
    bool skySettled(bool at_target, uint32_t now_ms);

    enum class Step : uint8_t { Idle, Running, Complete, Aborted, WaitingForE };
    bool loadPlan(Action action, const claw::Stage *stages, unsigned count);
    bool runMove(claw::Move move, const pub_claw_state &feedback, float dt_s);
    void captureAxes(const pub_claw_state &feedback, unsigned mask);
    const claw::Stage *stages_{};
    claw::Stage single_{claw::Move{}};
    unsigned stage_count_{};
    unsigned axes_{};
    unsigned holding_{};
    unsigned triggered_open_{}; // 当前步骤已触发的张开轴，避免反馈抖动重复触发
    unsigned touched_{};

    struct AxisSync {
        bool rise{};
        bool rotate{};
        bool grip{};
    };

    //处理摇杆
    void updateManual(const pub_rc_data &rc, const pub_claw_state &feedback, float dt_s);
    //判断是否在运行中
    bool running() const;
    //终止
    void abort(const pub_claw_state &feedback);

    //命令
    pub_claw_cmd command_{};
    //外侧夹爪的状态
    AxisSync outer_sync_{};
    //内侧夹爪的状态
    AxisSync inner_sync_{};
    bool automatic_{};
    Action action_{Action::None};
    ActionStatus action_status_{ActionStatus::Idle};
    //当前步骤
    Step step_{Step::Idle};
    //记录拨杆是否已为下一次进入相应档位做好触发准备
    bool swc_down_armed_{false};
    bool swc_up_armed_{false};
    bool tail_centered_{};
    bool middle_rc_online_{false};
    KfsState kfs_{};
    unsigned stage_index_{};
    uint32_t step_started_ms_{};
    uint32_t last_outside_tolerance_ms_{};
};
