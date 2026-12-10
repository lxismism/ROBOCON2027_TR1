#pragma once

#include "topic_pool.hpp"

class ClawControl {
public:
    void observeFeedback(const pub_claw_state &feedback);
    pub_claw_cmd update(const pub_rc_data &rc, const pub_claw_state &feedback,
                        float dt_s, uint32_t now_ms);

private:
    enum class Sequence : uint8_t {
        None,
        Down,
        Up,
    };

    enum class Step : uint8_t {
        Idle,                 //空闲
        PositionOuter,        //外夹爪的高擎0度，灵族-150
        LiftTo430,            // 内侧 3508 到 430°
        RotateInner,          // 内侧高擎转到抬升姿态
        LiftTo1100,           // 内侧 3508 到 1100°
        ReturnInner,          // 内侧高擎转回 0°
        OpenInner,            // 内侧夹爪张开到 -200°
        CloseBoth,            // 双夹爪闭合直到夹紧物体
        LiftInnerTo1190,      // 内侧 3508 到 1190°
        LowerOuterToMinus85,  // 外侧 3508 到 -85°
        RotateInnerTo20,      // 内侧高擎先转到 20°
        RotateOuterToMinus20, // 外侧高擎再转到 -20°
        Complete,             //完成
        Aborted,              //终止
    };

    struct AxisSync {
        bool rise{};
        bool rotate{};
        bool grip{};
    };

    //处理摇杆
    void updateManual(const pub_rc_data &rc, const pub_claw_state &feedback, float dt_s);
    //判断是否在运行中
    bool running() const;
    //判断是否到达目标位置
    bool settled(bool in_tolerance, uint32_t now_ms);
    //到达目标位置后等待指定间隔再进入下一步
    bool readyToAdvance(bool in_tolerance, uint32_t delay_ms, uint32_t now_ms);
    //切换步骤
    void enter(Step step, uint32_t now_ms);
    //启动
    void start(Sequence sequence, const pub_claw_state &feedback, uint32_t now_ms);
    //终止
    void abort(const pub_claw_state &feedback);
    void runStep(const pub_claw_state &feedback, float dt_s, uint32_t now_ms);

    //命令
    pub_claw_cmd command_{};
    //外侧夹爪的状态
    AxisSync outer_sync_{};
    //内侧夹爪的状态
    AxisSync inner_sync_{};
    //当前序列
    Sequence sequence_{Sequence::None};
    //当前步骤
    Step step_{Step::Idle};
    //记录拨杆是否已为下一次进入相应档位做好触发准备
    bool swc_down_armed_{false};
    bool swc_up_armed_{false};
    //是否已经确认到位并进入额外等待阶段
    bool step_settled_{false};
    //记录本步开始、最近一次条件不满足、首次确认到位的时间
    uint32_t step_started_ms_{};
    uint32_t step_settled_ms_{};
    uint32_t last_outside_tolerance_ms_{};
};
