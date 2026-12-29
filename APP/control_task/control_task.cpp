/**
 * @file control_task.cpp
 * @author lxlx (1729649497@qq.com)
 * @brief 
 * @version 0.1
 * @date 2026-10-29 2:03
 * 
 * @copyright Copyright (c) 2026
 * 
 */

#include "control_task.h"
#include "claw_control.hpp"
#include "rm_pocket.hpp"
#include "com_config.h"
#include "host_msgs.hpp"
#include "host_nav.hpp"
#include "math_utils.hpp"

#include "bsp_dwt.h"

#include "topics.hpp"
#include "topic_pool.hpp"

#include <cmath>

osThreadId_t Control_TaskHandle;

static TypedTopicSubscriber<pub_rc_data> rc_data_sub("rc_data", 8U);
static pub_rc_data rc_data_msg{};

static TypedTopicPublisher<pub_chassis_cmd> chassis_cmd_pub("chassis_cmd");
static pub_chassis_cmd chassis_cmd_msg{};
// static TypedTopicSubscriber<pub_chassis_FK_pose> chassis_FK_pose_sub("chassis_FK_pose", 8U);
// static pub_chassis_FK_pose chassis_FK_pose_msg{};
static TypedTopicSubscriber<pub_vision_pose> vision_pose_sub("vision_pose", 8U);
static pub_vision_pose vision_pose_msg{};
static TypedTopicSubscriber<pub_chassis_path_state> chassis_path_state_sub("chassis_path_state", 8U);
static pub_chassis_path_state chassis_path_state_msg{};
static TypedTopicSubscriber<pub_imu_data> imu_data_sub("imu_data", 8U);
static pub_imu_data imu_data_msg{};

static TypedTopicSubscriber<pub_kfs_status> kfs_status_sub("kfs_status", 8U);

static bool request_Kfs_Status(){
    return queue_empty_host_frame(kfs_status::request_id) != 0U;
}

static TypedTopicPublisher<pub_claw_cmd> claw_cmd_pub("claw_cmd");
static ClawControl claw_control{};
static TypedTopicSubscriber<pub_claw_state> claw_state_sub("claw_state", 8U);
static pub_claw_state claw_state_msg{};

uint32_t dwt_cnt{};
uint32_t rc_dwt_cnt{};        //记录上一次收到遥控器帧的时刻
bool rc_dt_inited{false};     //标记 rc_dwt_cnt 是否已经初始化过
//bool state_machine_block{false};

static constexpr pub_chassis_cmd Max_Chassis_cmds = {ControlMode::PURELY_MANUAL ,2.0f, 2.0f, 180.0f, ChassisPathId::SKY_AREA};

static constexpr float kChannelValueMin = static_cast<float>(RmPocket::kChannelValueMin);
static constexpr float kChannelValueMid = static_cast<float>(RmPocket::kChannelValueMid);
static constexpr float kChannelValueMax = static_cast<float>(RmPocket::kChannelValueMax);
static constexpr float kJoyDeadBand = static_cast<float>(RmPocket::kJoyDeadBand);

static constexpr float kMaxDt = 0.02f;
static uint32_t last_claw_feedback_ms{};
static bool claw_button_armed{};
static bool claw_button_claimed{};

static bool kfsCombinationSelected(const pub_rc_data &rc){
    return rc.online && rc.swD == RC_2_Pos_SW_State_t::UP &&
           rc.swA == RC_2_Pos_SW_State_t::DOWN &&
           rc.swB == RC_3_Pos_SW_State_t::MIDDLE &&
           rc.swC == RC_3_Pos_SW_State_t::MIDDLE;
}

static bool updateClawActions(bool new_rc, float dt_s, uint32_t now_ms, float rc_dt){
    const bool selected = kfsCombinationSelected(rc_data_msg);
    const bool pressed = rc_data_msg.swE == RC_BTN_SW_State_t::PRESSED;
    bool request = false;
    bool down_press = false;
    if (new_rc) {
        if (!rc_data_msg.online) {
            claw_button_armed = false;
        } else if (!pressed) {
            claw_button_armed = true;
            claw_button_claimed = false;
        } else if (claw_button_armed) {
            claw_button_armed = false;
            const bool manual_down = rc_data_msg.swD == RC_2_Pos_SW_State_t::UP &&
                                     rc_data_msg.swC == RC_3_Pos_SW_State_t::DOWN;
            const bool global_down = rc_data_msg.swD == RC_2_Pos_SW_State_t::DOWN &&
                                     claw_control.currentAction() == ClawControl::Action::Down &&
                                     claw_control.isBusy();
            down_press = manual_down || global_down;
            // 一次按键只归一个流程，松开后才能再次触发。
            claw_button_claimed = selected || down_press;
            request = selected;
        }
    }

    // 每次只允许一个在途请求。保留首条回复并清空本周期的多余帧。
    pub_kfs_status reply{};
    const bool received = kfs_status_sub.TryGet(&reply);
    if (received) {
        pub_kfs_status extra{};
        while (kfs_status_sub.TryGet(&extra)) {}
    }
    auto rc = rc_data_msg;
    if (claw_button_claimed || selected) rc.swE = RC_BTN_SW_State_t::RELEASED;
    const ClawControl::Input input{
        new_rc, rc_dt, selected, request, now_ms - last_claw_feedback_ms, received ? &reply : nullptr, down_press
    };
    return claw_control.tick(input, rc, claw_state_msg, dt_s, now_ms, request_Kfs_Status);
}

enum class GlobalState : uint8_t {
    READY,  
    MOVE_TO_SKY_AREA,       //去天空块区域
    PICK_SKY_BLOCK_1,         //拿第一个天空块
    PICK_SKY_BLOCK_2,         //拿第二个天空块
    MOVE_TO_CHANGE_AREA_1,  //去交换区
    PUT_DOWM_1,             //放下2天空
    MOVE_TO_GROUND_AREA_1,  //去大地块区域
    PICK_TWO_GROUND_BLOCK_1,  //拿2大地块
    MOVE_TO_CHANGE_AREA_2,  //去交换区
    PUT_DOWM_2,             //放下2大地
    MOVE_TO_GROUND_AREA_2,  //去大地块区域
    PICK_TWO_GROUND_BLOCK_2,  //拿2大地块
    MOVE_TO_CHANGE_AREA_3,  //去交换区
    PUT_DOWM_3,             //放下2大地
    MOVE_TO_BALL,           //去拿球
    PICK_BALL,              //夹球
    MOVE_TO_CHANGE_AREA_4,  //去交换区
    PUT_DOWM_BALL,          //放下球
    FINISHED,               // 任务完成
    FAULT,                  // 异常
};
static constexpr bool kClawEnable = true;   // 调试用：false = 屏蔽上身动作，只测底盘路径
static GlobalState global_state = GlobalState::READY;
static bool fine_tune_latch = false;   // 一段hermite路径跑完，进入摇杆微调
static bool path_armed = false;        // 是否已经看到新路径的 done=false，防止吃上一条路径的旧 done

static constexpr uint8_t kHostEstopRetryMax = 3U;
static bool host_vel_armed = false;                          // 手动门控武装：防上电/切档误触 + 推摇杆抢回锁存
static ControlMode last_published_chassis_mode = ControlMode::PURELY_MANUAL;
static uint8_t host_estop_retry = 0U;                        // 退出 HOST_VEL 时急停帧剩余重试次数
static bool host_nav_cmd_sent = false;                       // GlobalState 当前步骤是否已发送 0x07 目标
static bool host_nav_manual_override = false;                // GlobalState 当前步骤是否已被摇杆抢回微调



ControlMode control_mode = ControlMode::PURELY_MANUAL;
ControlMode last_control_mode = ControlMode::PURELY_MANUAL;


void RC_Data_Process(float dt);

using Action = ClawControl::Action;

void GlobalProcess(float dt);
void PurelyManualProcess(float dt);
void nextStep();
void StartPath(ChassisPathId path_id);
bool PathMoveStep(ChassisPathId path_id);
void StartHostVel();
void StopHostVel();
bool HostVelStep(float dt, bool confirm);
bool HostNavStep(HostNavCmd::Cmd target, float dt, bool confirm);
// void resetStep();

static bool chassisStickMoved(const pub_rc_data &rc){
    return std::abs(static_cast<int>(rc.joyLHori) - RmPocket::kChannelValueMid) >= RmPocket::kJoyDeadBand ||
           std::abs(static_cast<int>(rc.joyLVert) - RmPocket::kChannelValueMid) >= RmPocket::kJoyDeadBand ||
           std::abs(static_cast<int>(rc.joyRHori) - RmPocket::kChannelValueMid) >= RmPocket::kJoyDeadBand;
}

static void requestHostEmergencyStop(){
    host_estop_retry = kHostEstopRetryMax;
}

static void trySendHostEmergencyStop(){
    if (host_estop_retry == 0U) return;
    if (host_nav::emergencyStop()) {
        host_estop_retry = 0U;
    } else {
        --host_estop_retry;
    }
}

//为了避免冗长，这个专门用来让这个任务知晓各个机构的姿态
void TrygetPoses();

void controlTask(void *argument){

    TickType_t current = xTaskGetTickCount();
    bool feedback_valid = false;

    for(;;){

        const float dt = DWT_GetDeltaT(&dwt_cnt);

        bool feedback_lost = false;
        const bool new_feedback = claw_state_sub.TryGet(&claw_state_msg);
        if (new_feedback) {
            while (claw_state_sub.TryGet(&claw_state_msg)) {}
            last_claw_feedback_ms = HAL_GetTick();
            feedback_valid = true;
        } else if (feedback_valid && HAL_GetTick() - last_claw_feedback_ms >= ClawControl::kFeedbackTimeoutMs) {
            // 反馈断流只处理一次，避免手动模式沿用上次在线状态。
            feedback_valid = false;
            claw_state_msg = {};
            feedback_lost = true;
        }
        if (new_feedback || feedback_lost) {
            claw_control.observeFeedback(claw_state_msg);
        }

        const bool valid_dt = dt < kMaxDt;
        const bool new_rc = valid_dt && rc_data_sub.TryGet(&rc_data_msg);
        const uint32_t now_ms = HAL_GetTick();
        float rc_dt = 0.0f;
        if (new_rc) {
            rc_dt = DWT_GetDeltaT(&rc_dwt_cnt);
            if (!rc_dt_inited || rc_dt > 0.05f) rc_dt = dt;
            rc_dt_inited = true;
        }
        const bool publish = updateClawActions(new_rc, valid_dt ? dt : 0.0f, now_ms, rc_dt);
        if (valid_dt) (void)imu_data_sub.TryGet(&imu_data_msg);
        if (new_rc) {
            RC_Data_Process(rc_dt);
            if (control_mode == ControlMode::AUTOMATIC &&
                (global_state == GlobalState::FAULT || global_state == GlobalState::FINISHED)) {
                claw_control.cancelAction(claw_state_msg);
            }
            chassis_cmd_pub.Publish(chassis_cmd_msg);
        }
        // 相同目标也按原周期发布。反馈断流时立即发一次失效后的命令。
        if (publish || feedback_lost) {
            claw_cmd_pub.Publish(claw_control.command());
        }
        // 退出 HOST_VEL 时尝试发送 0x07 急停，若 USB 忙则在后续 1ms 周期补发（最多 kHostEstopRetryMax 次）
        trySendHostEmergencyStop();

        vTaskDelayUntil(&current, 1);
    }
}

void RC_Data_Process(float dt){

    last_control_mode = control_mode;

    // 仅在“手动底盘态且 swB!=DOWN”时武装，防止上电、掉线重连、控完内爪(swA=DOWN,swB=DOWN)或退出自动时误切入 HOST_VEL
    const bool in_manual_chassis = rc_data_msg.online &&
                                   rc_data_msg.swD == RC_2_Pos_SW_State_t::UP &&
                                   rc_data_msg.swA == RC_2_Pos_SW_State_t::UP;
    const bool host_gate_on = in_manual_chassis &&
                              rc_data_msg.swB == RC_3_Pos_SW_State_t::DOWN;
    if (!in_manual_chassis) {
        host_vel_armed = false;
    } else if (!host_gate_on) {
        host_vel_armed = true;
    } else if (chassisStickMoved(rc_data_msg)) {
        // 接管期间推底盘摇杆立即抢回并锁存，需把 swB 拨回再拨下才能重新交权
        host_vel_armed = false;
    }

    if(rc_data_msg.online && rc_data_msg.swD == RC_2_Pos_SW_State_t::DOWN){
        // 拨下来：整个底盘交给整车任务状态机
        control_mode = ControlMode::AUTOMATIC;
    } else if (host_gate_on && host_vel_armed) {
        // 手动底盘侧 swB=DOWN 且已武装：交给上位机车体速度接管
        control_mode = ControlMode::HOST_VEL;
    } else {
        // 拨上去：纯手动。遥控器掉线时 com_config 也会强制 swD=UP，
        control_mode = ControlMode::PURELY_MANUAL;
    }

    chassis_cmd_msg.cmd_type = control_mode;

    TrygetPoses();

    switch (control_mode) {
        case ControlMode::AUTOMATIC     : {
            GlobalProcess(dt);
        } break;
        case ControlMode::PURELY_MANUAL : {
            // 从 HOST_VEL 切回手动瞬间先同步当前 yaw，防止手动位置环猛甩尾
            if (last_published_chassis_mode == ControlMode::HOST_VEL) {
                chassis_cmd_msg.yaw_deg = imu_data_msg.yaw_deg;
            }
            PurelyManualProcess(dt);
        } break;
        case ControlMode::HOST_VEL      : break;   // 速度指令由 chassis_task 消费 host_vel_cmd
        case ControlMode::PATH_READY    : break;   // 底盘在 chassis_task 里原地锁住
        case ControlMode::PATH_TRACKING : break;   // 目标点由 chassis_task 计算
    }

    // 任何路径离开 HOST_VEL 都统一触发 0x07 急停；进入 HOST_VEL 时清除残留急停重试
    if (last_published_chassis_mode == ControlMode::HOST_VEL &&
        chassis_cmd_msg.cmd_type != ControlMode::HOST_VEL) {
        requestHostEmergencyStop();
    } else if (chassis_cmd_msg.cmd_type == ControlMode::HOST_VEL) {
        host_estop_retry = 0U;
    }
    last_published_chassis_mode = chassis_cmd_msg.cmd_type;

}

// 在同一全局步骤中反复调用，例如 if (ClawActionStep(Action::Down)) nextStep();
// 自定义步骤表、并行动作和单轴调用见同目录 README.md。
// 动作完成且 confirm 为真时复位并返回 true，提前确认不保留。
template<class Request>
bool ClawActionStep(const Request &action, bool confirm = true) {
    using Status = ClawControl::ActionStatus;
    if (control_mode != ControlMode::AUTOMATIC || global_state == GlobalState::FAULT ||
        global_state == GlobalState::FINISHED) return false;
        if (!kClawEnable) return confirm; //加这行屏蔽上身

    const auto status = claw_control.actionStatus();
    if (status == Status::Idle) {
        if (claw_control.startAction(action)) return false;
    } else if (claw_control.matches(action)) {
        if (status == Status::Running) return false;
        if (status == Status::Complete) {
            if (!confirm) return false;
            claw_control.resetAction();
            return true;
        }
    }

    claw_control.cancelAction(claw_state_msg);
    global_state = GlobalState::FAULT;
    return false;
}

int debug=1;bool done;
void GlobalProcess(float dt){

    if(last_control_mode != ControlMode::AUTOMATIC){
        global_state = GlobalState::READY;
        fine_tune_latch = false;
        path_armed = false;
        host_nav_cmd_sent = false;
        host_nav_manual_override = false;
        chassis_cmd_msg.yaw_deg = imu_data_msg.yaw_deg;  // 防止一进手动就转向 0°
    }

    const bool swE_edge = !claw_button_claimed &&
                          (rc_data_msg.swE == RC_BTN_SW_State_t::PRESSED) &&
                          (rc_data_msg.last_swE == RC_BTN_SW_State_t::RELEASED);

    switch (global_state) {

        case GlobalState::READY : {
            chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
            PurelyManualProcess(dt);          // 不推摇杆 = 停住

            static constexpr claw::Stage ready_pose[]=
            {
                claw::parallel(
                claw::outer.open(),               //外夹爪张到-160
                claw::outer.rotateTo(0.0f),   //外夹爪转到0°
                claw::inner.gripTo(93.0f),    //内爪爪合到+93°
                claw::inner.rotateTo(-180.0f) //内爪转到-180
                ),
                claw::tail.open()
            };
            if (ClawActionStep(claw::plan<ready_pose>,swE_edge)) { nextStep(); }
        } break;

        case GlobalState::MOVE_TO_SKY_AREA : {
            if(!fine_tune_latch){
                // 阶段1：跑 Hermite 路径
                if(PathMoveStep(ChassisPathId::SKY_AREA)){
                    fine_tune_latch = true;
                    chassis_cmd_msg.yaw_deg = imu_data_msg.yaw_deg;
                }
            } else {
                // 阶段2：摇杆微调，按 swE 确认进入下一步
                chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
                PurelyManualProcess(dt);
                if(swE_edge){ nextStep(); }
            }
        } break;

        //这里夹取完第一个天空块需要手动把底盘开去第二个天空块前，然后按swE开始夹取第二个天空块
        case GlobalState::PICK_SKY_BLOCK_1 : {
            chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
            PurelyManualProcess(dt);          // 夹取时也能微调

            static constexpr claw::Stage pick_sky_block_1[]={
                claw::outer.close(GripProfile::Down),

                claw::outer.riseTo(-1300.0f),
                claw::parallel(
                    claw::inner.rotateTo(-360.0f),
                    claw::inner.openAtOrBelow(-300.0f)
                )
            };
            // TODO 机构：取第一个天空块
            if(ClawActionStep(claw::plan<pick_sky_block_1>,swE_edge)){ nextStep(); }
        } break;

        case GlobalState::PICK_SKY_BLOCK_2 : {
            chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
            PurelyManualProcess(dt);          // 夹取时也能微调

            static constexpr claw::Stage pick_sky_block_2[]={
                claw::inner.close(GripProfile::Down),
                claw::inner.riseTo(200.0f)
            };
            // TODO 机构：取第二个天空块
            if(ClawActionStep(claw::plan<pick_sky_block_2>,swE_edge)){ nextStep(); }
        } break;


        case GlobalState::MOVE_TO_CHANGE_AREA_1 : {
            if(!fine_tune_latch){
                if(PathMoveStep(ChassisPathId::CHANGE_AREA_1)){
                    fine_tune_latch = true;
                    chassis_cmd_msg.yaw_deg = imu_data_msg.yaw_deg;
                }
            } else {
                chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
                PurelyManualProcess(dt);
                if(swE_edge){ nextStep(); }
            }
        } break;

        case GlobalState::PUT_DOWM_1 : {
            chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
            PurelyManualProcess(dt);
            static constexpr claw::Stage put_down_1[]={
                claw::inner.riseTo(10.0f),
                claw::inner.open(),
                claw::inner.gripTo(-120.0f),
                claw::inner.rotateTo(-250.0f),
                claw::parallel(
                    claw::inner.gripTo(93.0f),
                    claw::inner.rotateTo(-180.0f),
                    claw::inner.riseTo(1200.0f),
                    claw::outer.riseTo(-600.0f)
                ),
                claw::outer.open()
            };
            // TODO 机构：放下2天空
            if(ClawActionStep(claw::plan<put_down_1>,swE_edge)){ nextStep(); }
        } break;

         case GlobalState::MOVE_TO_GROUND_AREA_1 : {
            static constexpr claw::Stage pick_ground_ready[]={
                
                claw::outer.riseTo(0.0f),
                claw::inner.rotateTo(0.0f),
                claw::parallel(
                    claw::inner.open(),
                    claw::outer.open()
                )
            };
            if(!fine_tune_latch){
                const bool path_done = PathMoveStep(ChassisPathId::GROUND_AREA_1);
                const bool claw_done = ClawActionStep(claw::plan<pick_ground_ready>, path_done);
                if(path_done && claw_done){
                    fine_tune_latch = true;
                    chassis_cmd_msg.yaw_deg = imu_data_msg.yaw_deg;
                }
                if(global_state == GlobalState::FAULT){
                    chassis_cmd_msg.cmd_type = ControlMode::PATH_READY;
                }
            } else {
                chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
                PurelyManualProcess(dt);
                if(swE_edge){ nextStep(); }
            }
        } break;

        case GlobalState::PICK_TWO_GROUND_BLOCK_1 : {
            chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
            PurelyManualProcess(dt);
            static constexpr claw::Stage pick_ground_block_1[]={
                claw::parallel(
                    claw::outer.close(GripProfile::Up),
                    claw::inner.close(GripProfile::Up)
                ),
                claw::outer.riseTo(-95.0f),
                claw::inner.riseTo(1335.0f),
                claw::inner.rotateTo(30.0f),
                claw::outer.rotateTo(-30.0f)
            };
            // TODO 机构：取2大地块
            if(ClawActionStep(claw::plan<pick_ground_block_1>,swE_edge)){ nextStep(); }
        } break;

        case GlobalState::MOVE_TO_CHANGE_AREA_2 : {
            if(!fine_tune_latch){
                if(PathMoveStep(ChassisPathId::CHANGE_AREA_2)){
                    fine_tune_latch = true;
                    chassis_cmd_msg.yaw_deg = imu_data_msg.yaw_deg;
                }
            } else {
                chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
                PurelyManualProcess(dt);
                if(swE_edge){ nextStep(); }
            }
        } break;

        case GlobalState::PUT_DOWM_2 : {
            chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
            PurelyManualProcess(dt);
            static constexpr claw::Stage put_down_2[]={
                claw::parallel(
                    claw::inner.rotateTo(0.0f),
                    claw::outer.rotateTo(0.0f)
                ),
                claw::parallel(
                    claw::outer.riseTo(0.0f),
                    claw::inner.riseTo(1100.0f)
                ),
                claw::parallel(
                    claw::outer.open(),
                    claw::inner.open()
                )
            };
            // TODO 机构：放下2大地块
            if(ClawActionStep(claw::plan<put_down_2>,swE_edge)){ nextStep(); }
        } break;

        case GlobalState::MOVE_TO_GROUND_AREA_2 : {
            if(!fine_tune_latch){
                if(PathMoveStep(ChassisPathId::GROUND_AREA_2)){
                    fine_tune_latch = true;
                    chassis_cmd_msg.yaw_deg = imu_data_msg.yaw_deg;
                }
            } else {
                chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
                PurelyManualProcess(dt);
                if(swE_edge){ nextStep(); }
            }
        } break;

        case GlobalState::PICK_TWO_GROUND_BLOCK_2 : {
            chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
            PurelyManualProcess(dt);
             static constexpr claw::Stage pick_ground_block_1[]={
                claw::parallel(
                    claw::outer.close(GripProfile::Up),
                    claw::inner.close(GripProfile::Up)
                ),
                claw::outer.riseTo(-95.0f),
                claw::inner.riseTo(1335.0f),
                claw::inner.rotateTo(30.0f),
                claw::outer.rotateTo(-30.0f)
            };
            // TODO 机构：取2大地块
            if(ClawActionStep(claw::plan<pick_ground_block_1>,swE_edge)){ nextStep(); }
            // TODO 机构：取2大地块
        } break;

        case GlobalState::MOVE_TO_CHANGE_AREA_3 : {
            if(!fine_tune_latch){
                if(PathMoveStep(ChassisPathId::CHANGE_AREA_3)){
                    fine_tune_latch = true;
                    chassis_cmd_msg.yaw_deg = imu_data_msg.yaw_deg;
                }
            } else {
                chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
                PurelyManualProcess(dt);
                if(swE_edge){ nextStep(); }
            }
        } break;

        case GlobalState::PUT_DOWM_3 : {
            chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
            PurelyManualProcess(dt);
            static constexpr claw::Stage put_down_2[]={
                claw::parallel(
                    claw::inner.rotateTo(0.0f),
                    claw::outer.rotateTo(0.0f)
                ),
                claw::parallel(
                    claw::outer.riseTo(0.0f),
                    claw::inner.riseTo(1100.0f)
                ),
                claw::parallel(
                    claw::outer.open(),
                    claw::inner.open()
                ),
                claw::tail.riseTo(-483.0f)
            };
            // TODO 机构：放下2大地块
            if(ClawActionStep(claw::plan<put_down_2>,swE_edge)){ nextStep(); }
            // TODO 机构：放下2大地块
        } break;

        case GlobalState::MOVE_TO_BALL : {
            static constexpr claw::Stage put_in[]=
            {
                claw::tail.riseTo(-483.0f).wait(1000U),
                claw::parallel(
                    claw::inner.gripTo(93.0f),
                    claw::outer.gripTo(157.0f)
                ),
                claw::parallel(
                    claw::inner.rotateTo(90.0f),
                    claw::outer.rotateTo(-90.0)
                )
            };
            if(!fine_tune_latch){
                const bool path_done = PathMoveStep(ChassisPathId::BALL);
                const bool claw_done = ClawActionStep(claw::plan<put_in>, path_done);
                if(path_done && claw_done){
                    fine_tune_latch = true;
                    chassis_cmd_msg.yaw_deg = imu_data_msg.yaw_deg;
                }
            } else {
                chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
                PurelyManualProcess(dt);
                if(swE_edge){ nextStep(); }
            }
        } break;

        case GlobalState::PICK_BALL : {
            chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
            PurelyManualProcess(dt);
            static constexpr claw::Stage pick_ball[]={
                claw::tail.gripTo(108.0f),
                claw::tail.riseTo(-600.0f)
            };
            // TODO 机构：夹球
            if(ClawActionStep(claw::plan<pick_ball>,swE_edge)){ nextStep(); }
        } break;

        case GlobalState::MOVE_TO_CHANGE_AREA_4 : {
            if(!fine_tune_latch){
                if(PathMoveStep(ChassisPathId::CHANGE_AREA_4)){
                    fine_tune_latch = true;
                    chassis_cmd_msg.yaw_deg = imu_data_msg.yaw_deg;
                }
            } else {
                chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
                PurelyManualProcess(dt);
                if(swE_edge){ nextStep(); }
            }
        } break;

        case GlobalState::PUT_DOWM_BALL : {
            chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
            PurelyManualProcess(dt);
            static constexpr claw::Stage put_down_ball[]={
                claw::tail.open()
            };
            // TODO 机构：放下球
            if(ClawActionStep(claw::plan<put_down_ball>,swE_edge)){ nextStep(); }
        } break;

        case GlobalState::FINISHED : {
            chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
            PurelyManualProcess(dt);          // 结束后仍可遥控挪车
            // TODO: 任务结束提示
        } break;

        case GlobalState::FAULT : {
            chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
            PurelyManualProcess(dt);          
            // TODO: 故障处理
        } break;
    }
}

void PurelyManualProcess(float dt){
    if(rc_data_msg.swA == RC_2_Pos_SW_State_t::DOWN){
        chassis_cmd_msg.x_tar = 0.0f;
        chassis_cmd_msg.y_tar = 0.0f;
        return;
    }

    chassis_cmd_msg.x_tar = 
    std::abs(static_cast<float>(rc_data_msg.joyLHori) - kChannelValueMid) < kJoyDeadBand ? 
    0.0f :
    math_utils::Map(static_cast<float>(rc_data_msg.joyLHori),
        kChannelValueMin, kChannelValueMax,
        -Max_Chassis_cmds.x_tar, Max_Chassis_cmds.x_tar);
    chassis_cmd_msg.y_tar = 
    std::abs(static_cast<float>(rc_data_msg.joyLVert) - kChannelValueMid) < kJoyDeadBand ? 
    0.0f :
    math_utils::Map(static_cast<float>(rc_data_msg.joyLVert),
        kChannelValueMin, kChannelValueMax,
        -Max_Chassis_cmds.y_tar, Max_Chassis_cmds.y_tar);

    // 死区外从零连续起步，线性占比越大，小杆量转向越灵敏。
    constexpr float kYawLinearWeight = 0.4f;
    const float offset = static_cast<float>(rc_data_msg.joyRHori) - kChannelValueMid;
    float manual_yaw_deg_speed = 0.0f;
    if(std::abs(offset) > kJoyDeadBand){
        const float span = offset > 0.0f ? kChannelValueMax - kChannelValueMid
                                         : kChannelValueMid - kChannelValueMin;
        const float u = (std::abs(offset) - kJoyDeadBand) / (span - kJoyDeadBand);
        const float shaped = u * (kYawLinearWeight + (1.0f - kYawLinearWeight) * u);
        manual_yaw_deg_speed = std::copysign(shaped * Max_Chassis_cmds.yaw_deg, offset);
    }

    math_utils::Clamp(chassis_cmd_msg.x_tar, -Max_Chassis_cmds.x_tar, Max_Chassis_cmds.x_tar);
    math_utils::Clamp(chassis_cmd_msg.y_tar, -Max_Chassis_cmds.y_tar, Max_Chassis_cmds.y_tar);
    math_utils::Clamp(manual_yaw_deg_speed, -Max_Chassis_cmds.yaw_deg, Max_Chassis_cmds.yaw_deg);

    chassis_cmd_msg.yaw_deg += manual_yaw_deg_speed * dt;
} 

void StartPath(ChassisPathId path_id){
    chassis_cmd_msg.cmd_type = ControlMode::PATH_TRACKING;
    chassis_cmd_msg.path_id = path_id;
}

bool PathMoveStep(ChassisPathId path_id){
    StartPath(path_id);

    if(!chassis_path_state_msg.done){
        path_armed = true;      // 已经看到新路径的 done=false，之后才相信 done=true
    }

    return path_armed && chassis_path_state_msg.done;
}

void StartHostVel(){
    chassis_cmd_msg.cmd_type = ControlMode::HOST_VEL;
}

void StopHostVel(){
    host_nav_cmd_sent = false;
    host_nav_manual_override = false;
    if (last_published_chassis_mode == ControlMode::HOST_VEL ||
        chassis_cmd_msg.cmd_type == ControlMode::HOST_VEL) {
        chassis_cmd_msg.yaw_deg = imu_data_msg.yaw_deg;
    }
    chassis_cmd_msg.x_tar = 0.0f;
    chassis_cmd_msg.y_tar = 0.0f;
    chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
}

// 只用 0x06：切入 HOST_VEL 听上位机速度；推底盘摇杆立即切手动微调；confirm 为真时退出并返回 true
bool HostVelStep(float dt, bool confirm){
    if (!host_nav_manual_override && chassisStickMoved(rc_data_msg)) {
        host_nav_manual_override = true;
        chassis_cmd_msg.yaw_deg = imu_data_msg.yaw_deg;
    }

    if (confirm) {
        StopHostVel();
        return true;
    }

    if (host_nav_manual_override) {
        chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
        PurelyManualProcess(dt);
    } else {
        StartHostVel();
    }
    return false;
}

// 0x07 + 0x06：首次自动发一次导航目标，成功后再交由 HostVelStep 执行
bool HostNavStep(HostNavCmd::Cmd target, float dt, bool confirm){
    if (!host_nav_cmd_sent) {
        if (confirm) {
            StopHostVel();
            return true;
        }
        if (chassisStickMoved(rc_data_msg)) {
            host_nav_cmd_sent = true;
            host_nav_manual_override = true;
            chassis_cmd_msg.yaw_deg = imu_data_msg.yaw_deg;
            chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
            PurelyManualProcess(dt);
            return false;
        }
        if (!host_nav::sendCmd(target)) {
            chassis_cmd_msg.cmd_type = ControlMode::PATH_READY;
            return false;
        }
        host_nav_cmd_sent = true;
    }
    return HostVelStep(dt, confirm);
}

void TrygetPoses(){
    (void)vision_pose_sub.TryGet(&vision_pose_msg);
    (void)chassis_path_state_sub.TryGet(&chassis_path_state_msg);
}

void nextStep(){
    if(global_state == GlobalState::FINISHED ||
       global_state == GlobalState::FAULT){
        return;   // 终点和故障不再往下走
    }

    fine_tune_latch = false;
    path_armed = false;
    host_nav_cmd_sent = false;
    host_nav_manual_override = false;

    global_state = static_cast<GlobalState>(
        static_cast<uint8_t>(global_state) + 1U);
}
