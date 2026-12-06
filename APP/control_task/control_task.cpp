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
#include "claw_task.hpp"
#include "rm_pocket.hpp"

#include "math_utils.hpp"

#include "bsp_dwt.h"

#include "topics.hpp"
#include "topic_pool.hpp"

osThreadId_t Control_TaskHandle;

static TypedTopicSubscriber<pub_rc_data> rc_data_sub("rc_data", 8U);
static pub_rc_data rc_data_msg{};

static TypedTopicPublisher<pub_chassis_cmd> chassis_cmd_pub("chassis_cmd");
static pub_chassis_cmd chassis_cmd_msg{};
static TypedTopicSubscriber<pub_chassis_FK_pose> chassis_FK_pose_sub("chassis_FK_pose", 8U);
static pub_chassis_FK_pose chassis_FK_pose_msg{};

static TypedTopicPublisher<pub_claw_cmd> claw_cmd_pub("claw_cmd");
static pub_claw_cmd claw_cmd_msg{};
static TypedTopicSubscriber<pub_claw_state> claw_state_sub("claw_state", 8U);
static pub_claw_state claw_state_msg{};

static bool rise_synced{false};
static bool rotate_synced{false};
static bool grip_synced{false};
static bool rise2_synced{false};
static bool rotate2_synced{false};
static bool grip2_synced{false};

//rise轴的速度和rotate摇杆速度和grip速度
static constexpr float kRiseStickSpeedDegS    = 360.0f;
static constexpr float kRotateStickSpeedDegS  = 90.0f;
static constexpr float kGripStickSpeedDegS    = 90.0f;
//最大角度
static constexpr float kRotateMinDeg          = -180.0f;
static constexpr float kRotateMaxDeg          = 180.0f;
//rise2的速度和rotate2摇杆速度和grip2速度
static constexpr float kRise2StickSpeedDegS   = 360.0f;
static constexpr float kRotate2StickSpeedDegS = 90.0f;
static constexpr float kGrip2StickSpeedDegS   = 90.0f;
static constexpr float kRotate2Direction     = 1.0f;
static constexpr float kGrip2Direction       = -1.0f;

uint32_t dwt_cnt{};
uint32_t rc_dwt_cnt{};        //记录上一次收到遥控器帧的时刻
bool rc_dt_inited{false};     //标记 rc_dwt_cnt 是否已经初始化过
bool state_machine_block{false};

static constexpr pub_chassis_cmd Max_Chassis_cmds = {ControlMode::PURELY_MANUAL ,1.5f, 1.5f, 180.0f};

static constexpr float kChannelValueMin = static_cast<float>(RmPocket::kChannelValueMin);
static constexpr float kChannelValueMid = static_cast<float>(RmPocket::kChannelValueMid);
static constexpr float kChannelValueMax = static_cast<float>(RmPocket::kChannelValueMax);
static constexpr float kJoyDeadBand = static_cast<float>(RmPocket::kJoyDeadBand);

static constexpr float kMaxDt = 0.02f;

enum class AutomaticState : uint8_t {
    STEP1 = 0,
    STEP2 = 1,
    STEP3 = 2,
    STEP4 = 3,
    STEP5 = 4,
};
AutomaticState automaticState = AutomaticState::STEP1;

ControlMode control_mode = ControlMode::PURELY_MANUAL;
ControlMode last_control_mode = ControlMode::PURELY_MANUAL;


void RC_Data_Process(float dt);
void AutomaticProcess(float dt);
void PurelyManualProcess(float dt);
void Claw_RC_Process(float dt);
void nextStep();
void resetStep();

//为了避免冗长，这个专门用来让这个任务知晓各个机构的姿态
void TrygetPoses();

//这个为摇杆的映射，我为了不写很多次就写成这个函数
static float mapStickAxis(uint16_t raw, float max_speed) {
    const float val = static_cast<float>(raw);
    if (std::abs(val - kChannelValueMid) < kJoyDeadBand) {
        return 0.0f;
    }
    return math_utils::Map(val, kChannelValueMin, kChannelValueMax, -max_speed, max_speed);
}

static void syncAxisInitialPose(bool active, bool ready, bool &synced,
                                float state_deg, float &cmd_deg,
                                bool use_clamp = false,
                                float min_deg = 0.0f, float max_deg = 0.0f) {
    if (!active && !synced && ready) {
        cmd_deg = state_deg;
        if (use_clamp) {
            math_utils::Clamp(cmd_deg, min_deg, max_deg);
        }
        synced = true;
    }
}

static void syncClawInitialPoses() {
    syncAxisInitialPose(claw_cmd_msg.claw1.rise_active, claw_state_msg.claw1.rise_ready,
                        rise_synced, claw_state_msg.claw1.rise_deg, claw_cmd_msg.claw1.rise_deg);
    syncAxisInitialPose(claw_cmd_msg.claw1.rotate_active, claw_state_msg.claw1.rotate_ready,
                        rotate_synced, claw_state_msg.claw1.rotate_deg, claw_cmd_msg.claw1.rotate_deg,
                        true, kRotateMinDeg, kRotateMaxDeg);
    syncAxisInitialPose(claw_cmd_msg.claw1.grip_active, claw_state_msg.claw1.grip_ready,
                        grip_synced, claw_state_msg.claw1.grip_deg, claw_cmd_msg.claw1.grip_deg,
                        true, claw1_limits::kGripMinDeg, claw1_limits::kGripMaxDeg);

    syncAxisInitialPose(claw_cmd_msg.claw2.rise_active, claw_state_msg.claw2.rise_ready,
                        rise2_synced, claw_state_msg.claw2.rise_deg, claw_cmd_msg.claw2.rise_deg);
    syncAxisInitialPose(claw_cmd_msg.claw2.rotate_active, claw_state_msg.claw2.rotate_ready,
                        rotate2_synced, claw_state_msg.claw2.rotate_deg, claw_cmd_msg.claw2.rotate_deg,
                        true, claw2_limits::kRotateMinDeg, claw2_limits::kRotateMaxDeg);
    syncAxisInitialPose(claw_cmd_msg.claw2.grip_active, claw_state_msg.claw2.grip_ready,
                        grip2_synced, claw_state_msg.claw2.grip_deg, claw_cmd_msg.claw2.grip_deg,
                        true, claw2_limits::kGripMinDeg, claw2_limits::kGripMaxDeg);
}

void controlTask(void *argument){

    TickType_t current = xTaskGetTickCount();

    for(;;){

        const float dt = DWT_GetDeltaT(&dwt_cnt);

        while(claw_state_sub.TryGet(&claw_state_msg)){
        }
        syncClawInitialPoses();

        if(dt < kMaxDt){
            if(rc_data_sub.TryGet(&rc_data_msg)){

                float rc_dt = DWT_GetDeltaT(&rc_dwt_cnt);

                // 第一次收到帧时 rc_dwt_cnt 还是 0，测出来是从开机到现在的总时间，
                // 必须丢弃；帧间隔异常大（比如掉线后恢复）也丢弃，用循环周期兜底。
                if(!rc_dt_inited || rc_dt > 0.05f){
                    rc_dt = dt;
                    rc_dt_inited = true;
                }

                RC_Data_Process(rc_dt);
                chassis_cmd_pub.Publish(chassis_cmd_msg);
                claw_cmd_pub.Publish(claw_cmd_msg);
            }
        }

        vTaskDelayUntil(&current, 1);
    }
}

void RC_Data_Process(float dt){

    last_control_mode = control_mode;
    control_mode = (rc_data_msg.swD == RC_2_Pos_SW_State_t::DOWN) ?
        ControlMode::AUTOMATIC :
        ControlMode::PURELY_MANUAL;
    chassis_cmd_msg.cmd_type = control_mode;

    TrygetPoses();
    Claw_RC_Process(dt);

    switch (control_mode) {
        case ControlMode::AUTOMATIC     : {
            AutomaticProcess(dt);
        } break;
        case ControlMode::PURELY_MANUAL : {
            PurelyManualProcess(dt);
        } break;
        
    }

}

void AutomaticProcess(float dt){

    

    if(last_control_mode != ControlMode::AUTOMATIC){
        resetStep();
    }
    if(rc_data_msg.swE == RC_BTN_SW_State_t::PRESSED &&
        rc_data_msg.swE != rc_data_msg.last_swE){
        nextStep();
    } 
    
    if(!state_machine_block){

        switch (automaticState) {

            case AutomaticState::STEP1 : {
                chassis_cmd_msg.x_tar = chassis_FK_pose_msg.x;
                chassis_cmd_msg.y_tar = chassis_FK_pose_msg.y;
                chassis_cmd_msg.yaw_deg = chassis_FK_pose_msg.yaw_deg;
            } break;
            case AutomaticState::STEP2 : {
                chassis_cmd_msg.x_tar += 1.0f;
            } break;
            case AutomaticState::STEP3 : {
                chassis_cmd_msg.x_tar -= 1.0f;
            } break; 
            case AutomaticState::STEP4 : {
                chassis_cmd_msg.y_tar += 1.0f;
            } break;
            case AutomaticState::STEP5 : {
                chassis_cmd_msg.y_tar -= 1.0f;
            } break;

        }
        state_machine_block = true;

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



    float manual_yaw_deg_speed = 
    std::abs(static_cast<float>(rc_data_msg.joyRHori) - kChannelValueMid) < kJoyDeadBand ? 
    0.0f :
    math_utils::Map(static_cast<float>(rc_data_msg.joyRHori),
        kChannelValueMin, kChannelValueMax,
        -Max_Chassis_cmds.yaw_deg, Max_Chassis_cmds.yaw_deg);

    math_utils::Clamp(chassis_cmd_msg.x_tar, -Max_Chassis_cmds.x_tar, Max_Chassis_cmds.x_tar);
    math_utils::Clamp(chassis_cmd_msg.y_tar, -Max_Chassis_cmds.y_tar, Max_Chassis_cmds.y_tar);
    math_utils::Clamp(manual_yaw_deg_speed, -Max_Chassis_cmds.yaw_deg, Max_Chassis_cmds.yaw_deg);

    chassis_cmd_msg.yaw_deg += manual_yaw_deg_speed * dt;



} 

static void updateAxisTarget(bool synced, bool &active, float &target_deg,
                             float delta_deg, bool use_clamp = false,
                             float min_deg = 0.0f, float max_deg = 0.0f) {
    if (!synced) {
        return;
    }
    if (!active) {
        active = true;
    }
    target_deg += delta_deg;
    if (use_clamp) {
        math_utils::Clamp(target_deg, min_deg, max_deg);
    }
}

static void updateGripTarget(bool synced, ClawUnitCmd &cmd, const ClawUnitState &state,
                             float delta_deg, float min_deg, float max_deg) {
    cmd.grip_opening = delta_deg < 0.0f;
    if (!synced || !state.grip_ready) {
        return;
    }

    if (state.grip_hold_state != GripHoldState::TRACKING) {
        cmd.grip_deg = state.grip_deg;
        math_utils::Clamp(cmd.grip_deg, min_deg, max_deg);
        if (!cmd.grip_opening) {
            return;
        }
    }

    if (cmd.grip_opening && cmd.grip_deg > state.grip_deg) {
        cmd.grip_deg = state.grip_deg;
    }
    updateAxisTarget(synced, cmd.grip_active, cmd.grip_deg, delta_deg, true, min_deg, max_deg);
}

void Claw_RC_Process(float dt){
    syncClawInitialPoses();

    claw_cmd_msg.claw1.grip_opening = false;
    claw_cmd_msg.claw2.grip_opening = false;

    if(rc_data_msg.swA != RC_2_Pos_SW_State_t::DOWN){
        return;
    }

    const auto claw_selection = rc_data_msg.swB;
    if(claw_selection == RC_3_Pos_SW_State_t::UP || claw_selection == RC_3_Pos_SW_State_t::MIDDLE){
        updateAxisTarget(rise_synced, claw_cmd_msg.claw1.rise_active,
                         claw_cmd_msg.claw1.rise_deg,
                         -mapStickAxis(rc_data_msg.joyLVert, kRiseStickSpeedDegS) * dt);
        updateAxisTarget(rotate_synced, claw_cmd_msg.claw1.rotate_active,
                         claw_cmd_msg.claw1.rotate_deg,
                         -mapStickAxis(rc_data_msg.joyRVert, kRotateStickSpeedDegS) * dt,
                         true, kRotateMinDeg, kRotateMaxDeg);
        updateGripTarget(grip_synced, claw_cmd_msg.claw1, claw_state_msg.claw1,
                         -mapStickAxis(rc_data_msg.joyRHori, kGripStickSpeedDegS) * dt,
                         claw1_limits::kGripMinDeg, claw1_limits::kGripMaxDeg);
    }

    if(claw_selection == RC_3_Pos_SW_State_t::DOWN || claw_selection == RC_3_Pos_SW_State_t::MIDDLE){
        updateAxisTarget(rise2_synced, claw_cmd_msg.claw2.rise_active,
                         claw_cmd_msg.claw2.rise_deg,
                         mapStickAxis(rc_data_msg.joyLVert, kRise2StickSpeedDegS) * dt);
        updateAxisTarget(rotate2_synced, claw_cmd_msg.claw2.rotate_active,
                         claw_cmd_msg.claw2.rotate_deg,
                         kRotate2Direction * mapStickAxis(rc_data_msg.joyRVert, kRotate2StickSpeedDegS) * dt,
                         true, claw2_limits::kRotateMinDeg, claw2_limits::kRotateMaxDeg);
        updateGripTarget(grip2_synced, claw_cmd_msg.claw2, claw_state_msg.claw2,
                         kGrip2Direction * mapStickAxis(rc_data_msg.joyRHori, kGrip2StickSpeedDegS) * dt,
                         claw2_limits::kGripMinDeg, claw2_limits::kGripMaxDeg);
    }
}

void TrygetPoses(){
    (void)chassis_FK_pose_sub.TryGet(&chassis_FK_pose_msg);
    while(claw_state_sub.TryGet(&claw_state_msg)){
    }
}

void nextStep(){
    switch (automaticState) {
        
        case AutomaticState::STEP1 : {
            automaticState = AutomaticState::STEP2;          
        } break;
        case AutomaticState::STEP2 : {
            automaticState = AutomaticState::STEP3;          
        } break;
        case AutomaticState::STEP3 : {
            automaticState = AutomaticState::STEP4;          
        } break; 
        case AutomaticState::STEP4 : {
            automaticState = AutomaticState::STEP5;          
        } break;
        case AutomaticState::STEP5 : {
            automaticState = AutomaticState::STEP1;          
        } break;
                 
    }

    state_machine_block = false;

}

void resetStep(){
    automaticState = AutomaticState::STEP1;
    state_machine_block = false;
}
