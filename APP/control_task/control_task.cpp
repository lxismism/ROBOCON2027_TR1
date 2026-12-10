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


static TypedTopicPublisher<pub_claw_cmd> claw_cmd_pub("claw_cmd");
static ClawControl claw_control{};
static TypedTopicSubscriber<pub_claw_state> claw_state_sub("claw_state", 8U);
static pub_claw_state claw_state_msg{};

uint32_t dwt_cnt{};
uint32_t rc_dwt_cnt{};        //记录上一次收到遥控器帧的时刻
bool rc_dt_inited{false};     //标记 rc_dwt_cnt 是否已经初始化过
//bool state_machine_block{false};

static constexpr pub_chassis_cmd Max_Chassis_cmds = {ControlMode::PURELY_MANUAL ,1.5f, 1.5f, 180.0f, ChassisPathId::SKY_AREA};

static constexpr float kChannelValueMin = static_cast<float>(RmPocket::kChannelValueMin);
static constexpr float kChannelValueMid = static_cast<float>(RmPocket::kChannelValueMid);
static constexpr float kChannelValueMax = static_cast<float>(RmPocket::kChannelValueMax);
static constexpr float kJoyDeadBand = static_cast<float>(RmPocket::kJoyDeadBand);

static constexpr float kMaxDt = 0.02f;

enum class GlobalState : uint8_t {
    READY,  
    MOVE_TO_SKY_AREA,       //去天空块区域
    PICK_SKY_BLOCK,         //拿2天空块
    MOVE_TO_GROUND_AREA_1,  //去大地块区域
    PICK_GROUND_ONE_BLOCK,  //拿1大地块
    MOVE_TO_CHANGE_AREA_1,  //去交换区
    PUT_DOWM_1,             //放下2天空1大地块
    MOVE_TO_GROUND_AREA_2,  //再次去大地块区域
    PICK_TWO_GROUND_BLOCK,  //拿2大地块
    MOVE_TO_CHANGE_AREA_2,  //去交换区
    PUT_DOWM_2,             //放下2大地
    MOVE_TO_BALL,           //去拿球
    PICK_BALL,              //夹球
    MOVE_TO_CHANGE_AREA_3,  //去交换区
    PUT_DOWM_BALL,          //放下球
    FINISHED,               // 任务完成
    FAULT,                  // 异常
};
static GlobalState global_state = GlobalState::READY;
static bool fine_tune_latch = false;   // 一段hermite路径跑完，进入摇杆微调
static bool path_armed = false;        // 是否已经看到新路径的 done=false，防止吃上一条路径的旧 done



ControlMode control_mode = ControlMode::PURELY_MANUAL;
ControlMode last_control_mode = ControlMode::PURELY_MANUAL;


void RC_Data_Process(float dt);

void GlobalProcess(float dt);
void PurelyManualProcess(float dt);
void nextStep();
void StartPath(ChassisPathId path_id);
bool PathMoveStep(ChassisPathId path_id);
// void resetStep();

//为了避免冗长，这个专门用来让这个任务知晓各个机构的姿态
void TrygetPoses();

void controlTask(void *argument){

    TickType_t current = xTaskGetTickCount();

    for(;;){

        const float dt = DWT_GetDeltaT(&dwt_cnt);

        while(claw_state_sub.TryGet(&claw_state_msg)){
        }
        claw_control.observeFeedback(claw_state_msg);

        if(dt < kMaxDt){
            (void)imu_data_sub.TryGet(&imu_data_msg);
            if(rc_data_sub.TryGet(&rc_data_msg)){

                float rc_dt = DWT_GetDeltaT(&rc_dwt_cnt);

                // 第一次收到帧时 rc_dwt_cnt 还是 0，测出来是从开机到现在的总时间，
                // 必须丢弃；帧间隔异常大（比如掉线后恢复）也丢弃，用循环周期兜底。
                if(!rc_dt_inited || rc_dt > 0.05f){
                    rc_dt = dt;
                    rc_dt_inited = true;
                }

                RC_Data_Process(rc_dt);
                const auto claw_cmd = claw_control.update(rc_data_msg, claw_state_msg, rc_dt, HAL_GetTick());
                chassis_cmd_pub.Publish(chassis_cmd_msg);
                claw_cmd_pub.Publish(claw_cmd);
            }
        }

        vTaskDelayUntil(&current, 1);
    }
}

void RC_Data_Process(float dt){

    last_control_mode = control_mode;

    if(rc_data_msg.swD == RC_2_Pos_SW_State_t::DOWN){
        // 拨下来：整个底盘交给整车任务状态机
        control_mode = ControlMode::AUTOMATIC;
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
            PurelyManualProcess(dt);
        } break;
        case ControlMode::PATH_READY    : break;   // 底盘在 chassis_task 里原地锁住
        case ControlMode::PATH_TRACKING : break;   // 目标点由 chassis_task 计算
    }

}

void GlobalProcess(float dt){

    if(last_control_mode != ControlMode::AUTOMATIC){
        global_state = GlobalState::READY;
        fine_tune_latch = false;
        path_armed = false;
        chassis_cmd_msg.yaw_deg = vision_pose_msg.yaw_deg;  // 防止一进手动就转向 0°
    }

    const bool swE_edge = (rc_data_msg.swE == RC_BTN_SW_State_t::PRESSED) &&
                          (rc_data_msg.last_swE == RC_BTN_SW_State_t::RELEASED);

    switch (global_state) {

        case GlobalState::READY : {
            chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
            PurelyManualProcess(dt);          // 不推摇杆 = 停住
            // TODO: 机构回零 / 自检
            if(swE_edge){ nextStep(); }
        } break;

        case GlobalState::MOVE_TO_SKY_AREA : {
            if(!fine_tune_latch){
                // 阶段1：跑 Hermite 路径
                if(PathMoveStep(ChassisPathId::SKY_AREA)){
                    fine_tune_latch = true;
                    chassis_cmd_msg.yaw_deg = vision_pose_msg.yaw_deg;
                }
            } else {
                // 阶段2：摇杆微调，按 swE 确认进入下一步
                chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
                PurelyManualProcess(dt);
                if(swE_edge){ nextStep(); }
            }
        } break;

        case GlobalState::PICK_SKY_BLOCK : {
            chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
            PurelyManualProcess(dt);          // 夹取时也能微调
            // TODO 机构：取2天空块
            if(swE_edge){ nextStep(); }
        } break;

        case GlobalState::MOVE_TO_GROUND_AREA_1 : {
            if(!fine_tune_latch){
                if(PathMoveStep(ChassisPathId::GROUND_AREA_1)){
                    fine_tune_latch = true;
                    chassis_cmd_msg.yaw_deg = vision_pose_msg.yaw_deg;
                }
            } else {
                chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
                PurelyManualProcess(dt);
                if(swE_edge){ nextStep(); }
            }
        } break;

        case GlobalState::PICK_GROUND_ONE_BLOCK : {
            chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
            PurelyManualProcess(dt);
            // TODO 机构：取1大地块
            if(swE_edge){ nextStep(); }
        } break;

        case GlobalState::MOVE_TO_CHANGE_AREA_1 : {
            if(!fine_tune_latch){
                if(PathMoveStep(ChassisPathId::CHANGE_AREA_1)){
                    fine_tune_latch = true;
                    chassis_cmd_msg.yaw_deg = vision_pose_msg.yaw_deg;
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
            // TODO 机构：放下2天空+1大地
            if(swE_edge){ nextStep(); }
        } break;

        case GlobalState::MOVE_TO_GROUND_AREA_2 : {
            if(!fine_tune_latch){
                if(PathMoveStep(ChassisPathId::GROUND_AREA_2)){
                    fine_tune_latch = true;
                    chassis_cmd_msg.yaw_deg = vision_pose_msg.yaw_deg;
                }
            } else {
                chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
                PurelyManualProcess(dt);
                if(swE_edge){ nextStep(); }
            }
        } break;

        case GlobalState::PICK_TWO_GROUND_BLOCK : {
            chassis_cmd_msg.cmd_type = ControlMode::PURELY_MANUAL;
            PurelyManualProcess(dt);
            // TODO 机构：取2大地块
            if(swE_edge){ nextStep(); }
        } break;

        case GlobalState::MOVE_TO_CHANGE_AREA_2 : {
            if(!fine_tune_latch){
                if(PathMoveStep(ChassisPathId::CHANGE_AREA_2)){
                    fine_tune_latch = true;
                    chassis_cmd_msg.yaw_deg = vision_pose_msg.yaw_deg;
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
            // TODO 机构：放下2大地块
            if(swE_edge){ nextStep(); }
        } break;

        case GlobalState::MOVE_TO_BALL : {
            if(!fine_tune_latch){
                if(PathMoveStep(ChassisPathId::BALL)){
                    fine_tune_latch = true;
                    chassis_cmd_msg.yaw_deg = vision_pose_msg.yaw_deg;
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
            // TODO 机构：夹球
            if(swE_edge){ nextStep(); }
        } break;

        case GlobalState::MOVE_TO_CHANGE_AREA_3 : {
            if(!fine_tune_latch){
                if(PathMoveStep(ChassisPathId::CHANGE_AREA_3)){
                    fine_tune_latch = true;
                    chassis_cmd_msg.yaw_deg = vision_pose_msg.yaw_deg;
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
            // TODO 机构：放下球
            if(swE_edge){ nextStep(); }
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
    //chassis_cmd_msg.yaw_deg = imu_data_msg.yaw_deg + manual_yaw_deg_speed * dt;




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

    global_state = static_cast<GlobalState>(
        static_cast<uint8_t>(global_state) + 1U);
}
