/**
 * @file chassis_task.cpp
 * @author lxlx (1729649497@qq.com)
 * @brief 
 * @version 0.1
 * @date 2026-10-07
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#include "chassis_task.h"
#include "chassis_solution.hpp"
#include "MotorBase.hpp"
#include "djiMotor.hpp"
#include "vescMotor.hpp"

#include "com_config.h"

#include "topics.hpp"
#include "topic_pool.hpp"

#include "pid_controller.hpp"

#include "ramp_planner.hpp"
#include "hermite_path.hpp"       
#include "math_utils.hpp"         


osThreadId_t Chassis_TaskHandle;

extern std::array<C620Motor*, kWheelNum> chassis_dirmotors;
extern std::array<VESCMotor*, kWheelNum> chassis_drivemotors;
SteerChassis SteerChassis_solver(chassis_dirmotors, chassis_drivemotors);

static TypedTopicPublisher<pub_chassis_FK_pose> chassis_FK_pose_pub("chassis_FK_pose");
static pub_chassis_FK_pose chassis_FK_pose_msg{};

static TypedTopicSubscriber<pub_chassis_cmd> chassis_cmd_sub("chassis_cmd", 8U);
static pub_chassis_cmd chassis_cmd_msg{};

static TypedTopicSubscriber<pub_imu_data> imu_data_sub("imu_data", 8U);
static pub_imu_data imu_data_msg{};

PID_t pid_x_pos{.Kp = 1.0f, .Ki = 0.4f, .Kd = 0.3f, 
    .IntegralLimit = 1.5f, .Maxout = 1.5f, .DeadBand = 0.01f, .Improve = Derivative_On_Measurement};
PID_t pid_y_pos{.Kp = 1.0f, .Ki = 0.4f, .Kd = 0.3f, 
    .IntegralLimit = 1.5f, .Maxout = 1.5f, .DeadBand = 0.01f, .Improve = Derivative_On_Measurement};
PID_t pid_deg_pos{.Kp = 2.0f, .Ki = 0.1f, .Kd = 0.0f, 
    .IntegralLimit = 720.0f, .Maxout = 720.0f, .DeadBand = 0.01f, .Improve = Derivative_On_Measurement};
S_RampPlanner planner_x{};
S_RampPlanner planner_y{};
S_RampPlanner planner_yaw{};

static constexpr float kXMaxAccel = 4.75f;
static constexpr float kYMaxAccel = 4.75f;
static constexpr float kYawMaxAccel = 2700.0f;

/*------------------------------路径跟踪 参数------------------------------*/
static HermitePath chassis_path{};
static S_RampPlanner planner_path_speed{};

// 路径跟踪专用的位置环，只用 P：
// 速度大小由前馈给定；积分项面对恒定的横向偏差会一直累积（积分饱和），破坏匀速，所以 Ki = 0。
static PID_t pid_x_track{.Kp = 1.0f, .Ki = 0.0f, .Kd = 0.0f,
    .IntegralLimit = 0.0f, .Maxout = 1.5f, .DeadBand = 0.01f, .Improve = Derivative_On_Measurement};
static PID_t pid_y_track{.Kp = 1.0f, .Ki = 0.0f, .Kd = 0.0f,
    .IntegralLimit = 0.0f, .Maxout = 1.5f, .DeadBand = 0.01f, .Improve = Derivative_On_Measurement};

static constexpr float kPathSpeed     = 0.9f;   // 巡航速度 m/s
static constexpr float kPathLookahead = 0.3f;   // 前瞻距离 m，只用于取前馈方向
static constexpr float kPathAccel     = 1.0f;   // 速度斜坡的加速度 m/s^2
static constexpr float kPathJerk      = 5.0f;   // 速度斜坡的加加速度 m/s^3
static constexpr float kPathBrakeDist = 1.0f;   // 距终点这么远开始线性降速 m

static ControlMode last_cmd_type = ControlMode::PURELY_MANUAL;
static float path_progress = 0.0f;              // 已走过的弧长，只进不退
/*------------------------------路径跟踪 参数------------------------------*/


void ChassisForAuto();
void ChassisForManual();
void ChassisForPathReady();       
void ChassisForPathTracking(); 

void chassisTask(void *argument){
    
    TickType_t current = xTaskGetTickCount();

    planner_x.init(kXMaxAccel);
    planner_y.init(kYMaxAccel);
    planner_yaw.init(kYawMaxAccel);

    chassis_path.init();                 // 【新增】建立路径点表
    planner_path_speed.init(kPathJerk);  // 【新增】

    vTaskDelayUntil(&current, 500);
    for(;;)
    {
        (void)imu_data_sub.TryGet(&imu_data_msg);

        if(!SteerChassis_solver.HasHoming()){
            SteerChassis_solver.homing();
        } else{
            SteerChassis_solver.updateChassisState(imu_data_msg);
            chassis_FK_pose_msg.x = SteerChassis_solver.getChassisPose().x;
            chassis_FK_pose_msg.y = SteerChassis_solver.getChassisPose().y;
            chassis_FK_pose_msg.yaw_deg = SteerChassis_solver.getChassisPose().yaw_deg;
            chassis_FK_pose_pub.Publish(chassis_FK_pose_msg);

            (void) chassis_cmd_sub.TryGet(&chassis_cmd_msg);
            // 【新增】进入跟踪的瞬间，重置进度和控制器状态-------------------------
            if(chassis_cmd_msg.cmd_type != last_cmd_type){
                if(chassis_cmd_msg.cmd_type == ControlMode::PATH_TRACKING){
                    path_progress = 0.0f;
                    PID_Reset(&pid_x_track);
                    PID_Reset(&pid_y_track);
                    PID_Reset(&pid_deg_pos);
                    planner_path_speed.reset();
                }
                last_cmd_type = chassis_cmd_msg.cmd_type;
            }
            //------------------------------------
            switch (chassis_cmd_msg.cmd_type) {

                case ControlMode::AUTOMATIC     :{
                    ChassisForAuto();
                } break;
                case ControlMode::PURELY_MANUAL :{
                    ChassisForManual();
                } break;
                case ControlMode::PATH_READY    :{          // 【新增】
                    ChassisForPathReady();
                } break;
                case ControlMode::PATH_TRACKING :{          // 【新增】
                    ChassisForPathTracking();
                } break;

            }

        }

        vTaskDelayUntil(&current, 1);
    }
}

void ChassisForAuto(){
    if(chassis_cmd_msg.cmd_type != ControlMode::AUTOMATIC) return;

    ChassisTwist twist{};

    float ramp_x{};
    float ramp_y{};
    float ramp_yaw{};

    ramp_x = planner_x.computeOutput(chassis_cmd_msg.x_tar, 1.5f);
    twist.vx = 
    PID_Calculate(&pid_x_pos, chassis_FK_pose_msg.x, ramp_x, planner_x.getAccel());

    ramp_y = planner_y.computeOutput(chassis_cmd_msg.y_tar, 1.5f);
    twist.vy =  
    PID_Calculate(&pid_y_pos, chassis_FK_pose_msg.y, ramp_y, planner_y.getAccel());


    const float yaw_now = chassis_FK_pose_msg.yaw_deg;                 // 窗口值 [-180,180)
    const float yaw_ref = yaw_now + math_utils::WrapAngle(
                                    chassis_cmd_msg.yaw_deg - yaw_now, -180.0f, 180.0f);
    ramp_yaw = planner_yaw.computeOutput(yaw_ref, 720.0f);
    twist.deg_omega = PID_Calculate(&pid_deg_pos, yaw_now, ramp_yaw, planner_yaw.getAccel());

    SteerChassis_solver.run(twist);
    
}

void ChassisForManual(){
    if(chassis_cmd_msg.cmd_type != ControlMode::PURELY_MANUAL) return;

    ChassisTwist twist{};
    
    twist.vx = chassis_cmd_msg.x_tar;
    twist.vy = chassis_cmd_msg.y_tar;

    const float yaw_now = chassis_FK_pose_msg.yaw_deg;                 // 窗口值 [-180,180)
    const float yaw_ref = yaw_now + math_utils::WrapAngle(
                                    chassis_cmd_msg.yaw_deg - yaw_now, -180.0f, 180.0f);
    twist.deg_omega = PID_Calculate(&pid_deg_pos, yaw_now, yaw_ref);

    SteerChassis_solver.run(twist);
}

void ChassisForPathReady(){
    if(chassis_cmd_msg.cmd_type != ControlMode::PATH_READY) return;
    SteerChassis_solver.stop();
}

void ChassisForPathTracking(){
    if(chassis_cmd_msg.cmd_type != ControlMode::PATH_TRACKING) return;

    const float pose_x = chassis_FK_pose_msg.x;
    const float pose_y = chassis_FK_pose_msg.y;
    const float total_s = chassis_path.getTotalLength();

    // 1. 当前位姿在路径上的投影；进度只进不退
    float s_proj = chassis_path.project(pose_x, pose_y);
    if(s_proj < path_progress) s_proj = path_progress;
    path_progress = s_proj;

    // 2. 剩余路程 → 收尾降速
    float speed_scale = (total_s - s_proj) / kPathBrakeDist;
    math_utils::Clamp(speed_scale, 0.0f, 1.0f);
    const float v_ref = planner_path_speed.computeOutput(kPathSpeed * speed_scale, kPathAccel);

    // 3. 前馈方向取前方 L 处的切线，拐角可以提前打方向
    float s_look = s_proj + kPathLookahead;
    if(s_look > total_s) s_look = total_s;
    const HermitePath::PathTarget look = chassis_path.sample(s_look);

    // 4. 位置环参考用投影点本身，只修正横向偏差
    const HermitePath::PathTarget ref = chassis_path.sample(s_proj);

    ChassisTwist twist{};
    twist.vx = PID_Calculate(&pid_x_track, pose_x, ref.x, v_ref * look.tx);
    twist.vy = PID_Calculate(&pid_y_track, pose_y, ref.y, v_ref * look.ty);

    // 5. yaw 锁 0
    const float yaw_now = chassis_FK_pose_msg.yaw_deg;
    const float yaw_ref = yaw_now + math_utils::WrapAngle(0.0f - yaw_now, -180.0f, 180.0f);
    twist.deg_omega = PID_Calculate(&pid_deg_pos, yaw_now, yaw_ref);

    SteerChassis_solver.run(twist);
}