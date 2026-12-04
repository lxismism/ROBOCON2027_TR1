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

/*------------------------------------------------以下为 路径跟踪 参数--------------------------------------------------------*/
static HermitePath chassis_path{};
static S_RampPlanner planner_path_speed{};

// 路径跟踪位置环
// 速度大小由前馈给定；积分项面对恒定的横向偏差会一直累积（积分饱和），破坏匀速，所以 Ki = 0。
static PID_t pid_x_track{.Kp = 1.1f, .Ki = 0.0f, .Kd = 0.0f,
    .IntegralLimit = 0.0f, .Maxout = 2.5f, .DeadBand = 0.01f, .Improve = Derivative_On_Measurement};
static PID_t pid_y_track{.Kp = 1.1f, .Ki = 0.0f, .Kd = 0.0f,
    .IntegralLimit = 0.0f, .Maxout = 2.5f, .DeadBand = 0.01f, .Improve = Derivative_On_Measurement};

static constexpr float kPathSpeed     = 2.2f;    // 巡航速度 m/s
static constexpr float kPathLookahead = 0.35f;   // 前馈距离 m，用于取前馈方向
static constexpr float kPathAccel     = 18.0f;    // 加速度 m/s^2
static constexpr float kPathJerk      = 60.0f;   // jerk m/s^3
static constexpr float kPathBrakeDist = 0.5f;    // 距终点这么远开始线性降速 m
static constexpr float kPathLatAccel  = 1.2f;    // 等效侧向加速度 m/s^2，越小越保守
static constexpr float kPathAngleSpan = 0.8f;    // 转弯减速前瞻距离 m
static constexpr float kPathAngleDead = 3.0f;    // 转向角死区，度；小于它视为直线

// 写死参数的路径：每行 = {ax3, ax2, ax1, ax0, ay3, ay2, ay1, ay0}

static constexpr uint8_t kChassisPathSegNum = 6U;
static constexpr float kChassisPathCoef[HermitePath::kMaxSegNum][8] = {
    { 0.095186f, -0.108424f, -0.055462f, 0.000000f, 0.610557f, -0.375216f, 0.733859f, 0.000000f },  // 段0 (0.000,0.000) -> (-0.069,0.969)
{ -0.028226f, 0.042644f, 0.003882f, -0.068700f, -0.191916f, 0.268029f, 0.531886f, 0.969200f },  // 段1 (-0.069,0.969) -> (-0.050,1.577)
{ 0.119161f, -0.584165f, 0.006704f, -0.050400f, 0.034288f, -0.394707f, 0.734519f, 1.577200f },  // 段2 (-0.050,1.577) -> (-0.509,1.951)
{ 0.702683f, -1.130022f, -0.547961f, -0.508700f, -0.053144f, 0.040557f, 0.032687f, 1.951300f },  // 段3 (-0.509,1.951) -> (-1.484,1.971)
{ 0.250754f, -0.155619f, -0.441035f, -1.484000f, 0.231788f, -0.633137f, -0.028751f, 1.971400f },  // 段4 (-1.484,1.971) -> (-1.830,1.541)
{ 0.159063f, -0.093652f, -0.000012f, -1.829900f, -0.163038f, 0.223277f, -0.639939f, 1.541300f },  // 段5 (-1.830,1.541) -> (-1.764,0.962)
};

// 随机起点hermite路径的预设点：第0个点运行时用当前位姿覆盖，剩下点按顺序填写。

//坐标
static constexpr HermitePath::Point kRandomPoints[] = {
    {0.0f, 0.0f},       // 起点（运行时覆盖）
    {-1.3f, 1.3f},      // 中间点
    {-0.5f, 2.1f},      // 终点
};

//方向向量
static constexpr HermitePath::Direction kRandomDirs[] = {
    {0.0f, 0.0f},       // 起点方向（运行时计算）
    {0.0f, 1.0f},       // 中间点方向
    {1.0f, 1.0f},       // 终点方向
};

static constexpr uint8_t kRandomPointNum =
    static_cast<uint8_t>(sizeof(kRandomPoints) / sizeof(kRandomPoints[0]));
static constexpr uint8_t kRandomDirNum =
    static_cast<uint8_t>(sizeof(kRandomDirs) / sizeof(kRandomDirs[0]));

static_assert(kRandomDirNum == kRandomPointNum,
    "Open your eyes and take a good look! The number of rows in kRandomPoints and kRandomDirs must be consistent");
static_assert(kRandomPointNum >= 2U && kRandomPointNum <= (HermitePath::kMaxSegNum + 1U),
    "hey guy, kRandomPointNum must be between 2 and 8 [o_o]");

enum class ChassisPathMode : uint8_t {
    FIXED = 0,          // 跑写死系数的路径
    RANDOM_START,       // 以启动瞬间位姿为起点
};

static constexpr ChassisPathMode kChassisPathMode = ChassisPathMode::FIXED;   // ← 在这里选模式

static ControlMode last_cmd_type = ControlMode::PURELY_MANUAL;
static float path_progress = 0.0f;              // 已走过的弧长，只进不退

/*-------------------------------------------------以上为 路径跟踪 参数---------------------------------------------------*/


void ChassisForAuto();
void ChassisForManual();
void ChassisForPathReady();       
void ChassisForPathTracking();
void rebuildPath(); 

void chassisTask(void *argument){
    
    TickType_t current = xTaskGetTickCount();

    planner_x.init(kXMaxAccel);
    planner_y.init(kYMaxAccel);
    planner_yaw.init(kYawMaxAccel);


    planner_path_speed.init(kPathJerk); 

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
                    rebuildPath(); 
                }
                last_cmd_type = chassis_cmd_msg.cmd_type;
            }
            //------------------------------------
            switch (chassis_cmd_msg.cmd_type) {

                case ControlMode::AUTOMATIC :{
                    ChassisForAuto();
                } break;
                case ControlMode::PURELY_MANUAL :{
                    ChassisForManual();
                } break;
                case ControlMode::PATH_READY :{        
                    ChassisForPathReady();
                } break;
                case ControlMode::PATH_TRACKING :{ 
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

// 路径在 [s0, s0+len] 内的转向角（弧度）。
static float pathTurnAngle(float s0, float len){
    const float total = chassis_path.getTotalLength();
    float s1 = s0 + len;
    if(s1 > total) s1 = total;

    const HermitePath::PathTarget a = chassis_path.sample(s0);
    const HermitePath::PathTarget b = chassis_path.sample(s1);

    const float ang0 = std::atan2(a.ty, a.tx);
    const float ang1 = std::atan2(b.ty, b.tx);

    return std::fabs(math_utils::WrapAngle(ang1 - ang0, -kPI, kPI));
}

// 前方转向角 → 速度上限；
static float cornerSpeedLimitByAngle(float s0){
    static constexpr float kNoLimit = 1.0e6f;
    static constexpr uint8_t kSpanNum = 3U;

    const float sub_len = kPathAngleSpan / static_cast<float>(kSpanNum);
    const float dead = kPathAngleDead * kDegToRad;

    float limit = kNoLimit;

    for(uint8_t i = 0U; i < kSpanNum; ++i){
        const float a = s0 + sub_len * static_cast<float>(i);
        const float dpsi = pathTurnAngle(a, sub_len);

        if(dpsi < dead) continue;

        const float v = std::sqrt(kPathLatAccel * sub_len / dpsi);   // = sqrt(a_lat / κ_avg)
        if(v < limit) limit = v;
    }

    return limit;
}


void ChassisForPathTracking(){
    if(chassis_cmd_msg.cmd_type != ControlMode::PATH_TRACKING) return;

    if(!chassis_path.isValid()){
        SteerChassis_solver.stop();
        return;
    }

    const float pose_x = chassis_FK_pose_msg.x;
    const float pose_y = chassis_FK_pose_msg.y;
    const float total_s = chassis_path.getTotalLength();

    // 当前位姿在路径上的投影；进度只进不退
    float s_proj = chassis_path.project(pose_x, pose_y);
    if(s_proj < path_progress) s_proj = path_progress;
    path_progress = s_proj;

    // 剩余路程 → 收尾降速
    float speed_scale = (total_s - s_proj) / kPathBrakeDist;  //剩余距离 跟 kPathBrakeDist 的比值，用于重点前线性减速
    math_utils::Clamp(speed_scale, 0.0f, 1.0f); //剩余距离大于kPathBrakeDist时，按照原速跑
    const float v_end_tar = kPathSpeed * speed_scale;            
    const float v_corner = cornerSpeedLimitByAngle(s_proj);              // 过弯限速
    const float v_tar = (v_corner < v_end_tar) ? v_corner : v_end_tar;  
    const float v_ref = planner_path_speed.computeOutput(v_tar, kPathAccel);   

    // 前馈方向取前方 L 处的切线，拐角可以提前打方向
    float s_look = s_proj + kPathLookahead;
    if(s_look > total_s) s_look = total_s;
    const HermitePath::PathTarget look = chassis_path.sample(s_look);

    // 位置环参考用投影点本身，只修正横向偏差
    const HermitePath::PathTarget ref = chassis_path.sample(s_proj);

    ChassisTwist twist{};
    twist.vx = PID_Calculate(&pid_x_track, pose_x, ref.x, v_ref * look.tx);
    twist.vy = PID_Calculate(&pid_y_track, pose_y, ref.y, v_ref * look.ty);

    // yaw 锁 0
    const float yaw_now = chassis_FK_pose_msg.yaw_deg;
    const float yaw_ref = yaw_now + math_utils::WrapAngle(0.0f - yaw_now, -180.0f, 180.0f);
    twist.deg_omega = PID_Calculate(&pid_deg_pos, yaw_now, yaw_ref);

    SteerChassis_solver.run(twist);
}

void rebuildPath(){
    if(kChassisPathMode == ChassisPathMode::FIXED){
        chassis_path.setCoef(kChassisPathCoef, kChassisPathSegNum);
        return;
    }

    HermitePath::Point points[HermitePath::kMaxSegNum + 1U]{};
    HermitePath::Direction dirs[HermitePath::kMaxSegNum + 1U]{};

    for(uint8_t i = 0U; i < kRandomPointNum; ++i){
        points[i] = kRandomPoints[i];
        dirs[i] = kRandomDirs[i];
    }

    // 起点用当前位姿覆盖，起点切线为：起点指向下一个点的向量（不归一化）
    points[0].x = chassis_FK_pose_msg.x;
    points[0].y = chassis_FK_pose_msg.y;
    dirs[0].x = points[1].x - points[0].x;
    dirs[0].y = points[1].y - points[0].y;

    chassis_path.setPath(points, dirs, kRandomPointNum);
}