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
#include <stddef.h>      


osThreadId_t Chassis_TaskHandle;

extern std::array<C620Motor*, kWheelNum> chassis_dirmotors;
extern std::array<VESCMotor*, kWheelNum> chassis_drivemotors;
SteerChassis SteerChassis_solver(chassis_dirmotors, chassis_drivemotors);

// static TypedTopicPublisher<pub_chassis_FK_pose> chassis_FK_pose_pub("chassis_FK_pose");
// static pub_chassis_FK_pose chassis_FK_pose_msg{};

static TypedTopicSubscriber<pub_vision_pose> vision_pose_sub("vision_pose", 8U);
static pub_vision_pose vision_pose_msg{};


static TypedTopicSubscriber<pub_chassis_cmd> chassis_cmd_sub("chassis_cmd", 8U);
static pub_chassis_cmd chassis_cmd_msg{};

static TypedTopicSubscriber<pub_imu_data> imu_data_sub("imu_data", 8U);
static pub_imu_data imu_data_msg{};
static TypedTopicPublisher<pub_chassis_path_state> chassis_path_state_pub("chassis_path_state");
static pub_chassis_path_state chassis_path_state_msg{};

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

// 路径跟踪专用的位置环，只用 P：
// 速度大小由前馈给定；积分项面对恒定的横向偏差会一直累积（积分饱和），破坏匀速，所以 Ki = 0。
static PID_t pid_x_track{.Kp = 1.0f, .Ki = 0.0f, .Kd = 0.0f,
    .IntegralLimit = 0.0f, .Maxout = 2.5f, .DeadBand = 0.01f, .Improve = Derivative_On_Measurement};
static PID_t pid_y_track{.Kp = 1.0f, .Ki = 0.0f, .Kd = 0.0f,
    .IntegralLimit = 0.0f, .Maxout = 2.5f, .DeadBand = 0.01f, .Improve = Derivative_On_Measurement};

static constexpr float kPathSpeed     = 1.3f;   // 巡航速度 m/s
static constexpr float kPathLookahead = 0.41f;   // 前瞻距离 m，只用于取前馈方向
static constexpr float kPathAccel     = 5.0f;   // 速度斜坡的加速度 m/s^2
static constexpr float kPathJerk      = 60.0f;   // 速度斜坡的jerk m/s^3
static constexpr float kPathBrakeDist = 0.5f;   // 距终点这么远开始线性降速 m
static constexpr float kPathLatAccel  = 1.2f;   // 等效侧向加速度 m/s^2，越小越保守
static constexpr float kPathAngleSpan = 0.8f;   // 转弯减速前瞻距离 m
static constexpr float kPathAngleDead = 3.0f;    // 转向角死区，度；小于它视为直线
static constexpr float kPathDoneSpeed = 0.2f;   // 到位速度阈值 m/s
static constexpr float kPathDoneDist  = 0.2f;   // 到位剩余弧长阈值 m

// 写死参数的路径：每行 = {ax3, ax2, ax1, ax0, ay3, ay2, ay1, ay0}
// kChassisPathSegNum 是实际使用的段数，表的行数固定为 kMaxSegNum，多出来的行不读
static constexpr uint8_t kChassisPathSegNum = 1U;
static constexpr float kChassisPathCoef[HermitePath::kMaxSegNum][8] = {
    { 0.105042f, -1.106553f, -0.473089f, 0.000000f, -5.560916f, 8.496343f, 1.747472f, 0.000000f },  // 段0 (0.000,0.000) -> (-1.475,4.683)
};

/*------------------------------ 以下为 路径表 ------------------------------*/
// 每条路径：第 0 个点是起点占位，运行时用当前位姿覆盖；其余点按顺序填写

//启动区去天空块区
static constexpr HermitePath::Point kPathMoveToSkyAreaPoints[] = {
    {0.0f, 0.0f},       // 起点（运行时用 vision 位姿覆盖，这里写什么都行）
    {-0.85f,4.454f},
};
static constexpr HermitePath::Direction kPathMoveToSkyAreaDirs[] = {
    {0.0f, 0.0f},       // 起点方向（运行时自动算，这里写什么都行）
    {-0.85f,4.454f},
};

//天空块区去大地块区
static constexpr HermitePath::Point kPathMoveToGroundArea1Points[] = {
    {-1.409f, 4.437f},
    {-1.614f, 1.703f},
    {-2.544f, 0.81f},
    {-4.316f, 0.687f},
    {-7.604f, 0.709f},
    {-8.682f, 1.047f},
    {-9.468f, 1.253f},
};
static constexpr HermitePath::Direction kPathMoveToGroundArea1Dirs[] = {
    {-0.069f, -0.924f},
    {-0.285f, -0.91f},
    {-0.752f, -0.283f},
    {-1.661f, -0.033f},
    {-0.554f, 0.08f},
    {-0.412f, 0.141f},
    {-0.491f, 0.0f},
};

//大地块区去交换区
static constexpr HermitePath::Point kPathMoveToChangeArea1Points[] = {
    {-9.536f, 1.075f},
    {-8.617f, 1.966f},
    {-4.792f, 1.975f},
};
static constexpr HermitePath::Direction kPathMoveToChangeArea1Dirs[] = {
    {0.319f, 1.181f},
    {2.206f, 0.0f},
    {2.794f, 0.0f},
};

//交换区回大地块区
static constexpr HermitePath::Point kPathMoveToGroundArea2Points[] = {
    {-4.633f, 1.975f},
    {-7.836f, 1.975f},
    {-8.982f, 1.862f},
    {-9.536f, 1.037f},
};
static constexpr HermitePath::Direction kPathMoveToGroundArea2Dirs[] = {
    {-1.011f, 0.0f},
    {-0.705f, -0.018f},
    {-0.332f, -0.299f},
    {-0.197f, -0.631f},
};

//大地块区回交换区
static constexpr HermitePath::Point kPathMoveToChangeArea2Points[] = {
    {-9.517f, 0.766f},
    {-8.607f, 1.881f},
    {-7.679f, 1.975f},
    {-4.736f, 1.975f},
};
static constexpr HermitePath::Direction kPathMoveToChangeArea2Dirs[] = {
    {0.456f, 0.988f},
    {0.634f, 0.051f},
    {1.489f, 0.0f},
    {1.619f, 0.0f},
};

//交换区去拿球区
static constexpr HermitePath::Point kPathMoveToBallPoints[] = {
    {-4.792f, 1.975f},
    {-7.814f, 1.975f},
    {-8.956f, 2.049f},
    {-9.526f, 3.203f},
    {-9.75f, 5.0f},
};
static constexpr HermitePath::Direction kPathMoveToBallDirs[] = {
    {-1.581f, 0.0f},
    {-0.892f, 0.016f},
    {-0.348f, 0.218f},
    {-0.15f, 0.844f},
    {0.0f, 0.988f},
};

//拿球区区回交换区
static constexpr HermitePath::Point kPathMoveToChangeArea3Points[] = {
    {-9.714f, 4.506f},
    {-9.554f, 3.006f},
    {-9.011f, 2.069f},
    {-7.836f, 1.975f},
    {-4.716f, 1.975f},
};
static constexpr HermitePath::Direction kPathMoveToChangeArea3Dirs[] = {
    {0.045f, -0.724f},
    {0.197f, -0.872f},
    {0.675f, -0.253f},
    {1.182f, 0.0f},
    {1.716f, 0.0f},
};
/*------------------------------ 以上为 路径表 ------------------------------*/

struct PathPreset{
    const HermitePath::Point     *points;
    const HermitePath::Direction *dirs;
    uint8_t point_num;
};

template<typename P, typename D, size_t N>
constexpr PathPreset makePreset(const P (&points)[N], const D (&dirs)[N]){
    static_assert(N >= 2U && N <= (static_cast<size_t>(HermitePath::kMaxSegNum) + 1U),
        "每条路径的点数必须在 2~8");
    return PathPreset{points, dirs, static_cast<uint8_t>(N)};
}

static constexpr PathPreset kPathPresets[] = {
    makePreset(kPathMoveToSkyAreaPoints, kPathMoveToSkyAreaDirs),   // SKY_AREA
    makePreset(kPathMoveToGroundArea1Points, kPathMoveToGroundArea1Dirs),   // GROUND_AREA_1  待测量
    makePreset(kPathMoveToChangeArea1Points, kPathMoveToChangeArea1Dirs),   // CHANGE_AREA_1  
    makePreset(kPathMoveToGroundArea2Points, kPathMoveToGroundArea2Dirs),   // GROUND_AREA_2  
    makePreset(kPathMoveToChangeArea2Points, kPathMoveToChangeArea2Dirs),   // CHANGE_AREA_2  
    makePreset(kPathMoveToBallPoints, kPathMoveToBallDirs),   // BALL           
    makePreset(kPathMoveToChangeArea3Points, kPathMoveToChangeArea3Dirs),   // CHANGE_AREA_3  
};

static constexpr uint8_t kPathPresetNum =
    static_cast<uint8_t>(sizeof(kPathPresets) / sizeof(kPathPresets[0]));

static_assert(kPathPresetNum == static_cast<uint8_t>(ChassisPathId::PATH_NUM),
    "kPathPresets 的条目数必须和 ChassisPathId 一致");

enum class ChassisPathMode : uint8_t {
    FIXED = 0,          // 跑写死系数的路径
    RANDOM_START,       // 以启动瞬间位姿为起点
};

static constexpr ChassisPathMode kChassisPathMode = ChassisPathMode::RANDOM_START;   // ← 在这里选模式

static ControlMode last_cmd_type = ControlMode::PURELY_MANUAL;
static float path_progress = 0.0f;              // 已走过的弧长，只进不退

/*-------------------------------------------------以上为 路径跟踪 参数---------------------------------------------------*/


void ChassisForAuto();
void ChassisForManual();
void ChassisForPathReady();       
void ChassisForPathTracking();
void rebuildPath(uint8_t path_id);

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
        (void)vision_pose_sub.TryGet(&vision_pose_msg);

        if(!SteerChassis_solver.HasHoming()){
            SteerChassis_solver.homing();
        } else{
            SteerChassis_solver.updateChassisState(imu_data_msg);
            // vision_pose_msg.x = SteerChassis_solver.getChassisPose().x;
            // vision_pose_msg.y = SteerChassis_solver.getChassisPose().y;
            // vision_pose_msg.yaw_deg = SteerChassis_solver.getChassisPose().yaw_deg;
            // chassis_FK_pose_pub.Publish(vision_pose_msg);

            (void) chassis_cmd_sub.TryGet(&chassis_cmd_msg);
            // 进入跟踪的瞬间，重置进度和控制器状态-------------------------
            if(chassis_cmd_msg.cmd_type != last_cmd_type){
                if(chassis_cmd_msg.cmd_type == ControlMode::PATH_TRACKING){
                    path_progress = 0.0f;
                    PID_Reset(&pid_x_track);
                    PID_Reset(&pid_y_track);
                    PID_Reset(&pid_deg_pos);
                    planner_path_speed.reset();
                    rebuildPath(static_cast<uint8_t>(chassis_cmd_msg.path_id));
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
                case ControlMode::PATH_READY    :{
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
    PID_Calculate(&pid_x_pos, vision_pose_msg.x, ramp_x, planner_x.getAccel());

    ramp_y = planner_y.computeOutput(chassis_cmd_msg.y_tar, 1.5f);
    twist.vy =  
    PID_Calculate(&pid_y_pos, vision_pose_msg.y, ramp_y, planner_y.getAccel());


    const float yaw_now = vision_pose_msg.yaw_deg;                 // 窗口值 [-180,180)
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

    const float yaw_now = vision_pose_msg.yaw_deg;                 // 窗口值 [-180,180)
    const float yaw_ref = yaw_now + math_utils::WrapAngle(
                                    chassis_cmd_msg.yaw_deg - yaw_now, -180.0f, 180.0f);
    twist.deg_omega = PID_Calculate(&pid_deg_pos, yaw_now, yaw_ref);

    SteerChassis_solver.run(twist);
}

void ChassisForPathReady(){
    if(chassis_cmd_msg.cmd_type != ControlMode::PATH_READY) return;
    SteerChassis_solver.stop();
}

// 路径在 [s0, s0+len] 内的转向角（弧度）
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

// 前方转向角 → 速度上限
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

    const float pose_x = vision_pose_msg.x;
    const float pose_y = vision_pose_msg.y;
    const float total_s = chassis_path.getTotalLength();

    // 当前位姿在路径上的投影；进度只进不退
    float s_proj = chassis_path.project(pose_x, pose_y);
    if(s_proj < path_progress) s_proj = path_progress;
    path_progress = s_proj;

    // 到位判断：实际速度足够低，且离路径终点足够近
    const ChassisTwist actual_twist = SteerChassis_solver.getChassisTwist();
    const float actual_speed = std::sqrt(actual_twist.vx * actual_twist.vx +
                                         actual_twist.vy * actual_twist.vy);
    const bool done = (actual_speed < kPathDoneSpeed) && ((total_s - s_proj) < kPathDoneDist);
    if(done != chassis_path_state_msg.done){
        chassis_path_state_msg.done = done;
        chassis_path_state_pub.Publish(chassis_path_state_msg);
    }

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
    const float yaw_now = vision_pose_msg.yaw_deg;
    const float yaw_ref = yaw_now + math_utils::WrapAngle(0.0f - yaw_now, -180.0f, 180.0f);
    twist.deg_omega = PID_Calculate(&pid_deg_pos, yaw_now, yaw_ref);

    SteerChassis_solver.run(twist);
}

void rebuildPath(uint8_t path_id){
    // 新路径一开始，先把到位标志清掉并广播
    chassis_path_state_msg.done = false;
    chassis_path_state_pub.Publish(chassis_path_state_msg);

    if(kChassisPathMode == ChassisPathMode::FIXED){
        chassis_path.setCoef(kChassisPathCoef, kChassisPathSegNum);
        return;
    }

    if(path_id >= kPathPresetNum){
        chassis_path.clear();
        return;
    }

    const PathPreset &preset = kPathPresets[path_id];

    HermitePath::Point points[HermitePath::kMaxSegNum + 1U]{};
    HermitePath::Direction dirs[HermitePath::kMaxSegNum + 1U]{};

    for(uint8_t i = 0U; i < preset.point_num; ++i){
        points[i] = preset.points[i];
        dirs[i] = preset.dirs[i];
    }

    // 起点用当前位姿覆盖，起点切线为：起点指向下一个点的向量（不归一化）
    points[0].x = vision_pose_msg.x;
    points[0].y = vision_pose_msg.y;
    dirs[0].x = points[1].x - points[0].x;
    dirs[0].y = points[1].y - points[0].y;

    chassis_path.setPath(points, dirs, preset.point_num);
}