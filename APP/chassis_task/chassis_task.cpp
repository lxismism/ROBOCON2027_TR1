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
PID_t pid_deg_pos{.Kp = 2.0f, .Ki = 0.0f, .Kd = 0.1f, 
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
static PID_t pid_y_track{.Kp = 1.1f, .Ki = 0.0f, .Kd = 0.1f,
    .IntegralLimit = 0.0f, .Maxout = 2.5f, .DeadBand = 0.01f, .Improve = Derivative_On_Measurement};

static constexpr float kPathSpeed     = 2.0f;    // 巡航速度 m/s
static constexpr float kPathLookahead = 0.35f;   // 前馈距离 m，用于取前馈方向
static constexpr float kPathAccel     = 12.0f;    // 加速度 m/s^2
static constexpr float kPathJerk      = 80.0f;   // jerk m/s^3
static constexpr float kPathBrakeDist = 0.5f;    // 距终点这么远开始线性降速 m
static constexpr float kPathLatAccel  = 1.3f;    // 等效侧向加速度 m/s^2，越小越保守
static constexpr float kPathAngleSpan = 0.6f;    // 转弯减速前瞻距离 m
static constexpr float kPathAngleDead = 3.0f;    // 转向角死区，度；小于它视为直线

// yaw 旋转判断
enum class YawTurnPhase : uint8_t {
    NONE = 0,  //不转
    START_TURN,     //路径起点转
    END_TURN,     //终点之前转
};
static constexpr YawTurnPhase kYawTurnPhase = YawTurnPhase::END_TURN;  // ← 在这里选旋转模式
static constexpr float kYawTargetDeg    = 90.0f;    // 绝对目标 yaw，世界系，[-180,180)
static constexpr float kYawMetersPer90  = 0.6f;     // 每 90° 摊多少米，唯一的核心旋钮
static constexpr float kYawMinPathSpeed = 0.35f;    // 窗口内最小平移速度，防死锁
static constexpr float kYawOmegaLimit   = 180.0f;   // 输出角速度限幅 deg/s

static float yaw_window_start_s = 0.0f;     // 窗口起点弧长
static float yaw_window_len     = 0.0f;     // 窗口长度 m
static float yaw_from_deg       = 0.0f;     // 进入路径时的 yaw
static float yaw_delta_deg      = 0.0f;     // 带符号的转角

// 写死参数的路径：每行 = {ax3, ax2, ax1, ax0, ay3, ay2, ay1, ay0}
static constexpr uint8_t kChassisPathSegNum = 4U;
static constexpr float kChassisPathCoef[HermitePath::kMaxSegNum][8] = {
    { -0.447905f, 0.228291f, -0.273286f, 0.000000f, -3.510765f, 5.276453f, 2.197212f, 0.000000f },  // 段0 (0.000,0.000) -> (-0.493,3.963)
{ 1.223980f, -1.964746f, -0.540134f, -0.492900f, -0.469697f, -0.450421f, 1.032318f, 3.962900f },  // 段1 (-0.493,3.963) -> (-1.774,4.075)
{ -1.195564f, 2.140942f, -0.590079f, -1.773800f, 1.511497f, -2.286698f, -0.945099f, 4.075100f },  // 段2 (-1.774,4.075) -> (-1.419,2.355)
{ -0.651769f, 1.060509f, 0.077460f, -1.418500f, 0.833820f, -1.212000f, -0.725120f, 2.354800f },  // 段3 (-1.419,2.355) -> (-0.932,1.252)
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

static constexpr ChassisPathMode kChassisPathMode = ChassisPathMode::FIXED;   // ← 在这里选hermite模式

static ControlMode last_cmd_type = ControlMode::PURELY_MANUAL;
static float path_progress = 0.0f;              // 已走过的弧长，只进不退

/*-------------------------------------------------以上为 路径跟踪 参数---------------------------------------------------*/


void ChassisForAuto();
void ChassisForManual();
void ChassisForPathReady();       
void ChassisForPathTracking();
void rebuildPath();
void rebuildYawWindow(void);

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
                    rebuildYawWindow();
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

// 窗口内 yaw 对弧长的斜率（rad/m），带符号；窗口外为 0
static float yawSlope(float s_proj){
    if(yaw_window_len <= 1e-6f ||
       s_proj <= yaw_window_start_s ||
       s_proj >= yaw_window_start_s + yaw_window_len){
        return 0.0f;
    }

    const float u = (s_proj - yaw_window_start_s) / yaw_window_len;
    return 30.0f * u * u * (1.0f - u) * (1.0f - u) *
           yaw_delta_deg * kDegToRad / yaw_window_len;
}


// 旋转窗口内的平移速度上限：按最坏轮半径反解，保证轮速不超限
static float yawWindowSpeedLimit(float s_proj){
    static constexpr float kNoLimit        = 1.0e6f;
    static constexpr float kWheelSpeedMax  = 2.25f;   // 待调整
    static constexpr float kWheelRadiusMax = 0.334f;  // 四轮里离旋转原点最远的半径 m

    if(yaw_window_len <= 1e-6f ||
       s_proj <= yaw_window_start_s ||
       s_proj >= yaw_window_start_s + yaw_window_len){
        return kNoLimit;
    }

    const float slope = std::fabs(yawSlope(s_proj));
    if(slope <= 1e-6f){
        return kNoLimit;
    }

    return kWheelSpeedMax / (1.0f + slope * kWheelRadiusMax);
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
    const float v_yaw = yawWindowSpeedLimit(s_proj);                     // 旋转窗口限速

    float v_tar = (v_corner < v_end_tar) ? v_corner : v_end_tar;
    if(v_yaw < v_tar){
        v_tar = v_yaw;
    }

    // 窗口内保底：车必须还能前进，否则 s 不涨，yaw 永远转不完
    if(s_proj > yaw_window_start_s &&
       s_proj < yaw_window_start_s + yaw_window_len &&
       v_tar < kYawMinPathSpeed){
        v_tar = kYawMinPathSpeed;
    }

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

    // yaw 参考：窗口前保持起点角，窗口内插值，窗口后保持终点角
    const float yaw_now = chassis_FK_pose_msg.yaw_deg;
    float yaw_ref = yaw_from_deg;                        // 默认：窗口之前 = 起点角

    if(yaw_window_len > 1e-6f){
        const float s_end = yaw_window_start_s + yaw_window_len;

        if(s_proj >= s_end){
            yaw_ref = yaw_from_deg + yaw_delta_deg;      // 窗口之后 = 终点角
        } else if(s_proj > yaw_window_start_s){
            const float u = (s_proj - yaw_window_start_s) / yaw_window_len;
            const float w = u * u * u * (u * (u * 6.0f - 15.0f) + 10.0f);   // 五次 smootherstep
            yaw_ref = yaw_from_deg + yaw_delta_deg * w;
        }
    }
    yaw_ref = yaw_now + math_utils::WrapAngle(yaw_ref - yaw_now, -180.0f, 180.0f);

    // 前馈：规划好的角速度 = dyaw/ds × v_ref，单位 °/s
    const float yaw_ff = yawSlope(s_proj) * v_ref * kRadToDeg;
    float omega_cmd = PID_Calculate(&pid_deg_pos, yaw_now, yaw_ref, yaw_ff);

    math_utils::Clamp(omega_cmd, -kYawOmegaLimit, kYawOmegaLimit);

    
    twist.deg_omega = omega_cmd;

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

// 计算本次路径的 yaw 旋转窗口：何时转、转多少，都在这里定
void rebuildYawWindow(void){
    yaw_window_start_s = 0.0f;
    yaw_window_len     = 0.0f;
    yaw_from_deg       = chassis_FK_pose_msg.yaw_deg;
    yaw_delta_deg      = 0.0f;

    if(kYawTurnPhase == YawTurnPhase::NONE || !chassis_path.isValid()){
        return;
    }

    // 差角取最短方向；±180° 边界时由目标角的符号决定绕行方向
    yaw_delta_deg = math_utils::WrapAngle(kYawTargetDeg - yaw_from_deg, -180.0f, 180.0f);
    if(std::fabs(yaw_delta_deg) < 0.5f){
        return;
    }

    const float total_s = chassis_path.getTotalLength();
    float len = kYawMetersPer90 * std::fabs(yaw_delta_deg) / 90.0f;
    if(len > total_s) len = total_s;

    if(kYawTurnPhase == YawTurnPhase::START_TURN){
        yaw_window_start_s = 0.0f;
        yaw_window_len     = len;
    } else {
        float end_s = total_s - kPathBrakeDist;
        if(end_s < 0.0f) end_s = 0.0f;
        yaw_window_start_s = (end_s > len) ? (end_s - len) : 0.0f;
        yaw_window_len     = end_s - yaw_window_start_s;
    }
}