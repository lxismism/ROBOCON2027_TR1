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
#include "bsp_dwt.h"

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

static TypedTopicSubscriber<pub_host_vel_cmd> host_vel_cmd_sub("host_vel_cmd", 8U);
static pub_host_vel_cmd host_vel_cmd_msg{};

static TypedTopicSubscriber<pub_imu_data> imu_data_sub("imu_data", 8U);
static pub_imu_data imu_data_msg{};
static TypedTopicPublisher<pub_chassis_path_state> chassis_path_state_pub("chassis_path_state");
static pub_chassis_path_state chassis_path_state_msg{};

PID_t pid_x_pos{.Kp = 1.0f, .Ki = 0.4f, .Kd = 0.3f, 
    .IntegralLimit = 1.5f, .Maxout = 1.5f, .DeadBand = 0.01f, .Improve = Derivative_On_Measurement};
PID_t pid_y_pos{.Kp = 1.0f, .Ki = 0.4f, .Kd = 0.3f, 
    .IntegralLimit = 1.5f, .Maxout = 1.5f, .DeadBand = 0.01f, .Improve = Derivative_On_Measurement};
PID_t pid_deg_pos{.Kp = 3.0f, .Ki = 0.0f, .Kd = 0.15f, 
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
static PID_t pid_x_track{.Kp = 2.2f, .Ki = 0.0f, .Kd = 0.0f,
    .IntegralLimit = 0.0f, .Maxout = 2.5f, .DeadBand = 0.01f, .Improve = Derivative_On_Measurement};
static PID_t pid_y_track{.Kp = 2.2f, .Ki = 0.0f, .Kd = 0.0f,
    .IntegralLimit = 0.0f, .Maxout = 2.5f, .DeadBand = 0.01f, .Improve = Derivative_On_Measurement};

static constexpr float kPathSpeed     = 2.0f;   // 巡航速度 m
static constexpr float kPathLookahead = 0.46f;   // 前瞻距离 m，只用于取前馈方向
static constexpr float kPathAccel     = 7.0f;   // 速度斜坡的加速度 m/s^2
static constexpr float kPathJerk      = 60.0f;   // 速度斜坡的jerk m/s^3
static constexpr float kPathBrakeDist = 1.8f;   // 距终点这么远开始线性降速 m
static constexpr float kPathLatAccel  = 1.9f;   // 等效侧向加速度 m/s^2，越小越保守
static constexpr float kPathAngleSpan = 0.8f;   // 转弯减速前瞻距离 m
static constexpr float kPathAngleDead = 3.0f;    // 转向角死区，度；小于它视为直线
static constexpr float kPathDoneSpeed = 0.2f;   // 到位速度阈值 m/s
static constexpr float kPathDoneDist  = 0.2f;   // 到位剩余弧长阈值 m

// 下坡路径（前 3.2m 下坡：去大地块区/拿球区）专用速度曲线
static constexpr float kSlopeEntrySpeed   = 1.0f;        // 坡前 0~1m 的巡航速度 m/s
static constexpr float kSlopeAccelStartS  = 1.0f;        // 下坡 1m 后开始线性加速 m
static constexpr float kSlopeAccelEndS    = 3.2f;        // 下坡 3.2m 处结束加速 m
static constexpr float kSlopePeakSpeed    = 2.2f;        // 坡末（3.2m）目标速度 m/s
static constexpr float kSlopeDecelEndS    = 3.7f;        // 加速后线性回落到出口速度的结束弧长 m
static constexpr float kSlopeExitSpeed    = kPathSpeed;  // 坡后/出口速度，与常规巡航一致 m/s

// yaw 旋转时机
enum class YawTurnPhase : uint8_t {
    NONE = 0, //不转
    START,  //开始转
    END,  //终点前转
};

// yaw 旋转方向
enum class YawTurnDir : uint8_t {
    AUTO = 0,   // 走最短路径
    CW,         // 顺时针
    CCW,        // 逆时针
};

static constexpr float kYawEndMargin = 0.05f;   // END 模式转完时距终点的距离 m
static constexpr float kYawMetersPer90  = 0.9f;     // 每 90° 摊多少米，唯一的核心旋钮
static constexpr float kYawMinPathSpeed = 0.25f;    // 窗口内最小平移速度，防死锁
static constexpr float kYawOmegaLimit   = 180.0f;   // 输出角速度限幅 deg/s
static constexpr float kYawDoneDeg      = 7.0f;     // 到位判定：yaw 误差阈值
static constexpr float kYawDoneOmega    = 10.0f;    // 到位判定：角速度阈值 deg/s

// 路径跟踪 yaw 控制（IMU 角度帧差分测 ω + IMU yaw 连续积分）
static constexpr float kYawKp           = 2.2f;     // 角度外环 P, 1/s
static constexpr float kYawKdRate       = 0.55f;    // 实测角速度内环阻尼
static constexpr float kYawPhaseLeadS   = 0.12f;    // 参考/前馈相位超前, s
static constexpr uint16_t kYawImuStaleMs = 60U;     // IMU超过这么久没新帧则角速度失效

// 本次路径的 yaw 配置，rebuildPath() 里从 PathPreset 取出来
static YawTurnPhase path_yaw_phase = YawTurnPhase::NONE;
static YawTurnDir path_yaw_dir = YawTurnDir::AUTO;
static float path_yaw_target_deg   = 0.0f;

static float yaw_window_start_s = 0.0f;     // 窗口起点弧长
static float yaw_window_len     = 0.0f;     // 窗口长度 m
static float yaw_from_deg       = 0.0f;     // 进入路径时的 yaw
static float yaw_delta_deg      = 0.0f;     // 带符号的转角

// yaw 估计状态（连续角，1kHz积分 IMU 角速度）
static float yaw_fused_cont     = 0.0f;
static float yaw_rate_meas      = 0.0f;
static bool  yaw_rate_valid     = false;
static uint32_t yaw_imu_seq_last = 0U;
static uint16_t yaw_imu_stale_ms = 0U;
static uint32_t yaw_ctrl_dwt_cnt = 0U;

// 调试观测（路径跟踪 yaw 控制内部量，供 DAPLink 采样脚本读取；不参与控制）
static volatile struct {
    float s_yaw;            // 采样yaw参考/前馈用的弧长(含相位超前)
    float v_ref;            // 速度规划输出 m/s
    float yaw_ref_deg;      // 当前连续yaw参考
    float yaw_err_deg;      // yaw_ref - yaw_fused_cont
    float yaw_ff_dps;       // 前馈角速度 deg/s
    float omega_des_dps;    // 外环输出的期望角速度(阻尼前) deg/s
    float omega_cmd_dps;    // 最终下发给底盘的角速度指令 deg/s
} dbg_yaw_ctrl{};

// 写死参数的路径：每行 = {ax3, ax2, ax1, ax0, ay3, ay2, ay1, ay0}
// kChassisPathSegNum 是实际使用的段数，表的行数固定为 kMaxSegNum，多出来的行不读
static constexpr uint8_t kChassisPathSegNum = 1U;
static constexpr float kChassisPathCoef[HermitePath::kMaxSegNum][8] = {
    { 0.105042f, -1.106553f, -0.473089f, 0.000000f, -5.560916f, 8.496343f, 1.747472f, 0.000000f },  // 段0 (0.000,0.000) -> (-1.475,4.683)
};

/*------------------------------ 以下为 红场路径表 ------------------------------*/
// 每条路径：第 0 个点是起点占位，运行时用当前位姿覆盖；其余点按顺序填写

// //启动区去天空块区
// static constexpr HermitePath::Point kPathMoveToSkyAreaPoints[] = {
//     {0.0f, 0.0f},       // 起点（运行时用 vision 位姿覆盖，这里写什么都行）
//     {-0.85f,4.454f},
// };
// static constexpr HermitePath::Direction kPathMoveToSkyAreaDirs[] = {
//     {0.0f, 0.0f},       // 起点方向（运行时自动算，这里写什么都行）
//     {-0.85f,4.454f},
// };

// //天空块区去大地块区
// static constexpr HermitePath::Point kPathMoveToGroundArea1Points[] = {
//     {-1.409f, 4.437f},
//     {-1.614f, 1.703f},
//     {-2.544f, 0.81f},
//     {-4.316f, 0.687f},
//     {-7.604f, 0.709f},
//     {-8.682f, 1.047f},
//     {-9.468f, 1.253f},
// };
// static constexpr HermitePath::Direction kPathMoveToGroundArea1Dirs[] = {
//     {-0.069f, -0.924f},
//     {-0.285f, -0.91f},
//     {-0.752f, -0.283f},
//     {-1.661f, -0.033f},
//     {-0.554f, 0.08f},
//     {-0.412f, 0.141f},
//     {-0.491f, 0.0f},
// };

// //大地块区去交换区
// static constexpr HermitePath::Point kPathMoveToChangeArea1Points[] = {
//     {-9.536f, 1.075f},
//     {-8.617f, 1.966f},
//     {-4.792f, 1.975f},
// };
// static constexpr HermitePath::Direction kPathMoveToChangeArea1Dirs[] = {
//     {0.319f, 1.181f},
//     {2.206f, 0.0f},
//     {2.794f, 0.0f},
// };

// //交换区回大地块区
// static constexpr HermitePath::Point kPathMoveToGroundArea2Points[] = {
//     {-4.633f, 1.975f},
//     {-7.836f, 1.975f},
//     {-8.982f, 1.862f},
//     {-9.536f, 1.037f},
// };
// static constexpr HermitePath::Direction kPathMoveToGroundArea2Dirs[] = {
//     {-1.011f, 0.0f},
//     {-0.705f, -0.018f},
//     {-0.332f, -0.299f},
//     {-0.197f, -0.631f},
// };

// //大地块区回交换区
// static constexpr HermitePath::Point kPathMoveToChangeArea2Points[] = {
//     {-9.517f, 0.766f},
//     {-8.607f, 1.881f},
//     {-7.679f, 1.975f},
//     {-4.736f, 1.975f},
// };
// static constexpr HermitePath::Direction kPathMoveToChangeArea2Dirs[] = {
//     {0.456f, 0.988f},
//     {0.634f, 0.051f},
//     {1.489f, 0.0f},
//     {1.619f, 0.0f},
// };

// //交换区去拿球区
// static constexpr HermitePath::Point kPathMoveToBallPoints[] = {
//     {-4.792f, 1.975f},
//     {-7.814f, 1.975f},
//     {-8.956f, 2.049f},
//     {-9.526f, 3.203f},
//     {-9.75f, 5.0f},
// };
// static constexpr HermitePath::Direction kPathMoveToBallDirs[] = {
//     {-1.581f, 0.0f},
//     {-0.892f, 0.016f},
//     {-0.348f, 0.218f},
//     {-0.15f, 0.844f},
//     {0.0f, 0.988f},
// };

// //拿球区区回交换区
// static constexpr HermitePath::Point kPathMoveToChangeArea3Points[] = {
//     {-9.714f, 4.506f},
//     {-9.554f, 3.006f},
//     {-9.011f, 2.069f},
//     {-7.836f, 1.975f},
//     {-4.716f, 1.975f},
// };
// static constexpr HermitePath::Direction kPathMoveToChangeArea3Dirs[] = {
//     {0.045f, -0.724f},
//     {0.197f, -0.872f},
//     {0.675f, -0.253f},
//     {1.182f, 0.0f},
//     {1.716f, 0.0f},
// };
/*------------------------------ 以上为 红场路径表 ------------------------------*/

/*------------------------------ 以下为 蓝场路径表 ------------------------------*/  
//启动区去天空块区
static constexpr HermitePath::Point kPathMoveToSkyAreaPoints[] = {
    {0.0f, 0.0f},
    {0.85f, 4.514f},
};
static constexpr HermitePath::Direction kPathMoveToSkyAreaDirs[] = {
    {0.908f, 4.503f},
    {0.908f, 4.759f},
};


//天空块去交换区 
static constexpr HermitePath::Point kPathMoveToChangeArea1Points[] = {
     {1.394f, 4.457f},
    {1.657f, 2.187f},
    {2.473f, 0.651f},
    {5.726f, 0.513f},
    {9.067f, 0.559f},
    {10.183f, 1.337f},
    {9.228f, 2.057f},
    {4.632f, 1.994f},
};
static constexpr HermitePath::Direction kPathMoveToChangeArea1Dirs[] = {
    {0.145f, -1.248f},
    {0.302f, -1.065f},
    {1.27f, -0.523f},
    {1.814f, -0.025f},
    {1.163f, 0.132f},
    {-0.084f, 1.584f},
    {-1.583f, 0.181f},
    {-2.528f, -0.008f},
};

//交换区去大地块区
static constexpr HermitePath::Point kPathMoveToGroundArea1Points[] = {
    {4.633f, 1.975f},
    {8.136f, 1.975f},
    {9.182f, 1.862f},
    {9.836f, 1.037f},
};
static constexpr HermitePath::Direction kPathMoveToGroundArea1Dirs[] = {
    {1.106f, 0.0f},
    {0.737f, -0.019f},
    {0.326f, -0.293f},
    {0.209f, -0.668f},
};

//大地块去交换区 
static constexpr HermitePath::Point kPathMoveToChangeArea2Points[] = {
    {9.639f, 1.037f},
    {8.828f, 1.975f},
    {4.792f, 1.975f},
};
static constexpr HermitePath::Direction kPathMoveToChangeArea2Dirs[] = {
    {-0.366f, 1.143f},
    {-2.28f, 0.0f},
    {-2.948f, 0.0f},
};


//交换区回大地块区
static constexpr HermitePath::Point kPathMoveToGroundArea2Points[] = {
    {4.633f, 1.975f},
    {8.136f, 1.975f},
    {9.182f, 1.862f},
    {9.836f, 0.787f},
};
static constexpr HermitePath::Direction kPathMoveToGroundArea2Dirs[] = {
    {1.106f, 0.0f},
    {0.737f, -0.019f},
    {0.358f, -0.322f},
    {0.249f, -0.799f},
};

//大地块区回交换区
static constexpr HermitePath::Point kPathMoveToChangeArea3Points[] = {
    {9.639f, 1.037f},
    {8.828f, 2.045f},
    {4.792f, 1.975f},
};
static constexpr HermitePath::Direction kPathMoveToChangeArea3Dirs[] = {
    {-0.382f, 1.193f},
    {-2.303f, 0.0f},
    {-2.948f, 0.0f},
};

//交换区去拿球区
static constexpr HermitePath::Point kPathMoveToBallPoints[] = {
    {4.792f, 1.975f},
    {7.814f, 1.945f},
    {9.305f, 1.947f},
    {9.639f, 3.147f},
    {9.75f, 5.0f},

};
static constexpr HermitePath::Direction kPathMoveToBallDirs[] = {
    {1.581f, 0.0f},
    {1.619f, -0.298f},
    {0.859f, 0.64f},
    {0.15f, 0.845f},
    {0.0f, 1.013f},
};

//拿球区区回交换区
static constexpr HermitePath::Point kPathMoveToChangeArea4Points[] = {
    {9.714f, 4.506f},
    {9.554f, 3.006f},
    {9.105f, 1.928f},
    {7.836f, 2.025f},
    {4.716f, 1.975f},
};
static constexpr HermitePath::Direction kPathMoveToChangeArea4Dirs[] = {
    {-0.045f, -0.724f},
    {-0.203f, -0.901f},
    {-0.882f, -0.169f},
    {-1.208f, 0.0f},
    {-1.716f, 0.0f},
};
/*------------------------------ 以上为 蓝场路径表 ------------------------------*/

struct PathPreset{
    const HermitePath::Point     *points;
    const HermitePath::Direction *dirs;
    uint8_t point_num;
    YawTurnPhase yaw_phase;
    float yaw_target_deg;
    YawTurnDir yaw_dir;
};

template<typename P, typename D, size_t N>
constexpr PathPreset makePreset(const P (&points)[N], const D (&dirs)[N],
                                YawTurnPhase yaw_phase = YawTurnPhase::NONE,
                                float yaw_target_deg = 0.0f,
                                YawTurnDir yaw_dir = YawTurnDir::AUTO){
    static_assert(N >= 2U && N <= (static_cast<size_t>(HermitePath::kMaxSegNum) + 1U),
        "每条路径的点数必须在 2~8");
    return PathPreset{points, dirs, static_cast<uint8_t>(N), yaw_phase, yaw_target_deg, yaw_dir};
}

static constexpr PathPreset kPathPresets[] = {
    // 末尾三个参数：{转的时机, 绝对目标 yaw, 旋转方向}；不写就是 NONE、0、AUTO
    makePreset(kPathMoveToSkyAreaPoints,     kPathMoveToSkyAreaDirs),                                       // 0 SKY_AREA
    makePreset(kPathMoveToChangeArea1Points, kPathMoveToChangeArea1Dirs, YawTurnPhase::START, 90.0f,YawTurnDir::CCW),      // 1 CHANGE_AREA_1  ← yaw 待重定
    makePreset(kPathMoveToGroundArea1Points, kPathMoveToGroundArea1Dirs, YawTurnPhase::END,  -90.0f,YawTurnDir::CCW),      // 2 GROUND_AREA_1  ← yaw 待重定
    makePreset(kPathMoveToChangeArea2Points, kPathMoveToChangeArea2Dirs, YawTurnPhase::START, 90.0f,YawTurnDir::CW),      // 3 CHANGE_AREA_2
    makePreset(kPathMoveToGroundArea2Points, kPathMoveToGroundArea2Dirs, YawTurnPhase::END,    -90.0f,YawTurnDir::CCW),      // 4 GROUND_AREA_2
    makePreset(kPathMoveToChangeArea3Points, kPathMoveToChangeArea3Dirs, YawTurnPhase::START, 90.0f,YawTurnDir::CW),      // 5 CHANGE_AREA_3
    makePreset(kPathMoveToBallPoints,        kPathMoveToBallDirs,        YawTurnPhase::END,     180.0f,YawTurnDir::CCW),      // 6 BALL
    makePreset(kPathMoveToChangeArea4Points, kPathMoveToChangeArea4Dirs, YawTurnPhase::START, -90.0f,YawTurnDir::CCW),      // 7 CHANGE_AREA_4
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

/*-----------------------------------------------以下为 上位机速度接管 参数-------------------------------------------------*/
static constexpr float kHostVelMaxVx = 2.5f;         // 车体向右最大速度 m/s
static constexpr float kHostVelMaxVy = 2.5f;         // 车体向前最大速度 m/s
static constexpr float kHostVelMaxWz = 270.0f;       // 绕 Z 轴最大角速度 deg/s
static constexpr uint32_t kHostVelTimeoutMs = 200U;  // 0x06 断流超时 ms

enum class HostVelRejectReason : uint8_t {
    NONE = 0,          // 正常下发速度
    INACTIVE,          // 当前不在 HOST_VEL 模式
    WAITING_NEW_FRAME, // 刚切入模式，等待新 0x06 帧到达
    TIMEOUT,           // 距上一帧超过 kHostVelTimeoutMs
};

static bool host_vel_has_fresh_frame = false;

// 调试观测（上位机车体速度接管状态，供 Ozone / DAPLink 读取；不参与控制）
static volatile struct {
    uint8_t active;      // 1 = 当前处于 HOST_VEL 模式
    uint8_t valid;       // 1 = 本周期正常下发速度，0 = 已 stop() 锁轮
    uint8_t reason;      // HostVelRejectReason
    uint32_t rx_age_ms;  // 距最新有效帧的毫秒数
    uint32_t seq;        // 最新帧 seq
    float raw_vx;
    float raw_vy;
    float raw_wz;
    float applied_vx;
    float applied_vy;
    float applied_wz;
} dbg_host_vel{};

static void resetHostVelState(){
    host_vel_has_fresh_frame = false;
    dbg_host_vel.active = 0U;
    dbg_host_vel.valid = 0U;
    dbg_host_vel.reason = static_cast<uint8_t>(HostVelRejectReason::INACTIVE);
    dbg_host_vel.rx_age_ms = 0U;
    dbg_host_vel.applied_vx = 0.0f;
    dbg_host_vel.applied_vy = 0.0f;
    dbg_host_vel.applied_wz = 0.0f;
}
/*-----------------------------------------------以上为 上位机速度接管 参数-------------------------------------------------*/


void ChassisForAuto();
void ChassisForManual();
void ChassisForPathReady();       
void ChassisForPathTracking();
void ChassisForHostVel();
void rebuildPath(uint8_t path_id);
void rebuildYawWindow(void);

void chassisTask(void *argument){
    
    TickType_t current = xTaskGetTickCount();

    planner_x.init(kXMaxAccel);
    planner_y.init(kYMaxAccel);
    planner_yaw.init(kYawMaxAccel);


    planner_path_speed.init(kPathJerk);
    resetHostVelState();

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
            // 模式切换边沿：重置对应控制器与接管状态-------------------------
            if(chassis_cmd_msg.cmd_type != last_cmd_type){
                if(chassis_cmd_msg.cmd_type == ControlMode::PATH_TRACKING){
                    path_progress = 0.0f;
                    PID_Reset(&pid_x_track);
                    PID_Reset(&pid_y_track);
                    PID_Reset(&pid_deg_pos);
                    planner_path_speed.reset();
                    rebuildPath(static_cast<uint8_t>(chassis_cmd_msg.path_id));
                    rebuildYawWindow();
                } else if(chassis_cmd_msg.cmd_type == ControlMode::HOST_VEL){
                    // 切入瞬间排空历史积压帧，防止执行切入前的残留速度
                    pub_host_vel_cmd discard{};
                    while(host_vel_cmd_sub.TryGet(&discard)){}
                    host_vel_has_fresh_frame = false;
                }
                if(last_cmd_type == ControlMode::HOST_VEL){
                    resetHostVelState();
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
                case ControlMode::HOST_VEL      :{
                    ChassisForHostVel();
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


    const float yaw_now = imu_data_msg.yaw_deg;                 // 窗口值 [-180,180)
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

    const float yaw_now = imu_data_msg.yaw_deg;                 // 窗口值 [-180,180)
    const float yaw_ref = yaw_now + math_utils::WrapAngle(
                                    chassis_cmd_msg.yaw_deg - yaw_now, -180.0f, 180.0f);
    twist.deg_omega = PID_Calculate(&pid_deg_pos, yaw_now, yaw_ref);

    SteerChassis_solver.run(twist);
}

void ChassisForPathReady(){
    if(chassis_cmd_msg.cmd_type != ControlMode::PATH_READY) return;
    SteerChassis_solver.stop();
}

void ChassisForHostVel(){
    if(chassis_cmd_msg.cmd_type != ControlMode::HOST_VEL) return;

    while(host_vel_cmd_sub.TryGet(&host_vel_cmd_msg)){
        host_vel_has_fresh_frame = true;
    }
    // 先取帧再读 tick，避免高优先级 USB 任务抢占导致无符号减法下溢误判超时
    const uint32_t now_ms = HAL_GetTick();

    dbg_host_vel.active = 1U;

    if(!host_vel_has_fresh_frame){
        dbg_host_vel.valid = 0U;
        dbg_host_vel.reason = static_cast<uint8_t>(HostVelRejectReason::WAITING_NEW_FRAME);
        dbg_host_vel.rx_age_ms = 0U;
        dbg_host_vel.applied_vx = 0.0f;
        dbg_host_vel.applied_vy = 0.0f;
        dbg_host_vel.applied_wz = 0.0f;
        SteerChassis_solver.stop();
        return;
    }

    const uint32_t age_ms = now_ms - host_vel_cmd_msg.rx_tick_ms;
    dbg_host_vel.rx_age_ms = age_ms;
    dbg_host_vel.seq = host_vel_cmd_msg.seq;
    dbg_host_vel.raw_vx = host_vel_cmd_msg.vx;
    dbg_host_vel.raw_vy = host_vel_cmd_msg.vy;
    dbg_host_vel.raw_wz = host_vel_cmd_msg.wz;

    if(age_ms > kHostVelTimeoutMs){
        dbg_host_vel.valid = 0U;
        dbg_host_vel.reason = static_cast<uint8_t>(HostVelRejectReason::TIMEOUT);
        dbg_host_vel.applied_vx = 0.0f;
        dbg_host_vel.applied_vy = 0.0f;
        dbg_host_vel.applied_wz = 0.0f;
        SteerChassis_solver.stop();
        return;
    }

    // 入口 on_usb_host_vel_cmd 已校验有限数，此处只做硬安全限幅后直通车体逆解
    ChassisTwist body_twist{
        host_vel_cmd_msg.vx,
        host_vel_cmd_msg.vy,
        host_vel_cmd_msg.wz,
    };
    math_utils::Clamp(body_twist.vx, -kHostVelMaxVx, kHostVelMaxVx);
    math_utils::Clamp(body_twist.vy, -kHostVelMaxVy, kHostVelMaxVy);
    math_utils::Clamp(body_twist.deg_omega, -kHostVelMaxWz, kHostVelMaxWz);

    dbg_host_vel.valid = 1U;
    dbg_host_vel.reason = static_cast<uint8_t>(HostVelRejectReason::NONE);
    dbg_host_vel.applied_vx = body_twist.vx;
    dbg_host_vel.applied_vy = body_twist.vy;
    dbg_host_vel.applied_wz = body_twist.deg_omega;

    SteerChassis_solver.runBody(body_twist);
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
    static constexpr float kWheelSpeedMax  = 2.25f;   // 2.5 留 10% 余量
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

// 是否是从交换区出发、前 3.2m 为下坡的路径
static bool isSlopeStartPath(uint8_t path_id){
    return path_id == static_cast<uint8_t>(ChassisPathId::GROUND_AREA_1) ||
           path_id == static_cast<uint8_t>(ChassisPathId::GROUND_AREA_2) ||
           path_id == static_cast<uint8_t>(ChassisPathId::BALL);
}

// 下坡路径期望速度：0~1m 入口速度，1~3.2m 线性升到峰值，3.2~3.7m 线性回落到出口速度
static float slopePathSpeedTarget(float s_proj){
    if(s_proj <= kSlopeAccelStartS){
        return kSlopeEntrySpeed;
    }
    if(s_proj <= kSlopeAccelEndS){
        const float u = (s_proj - kSlopeAccelStartS) /
                        (kSlopeAccelEndS - kSlopeAccelStartS);
        return kSlopeEntrySpeed + (kSlopePeakSpeed - kSlopeEntrySpeed) * u;
    }
    if(s_proj <= kSlopeDecelEndS){
        const float u = (s_proj - kSlopeAccelEndS) /
                        (kSlopeDecelEndS - kSlopeAccelEndS);
        return kSlopePeakSpeed + (kSlopeExitSpeed - kSlopePeakSpeed) * u;
    }
    return kSlopeExitSpeed;
}

// 路径开始时重置 yaw 估计：以当前 IMU yaw 作为连续角起点
static void resetYawEstimator(void){
    yaw_fused_cont = imu_data_msg.yaw_deg;
    yaw_rate_meas = 0.0f;
    yaw_rate_valid = false;
    yaw_imu_seq_last = imu_data_msg.seq;
    yaw_imu_stale_ms = 0U;
    yaw_ctrl_dwt_cnt = DWT->CYCCNT;
}

// 1kHz 更新：
// - 用 IMU 角度帧差分得到的角速度(约200Hz更新)积分预测 yaw；
// - IMU 超过 kYawImuStaleMs 没有新帧则角速度失效，不使用其做阻尼。
static void updateYawEstimator(void){
    float dt = DWT_GetDeltaT(&yaw_ctrl_dwt_cnt);
    if(!(dt > 0.0003f && dt < 0.02f)){
        dt = 0.001f;
    }

    if(imu_data_msg.seq != yaw_imu_seq_last){
        yaw_imu_seq_last = imu_data_msg.seq;
        yaw_imu_stale_ms = 0U;
    } else if(yaw_imu_stale_ms < 0xFFFFU){
        ++yaw_imu_stale_ms;     // 1ms控制周期，近似毫秒
    }

    yaw_rate_valid = (imu_data_msg.seq != 0U) && (yaw_imu_stale_ms <= kYawImuStaleMs);
    if(yaw_rate_valid){
        yaw_rate_meas = imu_data_msg.yaw_rate_dps;
        if(yaw_rate_meas > 900.0f) yaw_rate_meas = 900.0f;
        if(yaw_rate_meas < -900.0f) yaw_rate_meas = -900.0f;
    } else {
        yaw_rate_meas = 0.0f;
    }

    yaw_fused_cont += yaw_rate_meas * dt;
}

void ChassisForPathTracking(){
    if(chassis_cmd_msg.cmd_type != ControlMode::PATH_TRACKING) return;

    if(!chassis_path.isValid()){
        SteerChassis_solver.stop();
        return;
    }

    updateYawEstimator();

    const float pose_x = vision_pose_msg.x;
    const float pose_y = vision_pose_msg.y;
    const float total_s = chassis_path.getTotalLength();

    // 当前位姿在路径上的投影；进度只进不退
    float s_proj = chassis_path.project(pose_x, pose_y);
    if(s_proj < path_progress) s_proj = path_progress;
    path_progress = s_proj;

    // 到位判断：实际平移速度够低、离终点够近、yaw 到位且不再转
    const ChassisTwist actual_twist = SteerChassis_solver.getChassisTwist();
    const float actual_speed = std::sqrt(actual_twist.vx * actual_twist.vx +
                                         actual_twist.vy * actual_twist.vy);
    const float yaw_done_err = std::fabs(math_utils::WrapAngle(
        (yaw_from_deg + yaw_delta_deg) - yaw_fused_cont, -180.0f, 180.0f));
    const bool yaw_done = (path_yaw_phase == YawTurnPhase::NONE) ||
                          ((yaw_done_err < kYawDoneDeg) &&
                           (std::fabs(yaw_rate_meas) < kYawDoneOmega));
    const bool done = (actual_speed < kPathDoneSpeed) &&
                      ((total_s - s_proj) < kPathDoneDist) &&
                      yaw_done;
    if(done != chassis_path_state_msg.done){
        chassis_path_state_msg.done = done;
        chassis_path_state_pub.Publish(chassis_path_state_msg);
    }

    // 剩余路程 → 收尾降速
    const bool slope_path = isSlopeStartPath(static_cast<uint8_t>(chassis_cmd_msg.path_id));
    const float base_speed = slope_path ? kSlopeExitSpeed : kPathSpeed;

    float speed_scale = (total_s - s_proj) / kPathBrakeDist;
    math_utils::Clamp(speed_scale, 0.0f, 1.0f);
    const float v_end_tar = base_speed * speed_scale;
    const float v_corner = cornerSpeedLimitByAngle(s_proj);              // 过弯限速
    const float v_yaw = yawWindowSpeedLimit(s_proj);                     // 旋转窗口限速

    // 下坡路径按坡段速度曲线，其余路径保持匀速；再统一被终点/过弯/旋转窗口限速约束
    const float v_des = slope_path ? slopePathSpeedTarget(s_proj) : kPathSpeed;

    float v_tar = (v_des < v_end_tar) ? v_des : v_end_tar;
    if(v_corner < v_tar){
        v_tar = v_corner;
    }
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

    // 参考 yaw 与前馈按“提前 tau_lead”采样，补偿执行机构角速度响应滞后
    float s_yaw = s_proj + v_ref * kYawPhaseLeadS;
    math_utils::Clamp(s_yaw, 0.0f, total_s);

    float yaw_ref_base = yaw_from_deg;                   // 默认：窗口之前 = 起点角
    if(yaw_window_len > 1e-6f){
        const float s_end = yaw_window_start_s + yaw_window_len;

        if(s_yaw >= s_end){
            yaw_ref_base = yaw_from_deg + yaw_delta_deg; // 窗口之后 = 终点角
        } else if(s_yaw > yaw_window_start_s){
            const float u = (s_yaw - yaw_window_start_s) / yaw_window_len;
            const float w = u * u * u * (u * (u * 6.0f - 15.0f) + 10.0f);   // 五次 smootherstep
            yaw_ref_base = yaw_from_deg + yaw_delta_deg * w;
        }
    }

    float yaw_ref;
    if(path_yaw_dir == YawTurnDir::AUTO){
        // 自动方向：取离当前连续yaw最近的等价目标
        yaw_ref = yaw_fused_cont + math_utils::WrapAngle(
            yaw_ref_base - yaw_fused_cont, -180.0f, 180.0f);
    } else {
        yaw_ref = yaw_ref_base;                         // 指定方向的大角度旋转保持连续差
    }

    const float yaw_ctrl_err = yaw_ref - yaw_fused_cont;
    const float yaw_ff = yawSlope(s_yaw) * v_ref * kRadToDeg;
    float omega_des = yaw_ff + kYawKp * yaw_ctrl_err;
    math_utils::Clamp(omega_des, -kYawOmegaLimit, kYawOmegaLimit);

    // 连续阻尼：用IMU角速度(约200Hz差分)做内环，不再对低刷新率的雷达yaw在1ms里差分
    float omega_cmd = omega_des;
    if(yaw_rate_valid){
        omega_cmd = omega_des + kYawKdRate * (omega_des - yaw_rate_meas);
    }
    math_utils::Clamp(omega_cmd, -kYawOmegaLimit, kYawOmegaLimit);
    twist.deg_omega = omega_cmd;

    dbg_yaw_ctrl.s_yaw = s_yaw;
    dbg_yaw_ctrl.v_ref = v_ref;
    dbg_yaw_ctrl.yaw_ref_deg = yaw_ref;
    dbg_yaw_ctrl.yaw_err_deg = yaw_ctrl_err;
    dbg_yaw_ctrl.yaw_ff_dps = yaw_ff;
    dbg_yaw_ctrl.omega_des_dps = omega_des;
    dbg_yaw_ctrl.omega_cmd_dps = omega_cmd;

    SteerChassis_solver.run(twist);
}

void rebuildPath(uint8_t path_id){
    // 新路径一开始，先把到位标志清掉并广播
    chassis_path_state_msg.done = false;
    chassis_path_state_pub.Publish(chassis_path_state_msg);

    if(kChassisPathMode == ChassisPathMode::FIXED){
        path_yaw_phase = YawTurnPhase::NONE;
        path_yaw_dir = YawTurnDir::AUTO;
        path_yaw_target_deg = 0.0f;
        chassis_path.setCoef(kChassisPathCoef, kChassisPathSegNum);
        return;
    }

    if(path_id >= kPathPresetNum){
        path_yaw_phase = YawTurnPhase::NONE;
        path_yaw_dir = YawTurnDir::AUTO;
        path_yaw_target_deg = 0.0f;
        chassis_path.clear();
        return;
    }

    const PathPreset &preset = kPathPresets[path_id];
    path_yaw_phase = preset.yaw_phase;
    path_yaw_dir = preset.yaw_dir;
    path_yaw_target_deg = preset.yaw_target_deg;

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

// 计算本次路径的 yaw 旋转窗口：何时转、转多少，都在这里定
void rebuildYawWindow(void){
    yaw_window_start_s = 0.0f;
    yaw_window_len     = 0.0f;
    yaw_from_deg       = imu_data_msg.yaw_deg;
    yaw_delta_deg      = 0.0f;
    resetYawEstimator();

    if(path_yaw_phase == YawTurnPhase::NONE || !chassis_path.isValid()){
        return;
    }

    const float short_delta = math_utils::WrapAngle(path_yaw_target_deg - yaw_from_deg, -180.0f, 180.0f);
    if(std::fabs(short_delta) < 1.0f){
        return;     // 已经在目标上，不因指定方向而强行转一圈
    }

    yaw_delta_deg = short_delta;
    if(path_yaw_dir == YawTurnDir::CCW){
        if(yaw_delta_deg < 0.0f) yaw_delta_deg += 360.0f;
    } else if(path_yaw_dir == YawTurnDir::CW){
        if(yaw_delta_deg > 0.0f) yaw_delta_deg -= 360.0f;
    }

    const float total_s = chassis_path.getTotalLength();
    float len = kYawMetersPer90 * std::fabs(yaw_delta_deg) / 90.0f;
    if(len > total_s) len = total_s;

    if(path_yaw_phase == YawTurnPhase::START){
        yaw_window_start_s = 0.0f;
        yaw_window_len     = len;
    } else {
        float end_s = total_s - kYawEndMargin;
        if(end_s < 0.0f) end_s = 0.0f;
        yaw_window_start_s = (end_s > len) ? (end_s - len) : 0.0f;
        yaw_window_len     = end_s - yaw_window_start_s;
    }
}