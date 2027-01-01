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
#include "odometry.hpp"
#include "speed_plan.hpp"
#include "motion_trace.hpp"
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
static uint32_t last_path_state_pub_ms = 0U;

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
static motion::Estimator radar_est{};
static motion::Plan speed_plan;
static float planned_speed;

// 故障按本段锁存，重新进入跟踪或切换路径时清除（保留 5 位编码与灯带兼容）。
enum PathFault : uint32_t { badGeometry = 1, radarStale = 2, wheelStale = 4, imuStale = 8, actuatorStale = 16 };

static uint32_t path_fault;
static uint32_t imu_rx_ms;
static ChassisPathId active_path;
// 交接时保留低速微调余量，夹爪联动段的规划终速单独设为零。
// TR1_STUDIO_BEGIN:tracking_params
static constexpr float kHandoffSpeed = 0.1f;
static constexpr float kPathTrackKp = 3.5f;
static constexpr float kPathTrackMaxOut = 2.5f;
static constexpr float kPathTrackDeadBand = 0.002f;
static constexpr float kPathDirLeadTime = 0.04f; // 切向方向微前瞻时间 s，抵消转舵滞后而不切内角
static constexpr float kPathLatKd = 0.32f;     // 法向速度阻尼，抑制高速过弯外甩
static constexpr float kPathCteSlowGain = 2.0f; // 横向偏离降速增益 (1/m)，偏离大时先收速回线
static constexpr float kPathEndCaptureDist = 0.25f; // 零终速路径的二维终点闭环吸合半径 m
static constexpr float kPathLatAccel = 3.0f;   // 弯道等效侧向加速度预算 m/s^2
static constexpr float kPathDoneSpeed = 0.2f;  // 到位速度阈值 m/s
static constexpr float kPathDoneDist = 0.2f;   // 到位剩余弧长/终点距离阈值 m
// TR1_STUDIO_END:tracking_params

static float terminalSpeed(ChassisPathId id, float handoff){
    if(id == ChassisPathId::SKY_AREA ||
       id == ChassisPathId::GROUND_AREA_1 ||
       id == ChassisPathId::BALL){
        return 0.0f;
    }
    return 0.8f * handoff;
}

static float handoff_speed = kHandoffSpeed;

static constexpr float kPathSpeed = motion::kMaxChassisSpeed;   // 巡航速度 m/s

// 下坡路径（前 3.2m 下坡：去大地块区/拿球区）专用速度曲线
// TR1_STUDIO_BEGIN:slope_params
static constexpr float kSlopeEntrySpeed = 1.6f; // 坡前 0~0.8m 护坡顶防离地啸叫 m/s
static constexpr float kSlopeAccelStartS = 0.8f; // 下坡 0.8m 后开始线性加速 m
static constexpr float kSlopeAccelEndS = 3.2f; // 下坡 3.2m 处结束加速 m
static constexpr float kSlopePeakSpeed = 2.8f; // 坡末（3.2m）目标速度 m/s
static constexpr float kSlopeDecelEndS = 3.7f; // 加速后线性回落到出口速度的结束弧长 m
// TR1_STUDIO_END:slope_params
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

// TR1_STUDIO_BEGIN:yaw_params
static constexpr float kYawEndMargin = 0.05f;  // END 模式转完时距终点的距离 m
static constexpr float kYawMetersPer90 = 0.9f; // 每 90° 摊多少米，唯一的核心旋钮
static constexpr float kYawOmegaLimit = 260.0f; // 输出角速度限幅 deg/s
static constexpr float kPathYawAccel = 1400.0f; // 自动路径车身角加速度上限 deg/s²，待带载标定
static constexpr float kYawDoneDeg = 7.0f;     // 到位判定：yaw 误差阈值
static constexpr float kYawDoneOmega = 10.0f;  // 到位判定：角速度阈值 deg/s
static constexpr float kYawKp = 2.2f;          // 角度外环 P, 1/s
static constexpr float kYawKdRate = 0.55f;     // 实测角速度内环阻尼
static constexpr float kYawPhaseLeadS = 0.12f; // 角度参考相位超前, s
static constexpr uint16_t kYawImuStaleMs = 60U; // IMU超过这么久没新帧则角速度失效
// TR1_STUDIO_END:yaw_params

// 本次路径的 yaw 配置，rebuildPath() 里从 PathPreset 取出来
static YawTurnPhase path_yaw_phase = YawTurnPhase::NONE;
static YawTurnDir path_yaw_dir = YawTurnDir::AUTO;
static float path_yaw_target_deg   = 0.0f;

static float yaw_window_start_s = 0.0f;     // 窗口起点弧长
static float yaw_window_len     = 0.0f;     // 窗口长度 m
static float yaw_from_deg       = 0.0f;     // 进入路径时的 yaw
static float yaw_delta_deg      = 0.0f;     // 带符号的转角
static float yaw_progress_s     = 0.0f;     // END 旋转窗内部推进弧长（进窗后不受弯道/刹车低速拖慢）
static constexpr float kYawEndMinAdvance = 1.95f; // END 窗内等效最小推进速度 m/s（180°/1.8m ≈ 0.92 s 完成）

// yaw 估计状态（每帧与 IMU 绝对角实时展开对齐消除累积漂移，帧间 1kHz 角速度插值）
static float yaw_fused_cont      = 0.0f;
static float yaw_imu_anchor_cont = 0.0f;
static float yaw_imu_last_deg    = 0.0f;
static float last_path_omega     = 0.0f; // 上一拍自动路径角速度指令，deg/s
static float yaw_rate_meas       = 0.0f;
static bool  yaw_rate_valid      = false;
static uint32_t yaw_imu_seq_last = 0U;
static uint16_t yaw_imu_stale_ms = 0U;
static uint32_t yaw_ctrl_dwt_cnt = 0U;

// 调试观测（路径跟踪 yaw 控制内部量，供 DAPLink 采样脚本读取；不参与控制）
static volatile struct {
    float s_yaw;            // 角度参考弧长(含相位超前)
    float v_ref;            // 速度规划输出 m/s
    float v_path;           // 纠偏限幅后的正向切向速度 m/s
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
// TR1_STUDIO_BEGIN:blue_paths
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
    {1.56f, 2.05f},
    {2.55f, 0.64f},
    {5.726f, 0.56f},
    {9.02f, 0.56f},
    {10.05f, 1.28f},
    {9.05f, 2.0f},
    {4.601f, 2.017f},
};
static constexpr HermitePath::Direction kPathMoveToChangeArea1Dirs[] = {
    {0.15f, -1.8f},
    {0.35f, -1.85f},
    {2.0f, -0.5f},
    {2.6f, 0.0f},
    {1.55f, 0.0f},
    {0.0f, 1.45f},
    {-1.6f, 0.0f},
    {-3.0f, 0.0f},
};

//交换区去大地块区
static constexpr HermitePath::Point kPathMoveToGroundArea1Points[] = {
    {4.633f, 1.975f},
    {8.136f, 1.975f},
    {9.182f, 1.862f},
    {9.836f, 1.037f},
};
static constexpr HermitePath::Direction kPathMoveToGroundArea1Dirs[] = {
    {3.5f, 0.0f},
    {1.25f, 0.0f},
    {0.9f, -0.55f},
    {0.28f, -1.0f},
};

//大地块去交换区
static constexpr HermitePath::Point kPathMoveToChangeArea2Points[] = {
    {9.661f, 0.872f},
    {9.95f, 1.85f},
    {9.15f, 1.975f},
    {4.792f, 1.975f},
};
static constexpr HermitePath::Direction kPathMoveToChangeArea2Dirs[] = {
    {0.5f, 0.8f},
    {-0.45f, 0.65f},
    {-1.6f, 0.0f},
    {-3.0f, 0.0f},
};

//交换区回大地块区
static constexpr HermitePath::Point kPathMoveToGroundArea2Points[] = {
    {4.633f, 1.975f},
    {8.136f, 1.975f},
    {9.25f, 1.82f},
    {9.836f, 0.787f},
};
static constexpr HermitePath::Direction kPathMoveToGroundArea2Dirs[] = {
    {3.5f, 0.0f},
    {1.25f, 0.0f},
    {0.85f, -0.68f},
    {0.18f, -1.15f},
};

//大地块区回交换区
static constexpr HermitePath::Point kPathMoveToChangeArea3Points[] = {
    {9.649f, 0.931f},
    {9.98f, 1.85f},
    {9.15f, 1.975f},
    {4.792f, 1.975f},
};
static constexpr HermitePath::Direction kPathMoveToChangeArea3Dirs[] = {
    {0.55f, 0.75f},
    {-0.45f, 0.65f},
    {-1.6f, 0.0f},
    {-3.0f, 0.0f},
};

//交换区去拿球区
static constexpr HermitePath::Point kPathMoveToBallPoints[] = {
    {4.792f, 1.975f},
    {8.9f, 1.975f},
    {9.78f, 2.855f},
    {9.75f, 5.0f},
};
static constexpr HermitePath::Direction kPathMoveToBallDirs[] = {
    {3.8f, 0.0f},
    {1.46f, 0.0f},
    {0.0f, 1.46f},
    {-0.02f, 2.1f},
};

//拿球区回交换区
static constexpr HermitePath::Point kPathMoveToChangeArea4Points[] = {
    {9.714f, 4.506f},
    {9.8f, 2.875f},
    {8.9f, 1.975f},
    {4.716f, 1.975f},
};
static constexpr HermitePath::Direction kPathMoveToChangeArea4Dirs[] = {
    {0.05f, -1.6f},
    {0.0f, -1.49f},
    {-1.49f, 0.0f},
    {-3.8f, 0.0f},
};
// TR1_STUDIO_END:blue_paths
/*------------------------------ 以上为 蓝场路径表 ------------------------------*/

struct PathPreset {
    const HermitePath::Point *points;
    const HermitePath::Direction *dirs;
    uint8_t point_num;
    YawTurnPhase yaw_phase;
    float yaw_target_deg;
    YawTurnDir yaw_dir;
    // 按总长比例指定转向区间，终点为负时沿用 START / END。
    float begin_fraction = 0, end_fraction = -1;
    float handoff = kHandoffSpeed;
};

template <typename P, typename D, size_t N>
constexpr PathPreset makePreset(const P (&points)[N], const D (&dirs)[N],
                                YawTurnPhase yaw_phase = YawTurnPhase::NONE, float yaw_target_deg = 0.0f,
                                YawTurnDir yaw_dir = YawTurnDir::AUTO, float begin_fraction = 0,
                                float end_fraction = -1, float handoff = kHandoffSpeed){
    static_assert(N >= 2U && N <= (static_cast<size_t>(HermitePath::kMaxSegNum) + 1U), "每条路径的点数必须在 2~8");
    return PathPreset{points,         dirs,           static_cast<uint8_t>(N),
                      yaw_phase,      yaw_target_deg, yaw_dir,
                      begin_fraction, end_fraction,   handoff};
}

// TR1_STUDIO_BEGIN:path_presets
static constexpr PathPreset kPathPresets[] = {
    // 参数：{点表, 切线表, 旋转时机, 目标 yaw, 旋转方向, 起始比例, 结束比例, 交接速度}
    makePreset(kPathMoveToSkyAreaPoints, kPathMoveToSkyAreaDirs), // 0 SKY_AREA
    makePreset(kPathMoveToChangeArea1Points, kPathMoveToChangeArea1Dirs, YawTurnPhase::START, 90.0f, YawTurnDir::CCW, 0.0f, 0.20f), // 1 CHANGE_AREA_1 (0~3.57m 宽窗平顺转)
    makePreset(kPathMoveToGroundArea1Points, kPathMoveToGroundArea1Dirs, YawTurnPhase::END, -90.0f, YawTurnDir::CCW), // 2 GROUND_AREA_1
    makePreset(kPathMoveToChangeArea2Points, kPathMoveToChangeArea2Dirs, YawTurnPhase::START, 90.0f, YawTurnDir::CW, 0.0f, 0.29f), // 3 CHANGE_AREA_2 (0~1.82m 坡前平地转完)
    makePreset(kPathMoveToGroundArea2Points, kPathMoveToGroundArea2Dirs, YawTurnPhase::END, -90.0f, YawTurnDir::CCW), // 4 GROUND_AREA_2
    makePreset(kPathMoveToChangeArea3Points, kPathMoveToChangeArea3Dirs, YawTurnPhase::START, 90.0f, YawTurnDir::CW, 0.0f, 0.29f), // 5 CHANGE_AREA_3 (0~1.82m 坡前平地转完)
    makePreset(kPathMoveToBallPoints, kPathMoveToBallDirs, YawTurnPhase::END, 180.0f, YawTurnDir::CCW, 0.65f, 0.99f), // 6 BALL (直道宽窗避奇异点)
    makePreset(kPathMoveToChangeArea4Points, kPathMoveToChangeArea4Dirs, YawTurnPhase::START, -90.0f, YawTurnDir::CCW, 0.0f, 0.36f), // 7 CHANGE_AREA_4 (0~2.61m 坡前平地转完)
};
// TR1_STUDIO_END:path_presets

static constexpr uint8_t kPathPresetNum =
    static_cast<uint8_t>(sizeof(kPathPresets) / sizeof(kPathPresets[0]));

static_assert(kPathPresetNum == static_cast<uint8_t>(ChassisPathId::PATH_NUM),
    "kPathPresets 的条目数必须和 ChassisPathId 一致");

static_assert([] {
    for(const auto &p : kPathPresets){
        if(p.handoff <= 0 || p.handoff > kHandoffSpeed){
            return false;
        }
        if(p.end_fraction >= 0 &&
           (p.begin_fraction < 0 || p.end_fraction > 1 || p.begin_fraction >= p.end_fraction)){
            return false;
        }
    }
    return true;
}());

enum class ChassisPathMode : uint8_t {
    FIXED = 0,          // 跑写死系数的路径
    RANDOM_START,       // 以启动瞬间位姿为起点
};

static constexpr ChassisPathMode kChassisPathMode = ChassisPathMode::RANDOM_START;   // ← 在这里选模式

static ControlMode last_cmd_type = ControlMode::PURELY_MANUAL;
static float path_progress = 0.0f;              // 已走过的弧长，只进不退
static bool manual_yaw_rest = false;            // 手动静止保向已进入死区，允许底盘计时切叉型锁轮
static float last_manual_yaw_cmd = 0.0f;        // 上一拍手动目标航向，用于即时响应右杆微调

/*-------------------------------------------------以上为 路径跟踪 参数---------------------------------------------------*/


void ChassisForAuto();
void ChassisForManual();
void ChassisForPathReady();       
void ChassisForPathTracking();
void rebuildPath(uint8_t path_id);
void rebuildYawWindow(void);

extern "C" {
__attribute__((section(".motion_trace"), used)) motion::Trace motionTrace[motion::kTraceSize];
volatile uint32_t motionCount{}, motionFreeze{}, motionWorstCycles{};
}

static void captureMotion(){
    static uint32_t previous{};
    uint32_t now = HAL_GetTick();
    if(motionFreeze || now - previous < 5){
        return;
    }
    previous = now;
    auto &ch = SteerChassis_solver;
    auto &est = radar_est;
    auto fk = ch.getChassisTwist();
    const bool tracking = chassis_cmd_msg.cmd_type == ControlMode::PATH_TRACKING;
    uint32_t flags = uint32_t(chassis_cmd_msg.cmd_type) | (uint32_t(chassis_cmd_msg.path_id) << 8) |
                     (uint32_t(tracking && chassis_path_state_msg.done) << 16) |
                     (uint32_t(tracking && path_fault) << 17) | (uint32_t(est.healthy(now)) << 18) |
                     ((tracking ? path_fault : 0U) << 21);
    // 先填数据，最后发布序号，避免导出时把写到一半的行当成有效记录。
    auto &row = motionTrace[motionCount % motion::kTraceSize];
    row = {0,
           now,
           vision_pose_msg.timestamp_ms,
           flags,
           vision_pose_msg.x,
           vision_pose_msg.y,
           tracking ? path_progress : 0.0f,
           tracking ? planned_speed : 0.0f,
           fk.vx,
           fk.vy,
           est.east.v,
           est.north.v,
           est.east.vv,
           est.north.vv,
           0.0f,
           est.radar_nis,
           1.0f,
           tracking ? speed_plan.margin : 0.0f,
           {}};
    for(unsigned i = 0; i < 4; i++){
        auto *drive = chassis_drivemotors[i];
        auto *dir = chassis_dirmotors[i];
        row.wheels[i] = {drive->getLastRxTick(), dir->getRefDeg(), dir->getSumDeg(),
                         drive->getRefDegSpeed(), drive->getDegSpeed(), 0.0f, 0.0f};
    }
    __DMB();
    row.sequence = motionCount + 1;
    motionCount = row.sequence;
}

void chassisTask(void *argument){

    TickType_t current = xTaskGetTickCount();

    planner_x.init(kXMaxAccel);
    planner_y.init(kYMaxAccel);
    planner_yaw.init(kYawMaxAccel);

    vTaskDelayUntil(&current, 500);
    for(;;){
        const uint32_t begin_cycles = DWT->CYCCNT;
        if(imu_data_sub.TryGet(&imu_data_msg)){
            imu_rx_ms = HAL_GetTick();
        }
        pub_vision_pose frame{};
        bool received = vision_pose_sub.TryGet(&frame);
        if(received && std::isfinite(frame.x) && std::isfinite(frame.y)){
            vision_pose_msg = frame;
        } else {
            received = false;
        }

        if(!SteerChassis_solver.HasHoming()){
            radar_est = {};
            SteerChassis_solver.homing();
        } else {
            SteerChassis_solver.updateChassisState(imu_data_msg);
            const uint32_t now = HAL_GetTick();
            radar_est.predict(now);
            if(received){
                radar_est.radar(now, frame.timestamp_ms, frame.x, frame.y);
            }
            (void)chassis_cmd_sub.TryGet(&chassis_cmd_msg);
            // 切换路径或重新进入跟踪时，清除上一段的进度、故障和控制器状态。
            if(chassis_cmd_msg.cmd_type != last_cmd_type ||
               (chassis_cmd_msg.cmd_type == ControlMode::PATH_TRACKING && active_path != chassis_cmd_msg.path_id)){
                if(chassis_cmd_msg.cmd_type != ControlMode::PURELY_MANUAL){
                    manual_yaw_rest = false;
                }
                if(chassis_cmd_msg.cmd_type == ControlMode::PATH_TRACKING){
                    path_progress = 0.0f;
                    PID_Reset(&pid_deg_pos);
                    active_path = chassis_cmd_msg.path_id;
                    auto id = static_cast<uint8_t>(active_path);
                    handoff_speed = id < kPathPresetNum ? kPathPresets[id].handoff : kHandoffSpeed;
                    planned_speed = 0.0f;
                    path_fault = 0;
                    rebuildPath(static_cast<uint8_t>(active_path));
                    rebuildYawWindow();
                    auto start = chassis_path.sample(0.0f);
                    speed_plan.start(chassis_path.getTotalLength(),
                                     std::max(0.0f, radar_est.east.v * start.tx + radar_est.north.v * start.ty),
                                     terminalSpeed(active_path, handoff_speed), kPathLatAccel);
                }
                last_cmd_type = chassis_cmd_msg.cmd_type;
            }
            switch(chassis_cmd_msg.cmd_type){
                case ControlMode::AUTOMATIC: {
                    ChassisForAuto();
                } break;
                case ControlMode::PURELY_MANUAL: {
                    ChassisForManual();
                } break;
                case ControlMode::PATH_READY: {
                    ChassisForPathReady();
                } break;
                case ControlMode::PATH_TRACKING: {
                    ChassisForPathTracking();
                } break;
            }
        }

        captureMotion();
        const uint32_t elapsed = DWT->CYCCNT - begin_cycles;
        if(elapsed > motionWorstCycles){
            motionWorstCycles = elapsed;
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
    const float yaw_err = math_utils::WrapAngle(chassis_cmd_msg.yaw_deg - yaw_now, -180.0f, 180.0f);
    const float yaw_ref = yaw_now + yaw_err;

    // 静止且航向已收进静摩擦残差内时屏蔽保向 PID（防止每帧 IMU 微分毛刺反复清零底盘静止计时，导致进不了叉型锁轮）
    constexpr float kManualYawRestEnterDeg = 2.0f;
    constexpr float kManualYawRestExitDeg = 3.5f;
    constexpr float kManualYawRestRateDps = 5.0f;
    const bool trans_idle = (std::fabs(twist.vx) < 0.01f && std::fabs(twist.vy) < 0.01f);
    const bool yaw_cmd_changed =
        std::fabs(math_utils::WrapAngle(chassis_cmd_msg.yaw_deg - last_manual_yaw_cmd, -180.0f, 180.0f)) > 0.02f;
    last_manual_yaw_cmd = chassis_cmd_msg.yaw_deg;

    if(!trans_idle || yaw_cmd_changed || std::fabs(yaw_err) > kManualYawRestExitDeg){
        manual_yaw_rest = false;
    } else if(!manual_yaw_rest &&
              std::fabs(yaw_err) < kManualYawRestEnterDeg &&
              std::fabs(imu_data_msg.yaw_rate_dps) < kManualYawRestRateDps){
        manual_yaw_rest = true;
        PID_Reset(&pid_deg_pos);
    }

    twist.deg_omega = manual_yaw_rest ? 0.0f : PID_Calculate(&pid_deg_pos, yaw_now, yaw_ref);

    SteerChassis_solver.run(twist);
}

void ChassisForPathReady(){
    if(chassis_cmd_msg.cmd_type != ControlMode::PATH_READY) return;
    SteerChassis_solver.stop();
}

static motion::YawWindow yawWindow(){
    return {yaw_window_start_s, yaw_window_len, yaw_from_deg, yaw_delta_deg};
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

// 路径开始时重置 yaw 估计：以当前 IMU yaw 作为零漂移连续角起点
static void resetYawEstimator(void){
    last_path_omega = 0.0f;
    yaw_progress_s = 0.0f;
    yaw_imu_last_deg = imu_data_msg.yaw_deg;
    yaw_imu_anchor_cont = imu_data_msg.yaw_deg;
    yaw_fused_cont = imu_data_msg.yaw_deg;
    yaw_rate_meas = 0.0f;
    yaw_rate_valid = false;
    yaw_imu_seq_last = imu_data_msg.seq;
    yaw_imu_stale_ms = 0U;
    yaw_ctrl_dwt_cnt = DWT->CYCCNT;
}

// 1kHz 零漂移连续航向更新：
// - 每收到新 0x53 绝对角度帧，按最短环差展开锚定到真实 IMU 角度，彻底消除纯积分漂移；
// - 两帧 IMU 之间的 1~4 ms 空隙用低通角速度短时插值，兼顾 1 kHz 连续平滑性。
static float updateYawEstimator(void){
    float dt = DWT_GetDeltaT(&yaw_ctrl_dwt_cnt);
    if(!(dt > 0.0003f && dt < 0.02f)){
        dt = 0.001f;
    }

    const bool new_imu_frame = (imu_data_msg.seq != yaw_imu_seq_last);
    if(new_imu_frame){
        const float delta_deg = math_utils::WrapAngle(imu_data_msg.yaw_deg - yaw_imu_last_deg, -180.0f, 180.0f);
        yaw_imu_last_deg = imu_data_msg.yaw_deg;
        yaw_imu_anchor_cont += delta_deg;
        yaw_fused_cont = yaw_imu_anchor_cont;
        yaw_imu_seq_last = imu_data_msg.seq;
        yaw_imu_stale_ms = 0U;
    } else if(yaw_imu_stale_ms < 0xFFFFU){
        ++yaw_imu_stale_ms;
    }

    yaw_rate_valid = (imu_data_msg.seq != 0U) && (yaw_imu_stale_ms <= kYawImuStaleMs);
    if(yaw_rate_valid){
        yaw_rate_meas = std::clamp(imu_data_msg.yaw_rate_dps, -900.0f, 900.0f);
        if(!new_imu_frame){
            yaw_fused_cont = std::clamp(yaw_fused_cont + yaw_rate_meas * dt,
                                        yaw_imu_anchor_cont - 6.0f, yaw_imu_anchor_cont + 6.0f);
        }
    } else {
        yaw_rate_meas = 0.0f;
    }

    return dt;
}

// 平地满速重刹段（SKY_AREA 无上坡重力助刹）单独限制减速度，避免拖慢 4 条上坡返程段
static constexpr float kFlatBrakeAccel = 2.3f;

// 直接使用保形 G² 五次 Hermite 的解析切线与解析曲率建立物理速度节点（曲率限速由 Plan::node 统一计算）。
static motion::Geometry geometryAt(float s){
    const auto point = chassis_path.sample(s);
    const float speed_limit = isSlopeStartPath(static_cast<uint8_t>(active_path)) ? slopePathSpeedTarget(s) : kPathSpeed;
    const float brake_limit = (active_path == ChassisPathId::SKY_AREA) ? kFlatBrakeAccel : motion::kBrakeAccel;
    const auto yaw = yawWindow();
    return {point.tx, point.ty, point.kappa, yaw.angle(s) * kDegToRad, yaw.slope(s), speed_limit,
            motion::kMaxAccel, brake_limit};
}

static motion::Geometry planGeometry(float s){
    auto g = geometryAt(s);
    yawWindow().constrain(g, s, speed_plan.ds, kYawOmegaLimit * kDegToRad, kPathYawAccel * kDegToRad);
    return g;
}

void ChassisForPathTracking(){
    if(chassis_cmd_msg.cmd_type != ControlMode::PATH_TRACKING){
        return;
    }

    auto &est = radar_est;
    const uint32_t now = HAL_GetTick();
    const float dt = updateYawEstimator();
    if(!chassis_path.isValid()){
        path_fault |= badGeometry;
    }
    if(!est.healthy(now)){
        path_fault |= radarStale;
    }
    if(!yaw_rate_valid || now - imu_rx_ms > kYawImuStaleMs){
        path_fault |= imuStale;
    }
    for(unsigned i = 0; i < 4; i++){
        if(chassis_dirmotors[i]->isOffline()){
            path_fault |= actuatorStale;
        }
    }
    if(path_fault){
        const uint8_t fault_bits = static_cast<uint8_t>(path_fault);
        if(chassis_path_state_msg.done || chassis_path_state_msg.fault != fault_bits){
            chassis_path_state_msg.done = false;
            chassis_path_state_msg.fault = fault_bits;
            chassis_path_state_pub.Publish(chassis_path_state_msg);
            last_path_state_pub_ms = now;
        }
        SteerChassis_solver.stop();
        return;
    }
    // 每拍最多建 32 个速度节点（4~9 ms 完成全表），整张表完成前保持当前舵角，驱动置零。
    if(!speed_plan.ready && !speed_plan.extend(planGeometry, 32)){
        SteerChassis_solver.stop();
        return;
    }
    const float pose_x = est.east.p, pose_y = est.north.p;
    const float total_s = chassis_path.getTotalLength();

    // 围绕当前进度的局部窗口连续正交投影；进度只进不退，防止 U 形回环或毛刺误跳锁死
    float s_proj = chassis_path.project(pose_x, pose_y, path_progress);
    if(s_proj < path_progress){
        s_proj = path_progress;
    }
    path_progress = s_proj;

    const auto end_pt = chassis_path.sample(total_s);
    const float ex_end = end_pt.x - pose_x;
    const float ey_end = end_pt.y - pose_y;
    const float dist_to_end = std::sqrt(ex_end * ex_end + ey_end * ey_end);
    const float along_to_end = ex_end * end_pt.tx + ey_end * end_pt.ty;
    const float rem_s = std::max(0.0f, total_s - s_proj);
    const float term_v = terminalSpeed(active_path, handoff_speed);

    // 到位判断：实际平移速度够低、剩余弧长与真实终点距离均到位、yaw 到位且稳定
    const float actual_speed = std::sqrt(est.east.v * est.east.v + est.north.v * est.north.v);
    const float yaw_done_err =
        std::fabs(math_utils::WrapAngle((yaw_from_deg + yaw_delta_deg) - yaw_fused_cont, -180.0f, 180.0f));
    const bool yaw_done = (path_yaw_phase == YawTurnPhase::NONE) ||
                          ((yaw_done_err < kYawDoneDeg) && (std::fabs(yaw_rate_meas) < kYawDoneOmega));
    const bool done = (actual_speed < kPathDoneSpeed) &&
                      (rem_s < kPathDoneDist) && (dist_to_end < kPathDoneDist) && yaw_done;
    float progress_ratio = (total_s > 1e-4f) ? (s_proj / total_s) : 1.0f;
    math_utils::Clamp(progress_ratio, 0.0f, 1.0f);
    if(done != chassis_path_state_msg.done ||
       chassis_path_state_msg.fault != 0U ||
       now - last_path_state_pub_ms >= 50U){
        chassis_path_state_msg.done = done;
        chassis_path_state_msg.fault = 0U;
        chassis_path_state_msg.progress = done ? 1.0f : progress_ratio;
        chassis_path_state_pub.Publish(chassis_path_state_msg);
        last_path_state_pub_ms = now;
    }

    // 1 kHz 空间速度包络查表 + 时间域限 Jerk/Accel 平滑斜坡
    planned_speed = done ? 0.0f : speed_plan.step(s_proj, dt);
    const float v_ref = planned_speed;

    // Frenet 切向/法向解耦控制：短微前瞻抵消转舵延迟而不切弯，法向无方块死区 PD 死咬中心线
    const auto local = chassis_path.sample(s_proj);
    const float nx = -local.ty;
    const float ny = local.tx;
    const float lat_err = (local.x - pose_x) * nx + (local.y - pose_y) * ny;
    const float v_lat = est.east.v * nx + est.north.v * ny;

    const float v_along_cmd = v_ref / (1.0f + kPathCteSlowGain * std::fabs(lat_err));
    const auto dir_pt = chassis_path.sample(std::min(total_s, s_proj + v_along_cmd * kPathDirLeadTime));
    const float eff_lat_err = (std::fabs(lat_err) > kPathTrackDeadBand) ? lat_err : 0.0f;
    const float v_lat_cmd = std::clamp(kPathTrackKp * eff_lat_err - kPathLatKd * v_lat,
                                       -kPathTrackMaxOut, kPathTrackMaxOut);

    ChassisTwist twist{};
    twist.vx = v_along_cmd * dir_pt.tx + v_lat_cmd * nx;
    twist.vy = v_along_cmd * dir_pt.ty + v_lat_cmd * ny;
    float along_cap = v_along_cmd;

    // 终点保护：
    // - 零终速路径在终点圈内平滑切入二维坐标吸合；
    // - 非零终速路径到达/越过终点面但尚未 done（如等待 yaw 收尾）时停止前蠕，改用二维吸合守住终点，防冲出终区。
    const bool zero_end_capture = (term_v <= 1e-4f && rem_s < kPathEndCaptureDist);
    const bool handoff_end_hold = (term_v > 1e-4f && rem_s < kPathEndCaptureDist &&
                                   (rem_s <= 0.03f || along_to_end <= 0.0f));
    if(zero_end_capture || handoff_end_hold){
        float vx_end = 0.0f, vy_end = 0.0f;
        if(dist_to_end > kPathTrackDeadBand){
            vx_end = kPathTrackKp * ex_end - kPathLatKd * est.east.v;
            vy_end = kPathTrackKp * ey_end - kPathLatKd * est.north.v;
            const float mag = std::sqrt(vx_end * vx_end + vy_end * vy_end);
            const float cap = zero_end_capture ? std::max(v_along_cmd, 0.8f) : 0.35f;
            if(mag > cap){
                vx_end *= cap / mag;
                vy_end *= cap / mag;
            }
        }
        const float blend = zero_end_capture
            ? (1.0f - std::clamp(rem_s / kPathEndCaptureDist, 0.0f, 1.0f))
            : 1.0f;
        twist.vx += blend * (vx_end - twist.vx);
        twist.vy += blend * (vy_end - twist.vy);
        along_cap = (along_to_end > 0.0f)
            ? std::max(zero_end_capture ? along_cap : 0.0f, std::min(0.6f, kPathTrackKp * dist_to_end))
            : 0.0f;
    }

    if(done){
        twist.vx = twist.vy = 0.0f;
        along_cap = 0.0f;
    }
    const float v_path = motion::limitTranslation(twist.vx, twist.vy, local.tx, local.ty, along_cap);

    // 连续航向闭环：
    // - START 模式沿路径弧长同步转并保持瞬心比保护；
    // - END 模式在进入窗口前严格保持原角度（避开 L1 禁区），进窗后按不低于 kYawEndMinAdvance 推进，
    //   避免被急弯或终点刹车低速拖成慢动作；终点低速收尾区直接锁定最终角允许原地补转。
    const auto yaw = yawWindow();
    const bool near_end_settle = (rem_s < 0.08f && actual_speed < 0.25f);
    const bool end_time_yaw = (path_yaw_phase == YawTurnPhase::END) &&
                              (yaw_window_len > 1e-6f) &&
                              (s_proj >= yaw_window_start_s);
    float v_yaw_adv = v_path;
    if(end_time_yaw){
        const float yaw_end_s = yaw_window_start_s + yaw_window_len;
        yaw_progress_s = std::clamp(std::max(yaw_progress_s + kYawEndMinAdvance * dt, s_proj),
                                    yaw_window_start_s, yaw_end_s);
        v_yaw_adv = (yaw_progress_s < yaw_end_s) ? std::max(v_path, kYawEndMinAdvance) : 0.0f;
    } else {
        yaw_progress_s = s_proj;
    }
    const float lead = std::min(v_yaw_adv * kYawPhaseLeadS, std::max(0.0f, yaw_progress_s - yaw_window_start_s));
    const float s_yaw = near_end_settle ? total_s : std::min(total_s, yaw_progress_s + lead);
    const float yaw_ref_base = yaw.angle(s_yaw);

    float yaw_ref;
    if(path_yaw_dir == YawTurnDir::AUTO){
        yaw_ref = yaw_fused_cont + math_utils::WrapAngle(yaw_ref_base - yaw_fused_cont, -180.0f, 180.0f);
    } else {
        yaw_ref = yaw_ref_base;
    }

    const float yaw_ctrl_err = yaw_ref - yaw_fused_cont;
    // 前馈斜率与角度参考同相位取在 s_yaw，避免 s_yaw 已到终点角后 yaw_ff 仍多推 kYawPhaseLeadS 导致旋转过冲
    const float yaw_ff = yaw.slope(s_yaw) * v_yaw_adv * kRadToDeg;
    float omega_des = yaw_ff + kYawKp * yaw_ctrl_err;
    math_utils::Clamp(omega_des, -kYawOmegaLimit, kYawOmegaLimit);

    float omega_cmd = omega_des;
    if(yaw_rate_valid){
        omega_cmd = omega_des + kYawKdRate * (omega_des - yaw_rate_meas);
    }
    if(!near_end_settle && !end_time_yaw && s_yaw < total_s){
        omega_cmd = yaw.limitCorrection(s_proj, v_path, yaw_ff, omega_cmd);
    }
    omega_cmd = done ? 0.0f : motion::limitYawRate(omega_cmd, last_path_omega, dt, kYawOmegaLimit, kPathYawAccel);
    last_path_omega = omega_cmd;
    twist.deg_omega = omega_cmd;

    dbg_yaw_ctrl.s_yaw = s_yaw;
    dbg_yaw_ctrl.v_ref = v_ref;
    dbg_yaw_ctrl.v_path = v_path;
    dbg_yaw_ctrl.yaw_ref_deg = yaw_ref;
    dbg_yaw_ctrl.yaw_err_deg = yaw_ctrl_err;
    dbg_yaw_ctrl.yaw_ff_dps = yaw_ff;
    dbg_yaw_ctrl.omega_des_dps = omega_des;
    dbg_yaw_ctrl.omega_cmd_dps = omega_cmd;

    SteerChassis_solver.run(twist);
}

void rebuildPath(uint8_t path_id){
    // 新路径一开始，先把到位标志、故障和进度清掉并广播
    chassis_path_state_msg = {};
    chassis_path_state_pub.Publish(chassis_path_state_msg);
    last_path_state_pub_ms = HAL_GetTick();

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

    // 起点用当前位姿覆盖，起点切向按当前速度优先 + 偏移自适应平滑衔接（防首段急拐或回勾）
    const HermitePath::Point preset_p0 = points[0];
    const HermitePath::Direction preset_dir0 = dirs[0];
    points[0].x = radar_est.east.p;
    points[0].y = radar_est.north.p;
    motion::computeStartDirection(points[0].x, points[0].y,
                                  preset_p0.x, preset_p0.y,
                                  points[1].x, points[1].y,
                                  preset_dir0.x, preset_dir0.y,
                                  radar_est.east.v, radar_est.north.v,
                                  dirs[0].x, dirs[0].y);

    chassis_path.setPath(points, dirs, preset.point_num);

}

// 计算本次路径的 yaw 旋转窗口：何时转、转多少，都在这里定
void rebuildYawWindow(void){
    yaw_window_start_s = 0.0f;
    yaw_window_len = 0.0f;
    yaw_from_deg = imu_data_msg.yaw_deg;
    yaw_delta_deg = 0.0f;
    resetYawEstimator();

    if(path_yaw_phase == YawTurnPhase::NONE || !chassis_path.isValid()){
        return;
    }

    const float short_delta = math_utils::WrapAngle(path_yaw_target_deg - yaw_from_deg, -180.0f, 180.0f);
    if(std::fabs(short_delta) < 1.0f){
        return; // 已经在目标上，不因指定方向而强行转一圈
    }

    yaw_delta_deg = short_delta;
    if(path_yaw_dir == YawTurnDir::CCW){
        if(yaw_delta_deg < 0.0f){
            yaw_delta_deg += 360.0f;
        }
    } else if(path_yaw_dir == YawTurnDir::CW){
        if(yaw_delta_deg > 0.0f){
            yaw_delta_deg -= 360.0f;
        }
    }

    const float total_s = chassis_path.getTotalLength();
    auto id = static_cast<uint8_t>(active_path);
    if(id < kPathPresetNum && kPathPresets[id].end_fraction >= 0){
        const auto &preset = kPathPresets[id];
        yaw_window_start_s = total_s * preset.begin_fraction;
        yaw_window_len = total_s * (preset.end_fraction - preset.begin_fraction);
        return;
    }
    float len = kYawMetersPer90 * std::fabs(yaw_delta_deg) / 90.0f;
    if(len > total_s){
        len = total_s;
    }

    if(path_yaw_phase == YawTurnPhase::START){
        yaw_window_start_s = 0.0f;
        yaw_window_len = len;
    } else {
        float end_s = total_s - kYawEndMargin;
        if(end_s < 0.0f){
            end_s = 0.0f;
        }
        yaw_window_start_s = (end_s > len) ? (end_s - len) : 0.0f;
        yaw_window_len = end_s - yaw_window_start_s;
    }
}
