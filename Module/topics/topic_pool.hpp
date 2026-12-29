/**
 * @file topic_pool.hpp
 * @author your name (you@domain.com)
 * @brief topic_pool里是发布订阅功能的消息包
 * @version 0.1
 * @date 2026-10-04
 * 
 * @copyright Copyright (c) 2026
 * 
 */

#pragma once

#include "rm_pocket.hpp"
#include <stdint.h>
#include <stdbool.h>

enum class ControlMode : uint8_t {
  PURELY_MANUAL = 0,  //x方向速度， y方向速度， 目标yaw
  AUTOMATIC,  //x坐标， y坐标， 目标yaw
  PATH_READY,     //路径跟踪就绪：底盘原地锁住，等待 swE 启动
  PATH_TRACKING,  //路径跟踪运行中：x_tar/y_tar/yaw_deg 不使用
};

//用于hermite路径规划
enum class ChassisPathId :uint8_t{
  SKY_AREA = 0,       //从起点去天空块区
  CHANGE_AREA_1,      //从天空块区去交换区 1
  GROUND_AREA_1,      //从交换区去大地块区域 1
  CHANGE_AREA_2,      //从大地块区去交换区 2
  GROUND_AREA_2,      //从交换区去大地块区域 2
  CHANGE_AREA_3,      //从大地块区去交换区 3
  BALL,               //从交换区去拿球
  CHANGE_AREA_4,      //从拿球那地方去交换区 4
  PATH_NUM,
};


struct pub_chassis_cmd{
  /**
  * @brief 

    PURELY_MANUAL:
      x_tar:vx
      y_tar:vy
      yaw_deg: yaw_deg
    
    AUTOMATIC:
      x_tar:x_tar_pos
      y_tar:y_tar_pos
      yaw_deg: yaw_target_deg

    PATH_TRACKING:
      path_id: 选择预设路径（ChassisPathId）
  *
  */

  ControlMode cmd_type;
  float x_tar;
  float y_tar;
  float yaw_deg;
  //float yaw_deg_speed;
  ChassisPathId path_id;
};

struct pub_chassis_FK_pose{
  float x;
  float y;
  float yaw_deg;
};

struct pub_imu_data{
  float roll_deg;   // 滚转角
  float pitch_deg; // 俯仰角
  float yaw_deg;  // 偏航角，绕Z轴旋转，范围 -π ~ +π
  float yaw_rate_dps; // 相邻yaw帧差分+低通得到的角速度 deg/s
  uint32_t seq;       // 每收到一帧0x53角度帧递增，用于判新帧/新鲜度
};

struct pub_rc_data{
  uint16_t joyRHori;      //CH1
  uint16_t joyRVert;      //CH2
  uint16_t joyLVert;      //CH3
  uint16_t joyLHori;      //CH4

  RC_2_Pos_SW_State_t swA;      //CH5
  RC_3_Pos_SW_State_t swB;      //CH6
  RC_3_Pos_SW_State_t swC;      //CH7
  RC_2_Pos_SW_State_t swD;      //CH8
  RC_BTN_SW_State_t swE;      //CH9
  uint16_t pot;      //CH10 手柄背后的那个电位器

  uint16_t channel_11;      //CH11
  uint16_t channel_12;      //CH12
  uint16_t channel_13;      //CH13
  uint16_t channel_14;      //CH14
  uint16_t channel_15;      //CH15
  uint16_t channel_16;      //CH16

  RC_BTN_SW_State_t last_swE;
  bool online;          // 仅有效遥控帧为 true，掉线时发布 false


};  //size:30byte

struct pub_vision_pose{
  float x;
  float y;
  float yaw_deg;
  uint32_t timestamp_ms;
};

enum class GripHoldState : uint8_t {
  TRACKING = 0,
  HOLDING,
  RELEASE_REQUIRED,
};

struct ClawUnitCmd{
  bool rise_active;   ///< false: 仅上电同步不输出；true: 按目标角度执行
  bool rotate_active; ///< false: 仅同步位置，翻转电机用零增益；true: 按目标角度执行
  bool grip_active;   ///< false: 仅上电同步不输出；true: 按目标角度执行
  bool grip_opening;  ///< 合拢角度增大，反向拨杆退出夹持
  float rise_deg;     ///< 抬升电机目标角度 (°)
  float rotate_deg;   ///< 翻转电机目标角度 (°)
  float grip_deg;     ///< 夹取电机目标角度 (°)
};

struct ClawUnitState{
  bool rise_ready;
  bool rotate_ready;
  bool grip_ready;
  GripHoldState grip_hold_state;
  float rise_deg;
  float rotate_deg;
  float grip_deg;
};

enum class GripProfile : uint8_t { Default, Down, Up };

// Tail shares middle.rise. Only the independent grip travels in the command.
enum class TailIntent : uint8_t { Position, Close, Open };
struct TailGripCmd {
  float grip_deg{};
  uint32_t rc_ms{};
  bool grip_active{};
  TailIntent intent{};
  static constexpr uint32_t timeout_ms = 60U;
};

struct pub_claw_cmd{
  ClawUnitCmd claw1; ///< 夹爪1：3508(0x202) + 高擎新版(ID=1) + 灵足(ID=2)
  ClawUnitCmd claw2; ///< 夹爪2：3508(0x203) + 高擎新版(ID=5) + 灵足 EL05(ID=7)
  ClawUnitCmd middle; ///< 中间夹爪：CAN3 上的 3508/2006，CAN2 上的 DM4310
  GripProfile outer_profile{};
  GripProfile inner_profile{};
  TailGripCmd tail{};
};

struct pub_claw_state{
  ClawUnitState claw1;
  ClawUnitState claw2;
  ClawUnitState middle;
  ClawUnitState tail{};
};

struct pub_chassis_path_state{
  bool done;
  uint8_t fault;   // 底盘 PathFault 位掩码（bit0~4: 几何/雷达/轮速/IMU/电机，0=正常）
  float progress;  // 当前路径弧长进度 [0.0f, 1.0f]
};
//天空方块的状态
struct pub_kfs_status{
  uint8_t status;
};

// 整车灯带显示模式（由 controlTask 统一归类，低优先级任务渲染）
enum class RobotLedMode : uint8_t {
  RC_OFFLINE = 0,       // 遥控器掉线
  MANUAL,               // 手动模式（swD = UP）
  AUTO_READY,           // 自动就绪（READY，等按 swE 发车）
  AUTO_PATH_RUNNING,    // 自动路径跟踪中
  AUTO_PATH_FAULT,      // 底盘路径故障锁停（path_fault != 0）
  AUTO_WAIT_FINE_TUNE,  // 路径已到位，进入摇杆微调，等按 swE 进下一步
  AUTO_CLAW_RUNNING,    // 夹爪自动动作执行中
  AUTO_WAIT_CONFIRM,    // 夹爪已完成（或当前屏蔽夹爪），等按 swE 进下一步
  AUTO_FINISHED,        // 整套自动流程完成
  AUTO_FAULT,           // 全局状态机故障
};

struct pub_robot_led_state{
  RobotLedMode mode;
  uint8_t path_fault;   // 底盘 PathFault 位掩码（bit0~4: 几何/雷达/轮速/IMU/电机）
  uint8_t step_index;   // 当前 GlobalState 序号（0 ~ 19）
  float path_progress;  // 当前路径弧长进度 [0.0f, 1.0f]
};
