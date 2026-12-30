/**
 * @file chassis_solution.hpp
 * @author lxlx (1729649497@qq.com)
 * @brief 
    底盘解算的四个舵轮布局如下：
            1    0   

            2    3

 * @version 0.1
 * @date 2026-10-07
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#pragma once

#include "gpio.h"
#include "odometry.hpp"
#include "speed_plan.hpp"

#include "MotorBase.hpp"
#include "CanBus.hpp"
#include "djiMotor.hpp"
#include "vescMotor.hpp"

#include "photogate.hpp"

#include "topic_pool.hpp"
#include "math_utils.hpp"
#include <array>

static constexpr uint8_t kWheelNum = 4U;        //轮数

static constexpr std::array<std::array<float, 2>, kWheelNum> edge_at_zeros{{
    {-75.0f, 105.0f},
    {120.0f, -60.0f},
    {120.0f, -60.0f},
    {-60.0f, 120.0f}
}};

static constexpr uint8_t homing_ways[kWheelNum]{0, 1, 0, 1};

extern PhotoGate chassis_photogate1;
extern PhotoGate chassis_photogate2;
extern PhotoGate chassis_photogate3;
extern PhotoGate chassis_photogate4;
extern std::array<PhotoGate*, kWheelNum> chassis_photogates;

struct Velocity_t{
    float dir_deg;  //单位为°
    float speed;
};

struct ChassisPose{
    float x;
    float y;
    float yaw_deg;
};

struct ChassisTwist{
    float vx;
    float vy;
    float deg_omega;
};

// 供 Ozone 实时观测光电门与找零状态（在 Watched Data 中直接添加 g_homing_dbg 展开查看）
struct HomingWheelDbg {
    uint8_t ready;           // 1=本轮找零完成
    uint8_t dir_online;      // 1=舵向 C620 在线
    uint8_t homing_state;    // 0=Find1, 1=Find2, 2=Find3, 3=Check, 4=Finish
    uint8_t raw_pin;         // 实时 GPIO 电平（0=低电平/遮挡，1=高电平/未遮挡）
    uint8_t blocked;         // PhotoGate::isBlocked()（1=遮挡，0=未遮挡）
    uint32_t raw_edge_cnt;   // 实时引脚电平跳变总次数（不依赖电机在线，手转舵轮可测光电门好坏）
    uint32_t rising_cnt;     // homing() 捕获的遮挡上升沿次数
    uint32_t falling_cnt;    // homing() 捕获的离开下降沿次数
    uint32_t check_fail_cnt; // Check 校验失败（偏差>=5°）回退次数
    float motor_sum_deg;     // 舵向电机当前累计角 (°)
    float ramp_deg;          // 找零斜坡目标角 (°)
    float first_zero;        // 第 1 次原始零点
    float second_zero;       // 第 2 次原始零点
    float third_zero;        // 第 3 次原始零点
    float first_off;         // Wrap 到 [-180,180) 后的第 1 次偏置
    float second_off;        // Wrap 到 [-180,180) 后的第 2 次偏置
    float third_off;         // Wrap 到 [-180,180) 后的第 3 次偏置
    float deg_offset;        // 最终锁定的零点偏置 (°)
};

struct HomingDbg {
    uint32_t tick_ms;        // 刷新时间戳（确认数据在实时更新）
    uint8_t all_ready;       // 1=四轮全部找零完成
    uint8_t ready_mask;      // bit0~3 对应 0~3 号轮完成状态（0x0F=全完成）
    uint8_t blocked_mask;    // bit0~3 对应 0~3 号光电门实时遮挡状态（低电平=1）
    HomingWheelDbg wheel[kWheelNum]; // 0=PD14(右上) 1=PD15(左上) 2=PF8(左下) 3=PF9(右下)
};

extern "C" volatile HomingDbg g_homing_dbg;

class SteerWheel{
public:
    SteerWheel() = default;

    enum class HomingState : uint8_t{
        Find_First_Zero = 0,
        Find_Second_Zero,
        Find_Third_Zero,
        Check,
        Finish,
    };

    void init(C620Motor* dirmotor, VESCMotor* drivemotor, PhotoGate* photogate, 
              uint8_t homing_way, const std::array<float, 2>& edge_at_zero){
        dirmotor_ = dirmotor;
        drivemotor_ = drivemotor;
        photogate_ = photogate;
        homing_way_ = homing_way;
        edge_at_zero_ = edge_at_zero;
    }
    void setVelocity(Velocity_t target);
    float updateDirection(Velocity_t &io_target, bool chassis_moving);
    void applyDriveSpeed(float wheel_speed_mps);
    void stop(void);                 // 原地保持：舵轮锁住当前角度，驱动轮零速
    void homing(void);
    void fillHomingDebug(volatile HomingWheelDbg &out);
    bool IsReady(void) { return hashoming_; }
    Velocity_t getVelocity(){ return current_velocity_; }
    bool directionOnline() const{ return !dirmotor_->isOffline(); }

    // 同一轮的 CAN 反馈一次取完，临界区外再换算角度和线速度。
    struct Feedback {
        float sum_deg, dps, current, duty;
        uint32_t ms, seq;
    };
    Feedback feedback{};
    void updateWheelState(){
        const auto mask = __get_PRIMASK();
        __disable_irq();
        feedback = {dirmotor_->getSumDeg(), drivemotor_->getDegSpeed(), drivemotor_->motorCurrent(),
                    drivemotor_->duty(), drivemotor_->sampleMs(), drivemotor_->sampleSeq()};
        __set_PRIMASK(mask);
        updateDirDeg();
        updateSpeed();
    }

private:
    static constexpr float kWheelDiameter = 0.104f;     //轮径
    static constexpr float kWheelRadmeter = kWheelDiameter / 2.0f;      //轮半径
    static constexpr float kWheelCirmeter = kPI * kWheelDiameter;        //轮周
    static constexpr float kWheelDriveReduction = 1.0f;     //电机输出轴->驱动轮的减速比
    static constexpr float kWheelDirReduction = 1.0f;       //电机输出轴->舵向轮的减速比

    C620Motor* dirmotor_{};
    VESCMotor* drivemotor_{};
    PhotoGate* photogate_{};

/*------------------------------homing----------------------------*/
    uint8_t homing_way_{0};  //默认逆时针转动来归零
    std::array<float, 2> map_{1.0f, -1.0f};


    std::array<float, 2> edge_at_zero_{-150.0f, 30.0f};     //这个数组存的，是两个cnc边沿，在极坐标中的真实位置，由且仅由安装位置决定。
                                                                    //编号为0的数组意为逆时针针转时，遇到的上升沿位置，这里根据0号轮填了个默认值。
    float deg_offset_{};
    float ramp_deg_homing_{};
    float deg_homing_speed_{0.2f};

    float first_zero_{};    
    float second_zero_{};
    float third_zero_{};

    HomingState homing_state_{};
    bool hashoming_{false};
    uint8_t raw_pin_inited_{0U};
    uint8_t last_raw_pin_{1U};
    uint32_t raw_edge_cnt_{0U};
    uint32_t rising_cnt_{0U};
    uint32_t falling_cnt_{0U};
    uint32_t check_fail_cnt_{0U};
    float last_check_off_[3]{};
/*------------------------------homing----------------------------*/

    Velocity_t current_velocity_{};

    float wheel_sum_deg_{0.0f};
    float hold_dir_deg_{0.0f};
    bool reverse_{false};
    bool holding_{false};
    bool hold_inited_{false};

    void updateDirDeg(){
        wheel_sum_deg_ = feedback.sum_deg / kWheelDirReduction;
        current_velocity_.dir_deg = math_utils::WrapAngle(wheel_sum_deg_ - deg_offset_,
            -180.0f, 180.0f);
    }

    void updateSpeed(){
        current_velocity_.speed = feedback.dps * kDegToRad * kWheelRadmeter / kWheelDriveReduction;
    }

};

class SteerChassis{
    
    /*
        1    0   

        2    3
    */

public:
    SteerChassis(const std::array<C620Motor* , kWheelNum> &dirmotors,
                 const std::array<VESCMotor* , kWheelNum> &drivemotors){
        for(uint8_t i = 0; i < kWheelNum; ++i){
            steerwheels_[i].init(dirmotors[i], drivemotors[i], 
                chassis_photogates[i], homing_ways[i], edge_at_zeros[i]);
        }
    }

    void run(const ChassisTwist &cmd);
    const SteerWheel::Feedback &feedback(unsigned i) const{ return steerwheels_[i].feedback; }
    Velocity_t wheel(unsigned i){ return steerwheels_[i].getVelocity(); }
    Velocity_t target(unsigned i) const{ return velocitys_[i]; }

    motion::Estimator estimate{};
    uint32_t wheel_ms[4]{};
    float residual{};
    bool wheel_valid{};
    bool drive_feedback_valid{};

    void stop(void);

    void homing(void){
        for(uint8_t i = 0; i < kWheelNum; ++i){
            steerwheels_[i].homing();
        }
    }

    void updateHomingDebug(void);

    bool HasHoming(void){

        bool has_homing = (steerwheels_[0].IsReady() &&
                steerwheels_[1].IsReady() &&
                steerwheels_[2].IsReady() &&
                steerwheels_[3].IsReady());

        if(!has_homing){
            resetPose();
        }

        return has_homing;
    }

    void updateChassisState(const pub_imu_data &imu_data){
        snapshot();
        ForWardKine(imu_data);
    }

    ChassisPose getChassisPose(){ return cur_world_pose_; }
    ChassisTwist getChassisTwist(void) const { return chassis_actual_twist_; }
    float getAccX() const { return acc_x_; }
    float getAccY() const { return acc_y_; }



private:


    static constexpr float kWheelsRestDeg[kWheelNum]{
        std::atan2(motion::kWheelX[0], -motion::kWheelY[0])*kRadToDeg,
        std::atan2(motion::kWheelX[1], -motion::kWheelY[1])*kRadToDeg,
        std::atan2(motion::kWheelX[2], -motion::kWheelY[2])*kRadToDeg,
        std::atan2(motion::kWheelX[3], -motion::kWheelY[3])*kRadToDeg
    };
    uint32_t run_time_{};
    float last_raw_dir_[kWheelNum]{};
    void snapshot();
    static constexpr std::array<float, 4> kDriveSign{1.0f, 1.0f, 1.0f, -1.0f}; //由于机械安装问题，每个轮子正转方向可能不一样，这个符号表以测试结果为准

    SteerWheel steerwheels_[kWheelNum]{};
    Velocity_t velocitys_[kWheelNum]{};
    ChassisTwist chassis_actual_twist_{};

    float acc_x_{};       // 底盘实际 x 加速度 m/s^2
    float acc_y_{};       // 底盘实际 y 加速度 m/s^2

    ChassisPose cur_world_pose_{};


    float rest_time_{};

    /**
     * @brief   稀释函数，即当有一个轮子速度超过设置的最大轮速
              就把所有轮子的速度都通过映射方式，使得原来目标速
              度最大的轮子的速度等于设置的物理极限（当然，这个
              设置的物理极限是留有很多余量的，u8电机哪有这么拉）
     * 
     */
    void desaturate(){
        float max_speed = 0.0f;
        
        for(uint8_t i = 0; i < kWheelNum; ++i){
            const float speed = std::fabs(velocitys_[i].speed);
            if(speed > max_speed){
                max_speed = speed;
            }
        }

        if(max_speed < motion::kMaxWheelSpeed){
            return;
        }

        const float scale = motion::kMaxWheelSpeed / max_speed;
        for(uint8_t i = 0; i < kWheelNum; ++i){
            velocitys_[i].speed *= scale;
        }

    }

    void ForWardKine(const pub_imu_data &imu_data);

    void resetPose(){
        cur_world_pose_.x = 0.0f;
        cur_world_pose_.y = 0.0f;
        cur_world_pose_.yaw_deg = 0.0f;
        estimate = {};
        wheel_valid = false;
        drive_feedback_valid = false;
    }

};
