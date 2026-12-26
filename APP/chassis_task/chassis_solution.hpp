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
    void stop(void);                 // 原地保持：舵轮锁住当前角度，驱动轮零速
    void homing(void);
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
/*------------------------------homing----------------------------*/

    Velocity_t current_velocity_{};

    float wheel_sum_deg_{0.0f};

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
    uint32_t run_time_{}, consumed_seq_[4]{}, sample_seq_[4]{}, batch_ms_{};
    void snapshot();
    static constexpr std::array<float, 4> kDriveSign{1.0f, 1.0f, 1.0f, -1.0f}; //由于机械安装问题，每个轮子正转方向可能不一样，这个符号表以测试结果为准

    static constexpr float kWheelMaxSpeed = motion::kMaxWheelSpeed;   //最大轮速，这个跟限制底盘最大移动速度不是一回事，它是为了避免解算时算出的单个轮子速度超过电机物理极限设计的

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

        if(max_speed < kWheelMaxSpeed){
            return;
        }

        const float scale = kWheelMaxSpeed / max_speed;
        for(uint8_t i = 0; i < kWheelNum; ++i){
            velocitys_[i].speed *= scale;
        }

    }

    void ForWardKine(const pub_imu_data &imu_data);

    void resetPose(){
        cur_world_pose_.x = 0.0f;
        cur_world_pose_.y = 0.0f;
        cur_world_pose_.yaw_deg = 0.0f;
        estimate={};wheel_valid=false;
    }

};
