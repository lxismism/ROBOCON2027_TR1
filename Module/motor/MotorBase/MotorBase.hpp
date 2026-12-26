/**
 * @file Motor.hpp
 * @author lxlx (1729649497@qq.com)
 * @brief 
 * @version 0.1
 * @date 2026-09-30
 * 
 * @copyright Copyright (c) 2026
 * 
 */

#pragma once

#include "Canbus.hpp"
#include "pid_controller.hpp"
#include "mit_controller.hpp"
#include "math_utils.hpp"
#include "ramp_planner.hpp"

class MotorBase{

enum class OutputType : uint8_t { NONE = 0, SPEED, DEGREE, DEG_WITH_SPEED, MIT};


public:
    MotorBase() = default;

    void setCmd(float cmd){
        if(cmd > max_cmd_){
            cmd = max_cmd_;
        }
        if(cmd < -max_cmd_){
            cmd = -max_cmd_;
        }
        cmd_ = cmd;
    }
    
    void setDegSpeed(float deg_speed) { 

        ref_deg_speed_ = deg_speed;
        
    }
    void setDeg(float deg) { 

        ref_deg_ = deg;
        
    }
    void setDegWithSpeed(float deg, float deg_speed){
        const auto mask = __get_PRIMASK();
        __disable_irq();
        ref_deg_ = deg;
        ref_deg_speed_ = deg_speed;
        track_trajectory_ = false;
        __set_PRIMASK(mask);
    }

    // DEG_WITH_SPEED 模式，外部已规划的累计角度与有符号角速度前馈（°、°/s）。
    void setDegTrajectory(float deg, float deg_speed){
        const auto mask = __get_PRIMASK();
        __disable_irq();
        ref_deg_ = deg;
        ref_deg_speed_ = deg_speed;
        track_trajectory_ = true;
        __set_PRIMASK(mask);
    }

    void setMit(float ref_deg, float ref_deg_speed, float ref_torque){
        ref_deg_ = ref_deg;
        ref_deg_speed_ = ref_deg_speed;
        ref_torque_ = ref_torque;
    }


    void deg_init(float speed_kp, float speed_ki, float speed_kd, float speed_max_out, float speed_max_IL,
        float pid_speed_improve, float speed_deadband,
        float deg_kp, float deg_ki, float deg_kd, float max_deg, float deg_max_IL,
        float pid_deg_improve, float deg_deadband, float output_filter_rc = 0.0f);

    void deg_speed_init(float speed_kp, float speed_ki, float speed_kd, float speed_max_out, float speed_max_IL,
        float pid_speed_improve, float speed_deadband,float output_filter_rc = 0.0f);

    void deg_with_speed_init(float speed_kp, float speed_ki, float speed_kd, float speed_max_out, float speed_max_IL,
        float pid_speed_improve, float speed_deadband,
        float deg_kp, float deg_ki, float deg_kd, float max_deg, float deg_max_IL,
        float pid_deg_improve, float deg_deadband, float a_max, float output_filter_rc = 0.0f);

    void mit_init(float kp, float kd, float Maxout, float DeadBand);

    

    void computeOutput(void);
    
    float getRefDeg(void) const { return ref_deg_; }
    float getRefDegSpeed(void) const { return ref_deg_speed_; }
    float getSingleDeg(void) const { return single_deg_; }
    float getSumDeg(void) const { return sum_deg_; }
    float getDegSpeed(void) const { return deg_speed_; }
    float getTorque(void) const {return torque_; }
    float getTemperature(void) const { return temperature_; }

    const PID_t& getDegPid(void) const { return deg_pid_; }             //角度环PID，调试打印用
    const PID_t& getSpeedPid(void) const { return deg_speed_pid_; }  //速度环PID，调试打印用

protected:
    float cmd_{0.0f};
    float ref_deg_speed_{0.0f};
    float ref_deg_{0.0f};
    float ramp_deg_{0.0f};
    float ramp_deg_speed_{0.0f};
    float ref_torque_{};
    
    float max_cmd_{99999.0f};
    float reduction_ratio_{1.0f};

    float single_deg_{0.0f};    //转子在单圈内的绝对位置
    float sum_deg_{0.0f};       //电机输出轴累计的角度
    float deg_speed_{0.0f};     //电机输出轴角速度
    float torque_{0.0f};        //输出轴扭矩
    float temperature_{0.0f};

    float kCurToTorque_{};       //转矩常数，单位N*m/A

    virtual bool isMotorOffline() const{
        return false;
    }

private:
    PID_t deg_speed_pid_{};
    PID_t deg_pid_{};
    MIT_t mit_{};
    S_RampPlanner deg_planner_{};
    bool track_trajectory_{false};
    OutputType output_type_{};
    void pidDegUpdate(void) {
        ref_deg_speed_ = PID_Calculate(&deg_pid_, sum_deg_, ref_deg_);
        cmd_ = PID_Calculate(&deg_speed_pid_, deg_speed_, ref_deg_speed_);
    }

    void pidDegSpeedUpdate(void){
        cmd_ = PID_Calculate(&deg_speed_pid_, deg_speed_, ref_deg_speed_);
    }

    void pidDegWithSpeedUpdate(void){
        // CAN 发送任务和指令发布任务可能互相抢占，三个量取同一拍。
        const auto mask = __get_PRIMASK();
        __disable_irq();
        const float angle = ref_deg_;
        const float speed = ref_deg_speed_;
        const bool tracking = track_trajectory_;
        __set_PRIMASK(mask);

        ramp_deg_ = tracking ? angle : deg_planner_.computeOutput(angle, speed);
        const float feedforward = tracking ? speed : deg_planner_.getAccel();
        ramp_deg_speed_ = PID_Calculate(&deg_pid_, sum_deg_, ramp_deg_, feedforward);
        cmd_ = PID_Calculate(&deg_speed_pid_, deg_speed_, ramp_deg_speed_);
    }

    void mitUpdate(void){
        setCmd(MIT_Calculate(&mit_, ref_deg_,sum_deg_, 
            ref_deg_speed_, deg_speed_, ref_torque_) / kCurToTorque_ * 1000.0f); //因为电流单位统一用mA，所以在这里换单位        
    }

    void resetPids(void){
        PID_Reset(&deg_pid_);
        PID_Reset(&deg_speed_pid_);
    }    

    void resetMits(void){
        MIT_Reset(&mit_);
    }


};


