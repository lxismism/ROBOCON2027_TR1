#include "chassis_solution.hpp"
#include "bsp_dwt.h"

static constexpr float kMaxDt = 0.02f;
static constexpr float kHomeBecauseOfRest = 0.2f;

extern "C" {
volatile HomingDbg g_homing_dbg{};
}

void SteerWheel::setVelocity(Velocity_t target){
    float diff = target.dir_deg - current_velocity_.dir_deg;
    if(std::fabs(diff) > 270.0f){
        diff -= std::copysign(360.0f, diff);
    } else if(std::fabs(diff) > 90.0f){
        diff -= std::copysign(180.0f, diff);
        target.speed = -target.speed;
    }

    // 累计角交给电机内部的 S 曲线规划，驱动轮按本轮舵角误差补偿。
    const float deg_output = (wheel_sum_deg_ + diff) * kWheelDirReduction;
    dirmotor_->setDegWithSpeed(deg_output, dirmotor_->kMaxDegSpeed);
    const float steer_err = deg_output - dirmotor_->getSumDeg();
    const float scale = std::fmax(0.0f, std::cos(steer_err * kDegToRad));
    drivemotor_->setDegSpeed(target.speed * kRadToDeg * kWheelDriveReduction / kWheelRadmeter * scale);
}

void SteerWheel::stop(void){
    dirmotor_->setDegWithSpeed(wheel_sum_deg_ * kWheelDirReduction, dirmotor_->kMaxDegSpeed);
    drivemotor_->setDegSpeed(0.0f);
}

/**
 * @brief Homing function about single steerwheel
 * 
 */
void SteerWheel::homing(void){
    if(hashoming_ || dirmotor_->isOffline()) return;

    ramp_deg_homing_ += (map_[homing_way_] * deg_homing_speed_);
    dirmotor_->setDegWithSpeed(ramp_deg_homing_, dirmotor_->kMaxDegSpeed);
    photogate_->update();
    if(photogate_->hasRisingEdge()){
        ++rising_cnt_;
    } else if(photogate_->hasFallingEdge()){
        ++falling_cnt_;
    }
    
    switch (homing_state_) {
        case HomingState::Find_First_Zero :{
            if(photogate_->hasRisingEdge()){
                first_zero_ = dirmotor_->getSumDeg() - edge_at_zero_[homing_way_];
                homing_state_ = HomingState::Find_Second_Zero;
            } 
            else if(photogate_->hasFallingEdge()){
                first_zero_ = dirmotor_->getSumDeg() - edge_at_zero_[homing_way_^1];        //^1的作用：0变1,1变0，在此处是为了切换数组变量，这种方式优雅一点
                homing_state_ = HomingState::Find_Second_Zero;
            }
        }; break;

        case HomingState::Find_Second_Zero :{
            if(photogate_->hasRisingEdge()){
                second_zero_ = dirmotor_->getSumDeg() - edge_at_zero_[homing_way_];
                if(std::fabs(second_zero_ - first_zero_) > 170.0f){
                    homing_state_ = HomingState::Find_Third_Zero;
                }       //这个判断是为了防止光电门在边沿附近抖动导致误触发判断，需要超过170度才能保证，它经过的边沿跟第一次经过的不是同一个，不然没意义啊。
            }
            else if(photogate_->hasFallingEdge()){
                second_zero_ = dirmotor_->getSumDeg() - edge_at_zero_[homing_way_^1];
                if(std::fabs(second_zero_ - first_zero_) > 170.0f){
                    homing_state_ = HomingState::Find_Third_Zero;
                }       
            }
            

        }; break;

        case HomingState::Find_Third_Zero :{
            if(photogate_->hasRisingEdge()){
                third_zero_ = dirmotor_->getSumDeg() - edge_at_zero_[homing_way_];
                if(std::fabs(third_zero_ - second_zero_) > 170.0f){
                    homing_state_ = HomingState::Check;
                }       //这个判断是为了防止光电门在边沿附近抖动导致误触发判断，需要超过170度才能保证，它经过的边沿跟第一次经过的不是同一次，不然没意义啊。
            }
            else if(photogate_->hasFallingEdge()){
                third_zero_ = dirmotor_->getSumDeg() - edge_at_zero_[homing_way_^1];
                if(std::fabs(third_zero_ - second_zero_) > 170.0f){
                    homing_state_ = HomingState::Check;
                }       
            }
            
        }; break;

        case HomingState::Check :{
            const float first_offset_ = math_utils::WrapAngle(first_zero_, -180.0f, 180.0f);
            const float second_offset_ = math_utils::WrapAngle(second_zero_, -180.0f, 180.0f);
            const float third_offset_ = math_utils::WrapAngle(third_zero_, -180.0f, 180.0f);
            last_check_off_[0] = first_offset_;
            last_check_off_[1] = second_offset_;
            last_check_off_[2] = third_offset_;

            if(std::fabs(first_offset_ - second_offset_) < 5.0f &&
                std::fabs(second_offset_ - third_offset_) < 5.0f){
                deg_offset_ = (first_offset_ + second_offset_ + third_offset_) / 3.0f;
                homing_state_ = HomingState::Finish;
            } else {
                ++check_fail_cnt_;
                homing_state_ = HomingState::Find_First_Zero;
            }
        }; break;

        case HomingState::Finish :{
            hashoming_ = true;
        }; break;

    }
    
}

void SteerWheel::fillHomingDebug(volatile HomingWheelDbg &out){
    const uint8_t raw = photogate_->readRawPin();
    if(!raw_pin_inited_){
        last_raw_pin_ = raw;
        raw_pin_inited_ = 1U;
    } else if(raw != last_raw_pin_){
        ++raw_edge_cnt_;
        last_raw_pin_ = raw;
    }

    out.ready = hashoming_ ? 1U : 0U;
    out.dir_online = directionOnline() ? 1U : 0U;
    out.homing_state = static_cast<uint8_t>(homing_state_);
    out.raw_pin = raw;
    out.blocked = photogate_->isBlocked() ? 1U : 0U;
    out.raw_edge_cnt = raw_edge_cnt_;
    out.rising_cnt = rising_cnt_;
    out.falling_cnt = falling_cnt_;
    out.check_fail_cnt = check_fail_cnt_;
    out.motor_sum_deg = dirmotor_->getSumDeg();
    out.ramp_deg = ramp_deg_homing_;
    out.first_zero = first_zero_;
    out.second_zero = second_zero_;
    out.third_zero = third_zero_;
    out.first_off = last_check_off_[0];
    out.second_off = last_check_off_[1];
    out.third_off = last_check_off_[2];
    out.deg_offset = deg_offset_;
}

void SteerChassis::updateHomingDebug(void){
    uint8_t ready_mask = 0U;
    uint8_t blocked_mask = 0U;
    for(uint8_t i = 0; i < kWheelNum; ++i){
        steerwheels_[i].fillHomingDebug(g_homing_dbg.wheel[i]);
        if(g_homing_dbg.wheel[i].ready){
            ready_mask |= static_cast<uint8_t>(1U << i);
        }
        if(g_homing_dbg.wheel[i].raw_pin == 0U){
            blocked_mask |= static_cast<uint8_t>(1U << i);
        }
    }
    g_homing_dbg.ready_mask = ready_mask;
    g_homing_dbg.blocked_mask = blocked_mask;
    g_homing_dbg.all_ready = (ready_mask == 0x0FU) ? 1U : 0U;
    g_homing_dbg.tick_ms = HAL_GetTick();
}

void SteerChassis::run(const ChassisTwist &twist){
    float dt = std::clamp(DWT_GetDeltaT(&run_time_), 0.0001f, 0.002f);
    const float yaw = cur_world_pose_.yaw_deg * kDegToRad;
    float vx = twist.vx, vy = twist.vy;
    const float speed = std::sqrt(vx * vx + vy * vy);
    if(speed > motion::kMaxChassisSpeed){
        vx *= motion::kMaxChassisSpeed / speed;
        vy *= motion::kMaxChassisSpeed / speed;
    }
    const float body_vx = vx * std::cos(yaw) + vy * std::sin(yaw);
    const float body_vy = -vx * std::sin(yaw) + vy * std::cos(yaw);
    const float omega = twist.deg_omega * kDegToRad;
    const bool rest = speed < 0.01f && std::abs(omega) < 0.01f;
    rest_time_ = rest ? std::min(rest_time_ + dt, 1.0f) : 0;
    for(uint8_t i = 0; i < kWheelNum; ++i){
        if(!drive_feedback_valid || !steerwheels_[i].directionOnline()){
            stop();
            return;
        }
        if(rest){
            velocitys_[i].speed = 0.0f;
            if(rest_time_ > kHomeBecauseOfRest){
                velocitys_[i].dir_deg = kWheelsRestDeg[i];
            }
        } else {
            const float u = body_vx - omega * motion::kWheelY[i];
            const float v = body_vy + omega * motion::kWheelX[i];
            velocitys_[i] = {std::atan2(v, u) * kRadToDeg, std::sqrt(u * u + v * v) * kDriveSign[i]};
        }
    }
    desaturate();
    for(uint8_t i = 0; i < kWheelNum; ++i){
        steerwheels_[i].setVelocity(velocitys_[i]);
    }
}

void SteerChassis::stop(void){
    rest_time_ = 0;
    for(uint8_t i = 0; i < kWheelNum; ++i){
        velocitys_[i] = {wheel(i).dir_deg, 0};
        steerwheels_[i].stop();
    }
}

void SteerChassis::snapshot(){
    for(unsigned i = 0; i < 4; ++i){
        auto &sw = steerwheels_[i];
        sw.updateWheelState();
        wheel_ms[i] = sw.feedback.ms;
        sample_seq_[i] = sw.feedback.seq;
    }
}

void SteerChassis::ForWardKine(const pub_imu_data &imu_data){
    uint32_t now = HAL_GetTick();
    cur_world_pose_.yaw_deg = imu_data.yaw_deg;
    estimate.predict(now);
    unsigned fresh_mask = 0, available_mask = 0;
    drive_feedback_valid = true;
    for(unsigned i = 0; i < 4; ++i){
        // 手动和自动共用停车条件，FK 另按 12 ms 筛选观测。
        if(!sample_seq_[i] || now - wheel_ms[i] > 20){
            drive_feedback_valid = false;
        }
        if(sample_seq_[i] && now - wheel_ms[i] <= 12 && steerwheels_[i].directionOnline()){
            available_mask |= 1U << i;
            if(sample_seq_[i] != consumed_seq_[i]){
                fresh_mask |= 1U << i;
            }
        }
    }
    wheel_valid = __builtin_popcount(available_mask) >= 3 && now - batch_ms_ <= 15;
    if(__builtin_popcount(fresh_mask) < 3 || (fresh_mask != 15 && now - batch_ms_ < 8)){
        return;
    }
    float ux[4], uy[4];
    for(unsigned i = 0; i < 4; ++i){
        auto w = wheel(i);
        ux[i] = w.speed * kDriveSign[i] * std::cos(w.dir_deg * kDegToRad);
        uy[i] = w.speed * kDriveSign[i] * std::sin(w.dir_deg * kDegToRad);
        if(fresh_mask & (1U << i)){
            consumed_seq_[i] = sample_seq_[i];
        }
    }
    auto obs = motion::solve(ux, uy, fresh_mask);
    if(!obs.valid){
        return;
    }
    float yaw = imu_data.yaw_deg * kDegToRad;
    float vx = obs.vx * std::cos(yaw) - obs.vy * std::sin(yaw);
    float vy = obs.vx * std::sin(yaw) + obs.vy * std::cos(yaw);
    residual = obs.residual;
    estimate.wheels(vx, vy, residual);
    float dt = (now - batch_ms_) * 0.001f;
    if(dt > 0 && dt <= kMaxDt){
        acc_x_ += 0.4f * ((vx - chassis_actual_twist_.vx) / dt - acc_x_);
        acc_y_ += 0.4f * ((vy - chassis_actual_twist_.vy) / dt - acc_y_);
        cur_world_pose_.x += vx * dt;
        cur_world_pose_.y += vy * dt;
    }
    chassis_actual_twist_ = {vx, vy, obs.omega * kRadToDeg};
    batch_ms_ = now;
    wheel_valid = true;
}
