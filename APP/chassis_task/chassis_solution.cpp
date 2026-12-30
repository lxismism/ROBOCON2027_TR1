#include "chassis_solution.hpp"
#include "bsp_dwt.h"

static constexpr float kHomeBecauseOfRest = 0.2f;

extern "C" {
volatile HomingDbg g_homing_dbg{};
}

// 换向滞回与瞬心保向阈值：消除 ±90° 临界翻舵抽搐与单轮过瞬心乱甩
static constexpr float kFlipHysteresisDeg = 95.0f;
static constexpr float kHoldEnterSpeed = 0.025f;
static constexpr float kHoldExitSpeed = 0.045f;
static constexpr float kCoordActiveWheelSpeed = 0.05f;
static constexpr float kChassisMovingPeakSpeed = 0.08f;

float SteerWheel::updateDirection(Velocity_t &io_target, bool chassis_moving){
    const float abs_speed = std::fabs(io_target.speed);
    if(chassis_moving && abs_speed < (holding_ ? kHoldExitSpeed : kHoldEnterSpeed)){
        holding_ = true;
        if(!hold_inited_){
            hold_dir_deg_ = current_velocity_.dir_deg;
            hold_inited_ = true;
        }
        const float diff = math_utils::WrapAngle(hold_dir_deg_ - current_velocity_.dir_deg, -180.0f, 180.0f);
        const float deg_output = (wheel_sum_deg_ + diff) * kWheelDirReduction;
        dirmotor_->setDegWithSpeed(deg_output, dirmotor_->kMaxDegSpeed);

        io_target.speed *= std::cos((io_target.dir_deg - hold_dir_deg_) * kDegToRad);
        io_target.dir_deg = hold_dir_deg_;

        const float steer_err = deg_output - dirmotor_->getSumDeg();
        return std::fmax(0.0f, std::cos(steer_err * kDegToRad));
    }

    holding_ = false;
    const float branch_dir = reverse_
        ? math_utils::WrapAngle(io_target.dir_deg + 180.0f, -180.0f, 180.0f)
        : io_target.dir_deg;
    float diff = math_utils::WrapAngle(branch_dir - current_velocity_.dir_deg, -180.0f, 180.0f);
    if(std::fabs(diff) > kFlipHysteresisDeg){
        reverse_ = !reverse_;
        diff = math_utils::WrapAngle(diff + 180.0f, -180.0f, 180.0f);
    }

    const float chosen_dir = math_utils::WrapAngle(current_velocity_.dir_deg + diff, -180.0f, 180.0f);
    hold_dir_deg_ = chosen_dir;
    hold_inited_ = true;
    if(reverse_){
        io_target.speed = -io_target.speed;
    }
    io_target.dir_deg = chosen_dir;

    const float deg_output = (wheel_sum_deg_ + diff) * kWheelDirReduction;
    dirmotor_->setDegWithSpeed(deg_output, dirmotor_->kMaxDegSpeed);
    const float steer_err = deg_output - dirmotor_->getSumDeg();
    return std::fmax(0.0f, std::cos(steer_err * kDegToRad));
}

void SteerWheel::applyDriveSpeed(float wheel_speed_mps){
    drivemotor_->setDegSpeed(wheel_speed_mps * kRadToDeg * kWheelDriveReduction / kWheelRadmeter);
}

void SteerWheel::setVelocity(Velocity_t target){
    const float scale = updateDirection(target, false);
    applyDriveSpeed(target.speed * scale);
}

void SteerWheel::stop(void){
    reverse_ = false;
    holding_ = false;
    hold_inited_ = false;
    hold_dir_deg_ = current_velocity_.dir_deg;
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
    // 航向角速度相位超前补偿：抵消 IMU 传输与舵向滞后引起的边走边自转圆弧漂移
    const float yaw = (cur_world_pose_.yaw_deg + twist.deg_omega * motion::kYawSkewLeadS) * kDegToRad;
    const float speed = std::sqrt(twist.vx * twist.vx + twist.vy * twist.vy);
    const float body_vx = twist.vx * std::cos(yaw) + twist.vy * std::sin(yaw);
    const float body_vy = -twist.vx * std::sin(yaw) + twist.vy * std::cos(yaw);
    const float omega = twist.deg_omega * kDegToRad;
    const bool rest = speed < 0.01f && std::abs(omega) < 0.01f;
    rest_time_ = rest ? std::min(rest_time_ + dt, 1.0f) : 0.0f;

    for(uint8_t i = 0; i < kWheelNum; ++i){
        if(rest){
            const float rest_dir = (rest_time_ > kHomeBecauseOfRest) ? kWheelsRestDeg[i] : last_raw_dir_[i];
            velocitys_[i] = {rest_dir, 0.0f};
        } else {
            const float u = body_vx - omega * motion::kWheelY[i];
            const float v = body_vy + omega * motion::kWheelX[i];
            last_raw_dir_[i] = std::atan2(v, u) * kRadToDeg;
            velocitys_[i] = {last_raw_dir_[i], std::sqrt(u * u + v * v) * kDriveSign[i]};
        }
    }
    desaturate();

    float peak_speed = 0.0f;
    float raw_speeds[kWheelNum]{};
    for(uint8_t i = 0; i < kWheelNum; ++i){
        raw_speeds[i] = std::fabs(velocitys_[i].speed);
        peak_speed = std::max(peak_speed, raw_speeds[i]);
    }
    const bool chassis_moving = !rest && (peak_speed > kChassisMovingPeakSpeed);

    // 四轮统一余弦协调：承载轮共用最小余弦缩放，避免大角度翻舵过渡期推力不均把车推偏
    float wheel_scales[kWheelNum]{};
    float coord_scale = 1.0f;
    bool has_bearing_wheel = false;
    for(uint8_t i = 0; i < kWheelNum; ++i){
        wheel_scales[i] = steerwheels_[i].updateDirection(velocitys_[i], chassis_moving);
        if(!rest && raw_speeds[i] > kCoordActiveWheelSpeed){
            coord_scale = std::min(coord_scale, wheel_scales[i]);
            has_bearing_wheel = true;
        }
    }
    for(uint8_t i = 0; i < kWheelNum; ++i){
        const float scale = (has_bearing_wheel && raw_speeds[i] > kCoordActiveWheelSpeed)
            ? coord_scale
            : wheel_scales[i];
        steerwheels_[i].applyDriveSpeed(velocitys_[i].speed * scale);
    }
}

void SteerChassis::stop(void){
    rest_time_ = 0.0f;
    for(uint8_t i = 0; i < kWheelNum; ++i){
        const float cur_dir = wheel(i).dir_deg;
        last_raw_dir_[i] = cur_dir;
        velocitys_[i] = {cur_dir, 0.0f};
        steerwheels_[i].stop();
    }
}

void SteerChassis::snapshot(){
    for(unsigned i = 0; i < 4; ++i){
        auto &sw = steerwheels_[i];
        sw.updateWheelState();
        wheel_ms[i] = sw.feedback.ms;
    }
}

void SteerChassis::ForWardKine(const pub_imu_data &imu_data){
    cur_world_pose_.yaw_deg = imu_data.yaw_deg;
    estimate.predict(HAL_GetTick());
    drive_feedback_valid = false;
    wheel_valid = false;
}
