/**
 * @file WitMotionimu.cpp
 * @author lxlx (1729649497@qq.com)
 * @brief 
 * @version 0.1
 * @date 2026-11-13
 * 
 * @copyright Copyright (c) 2026
 * 
 */

#include "WitMotionimu.hpp"

#include "math_utils.hpp"
#include "bsp_dwt.h"
#include <cmath>


uint8_t WitMotionimu::processByte(uint8_t byte){

    switch (state_) {
        case rx_state_Witimu_t::WAIT_HEADER : {
            if(byte == 0x55){
                rx_buf_[0] = byte;
                rx_idx_++;
                state_ = rx_state_Witimu_t::WAIT_TYPE;
            }
        } break;

        case rx_state_Witimu_t::WAIT_TYPE : {
            if(byte == 0x53){
                rx_buf_[1] = byte;
                rx_idx_++;
                state_ = rx_state_Witimu_t::WAIT_DATA;
            } else {
                resetState();
            }

        } break;

        case rx_state_Witimu_t::WAIT_DATA : {
            rx_buf_[rx_idx_] = byte;
            rx_idx_++;
            if(rx_idx_ >= (kRxBufLen - 1U)){
                state_ = rx_state_Witimu_t::WAIT_SUM;
            }
        } break;

        case rx_state_Witimu_t::WAIT_SUM : {
            uint8_t rx_sum = calculateSum(rx_buf_);
            resetState();
            if(rx_sum == byte){
                rx_buf_[10] = byte;
                
                int16_t raw_roll = static_cast<int16_t>(
                    (static_cast<uint16_t>(rx_buf_[3]) << 8) | 
                    static_cast<uint16_t>(rx_buf_[2]));

                int16_t raw_pitch = static_cast<int16_t>(
                    (static_cast<uint16_t>(rx_buf_[5]) << 8) | 
                    static_cast<uint16_t>(rx_buf_[4]));

                int16_t raw_yaw = static_cast<int16_t>(
                    (static_cast<uint16_t>(rx_buf_[7]) << 8) | 
                    static_cast<uint16_t>(rx_buf_[6]));

                //data[8]~data[9]是版本号,data[10]是校验和

                if(!is_inited_){
                    offset_.roll_deg = static_cast<float>(raw_roll) * 180.0f / 32768.0f;
                    offset_.pitch_deg = static_cast<float>(raw_pitch) * 180.0f / 32768.0f;
                    offset_.yaw_deg = static_cast<float>(raw_yaw) * 180.0f / 32768.0f;
                    is_inited_ = true;
                }

                const pub_imu_data actual_data{
                    static_cast<float>(raw_roll) * 180.0f / 32768.0f - offset_.roll_deg,
                    static_cast<float>(raw_pitch) * 180.0f / 32768.0f - offset_.pitch_deg,
                    static_cast<float>(raw_yaw) * 180.0f / 32768.0f - offset_.yaw_deg
                };

                newest_data_.roll_deg = math_utils::WrapAngle(actual_data.roll_deg, -180.0f,180.0f);
                newest_data_.pitch_deg = math_utils::WrapAngle(actual_data.pitch_deg, -180.0f, 180.0f);
                newest_data_.yaw_deg = math_utils::WrapAngle(actual_data.yaw_deg, -180.0f, 180.0f);

                // IMU只输出绝对角度帧(0x53)，这里只在收到新角度帧时用相邻帧差分得到角速度。
                // 200Hz角度帧下 dt≈5ms；低通抑制差分噪声，供路径跟踪做连续阻尼。
                constexpr float kRateLpfAlpha = 0.45f;
                constexpr float kRateValidDtMin = 0.0015f;
                constexpr float kRateValidDtMax = 0.030f;
                constexpr float kRateAbsMaxDps = 900.0f;
                if(has_last_frame_){
                    const float dt = DWT_GetDeltaT(&last_frame_cyc_);
                    if(dt >= kRateValidDtMin && dt <= kRateValidDtMax){
                        const float dyaw = math_utils::WrapAngle(
                            newest_data_.yaw_deg - last_yaw_deg_, -180.0f, 180.0f);
                        const float raw_rate = dyaw / dt;
                        if(std::fabs(raw_rate) <= kRateAbsMaxDps){
                            yaw_rate_dps_ += kRateLpfAlpha * (raw_rate - yaw_rate_dps_);
                        } else {
                            yaw_rate_dps_ *= 0.95f;   // 瞬时异常值衰减，不直接采信
                        }
                    } else if(dt > kRateValidDtMax){
                        yaw_rate_dps_ *= 0.8f;        // 掉帧/断流后慢慢衰减
                    }
                } else {
                    last_frame_cyc_ = DWT->CYCCNT;
                    has_last_frame_ = true;
                }
                last_yaw_deg_ = newest_data_.yaw_deg;
                ++seq_;
                newest_data_.yaw_rate_dps = yaw_rate_dps_;
                newest_data_.seq = seq_;
                    
                return 0x53;
            } 

        } break;

        default: {
            resetState();
        }
    }
    
    return 0U;

}


