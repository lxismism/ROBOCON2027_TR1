/**
 * @file led_indicator.hpp
 * @brief 整车自动/手动/故障灯带状态渲染接口（双灯带对称同步显示）
 */

#pragma once

#include "topic_pool.hpp"
#include "ws2812.hpp"
#include <cstdint>

/**
 * @brief 根据整车状态渲染单条 WS2812 像素缓冲（仅写显存，调用方再执行 strip.show()）
 * @param strip  目标灯带实例（支持任意颗数，自动按长度适配进度条与波纹）
 * @param state  controlTask 发布的最新整车状态快照
 * @param now_ms 当前毫秒时刻（HAL_GetTick()），用于驱动闪烁/呼吸/流动动效
 */
void renderRobotLed(Ws2812& strip, const pub_robot_led_state& state, uint32_t now_ms);

