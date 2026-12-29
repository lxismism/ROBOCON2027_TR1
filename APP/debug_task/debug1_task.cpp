/**
 * @file debug_task1.cpp
 * @author lxlx (1729649497@qq.com)
 * @brief APP调试层，专门用来测试程序
 * @version 0.1
 * @date 2026-09-06
 * 
 * @copyright Copyright (c) 2026
 * 
 */

#include "debug1_task.h"
#include "cmsis_os2.h"
#include "memory_map.h"
#include "double_buffer.hpp"
#include "lockfree_queue.hpp"
#include "UartPort.hpp"
#include "topics.hpp"
#include "mit_controller.hpp"

#include "Canbus.hpp"
#include "MotorBase.hpp"
#include "djiMotor.hpp"
#include "dmMotor.hpp"
#include "vescMotor.hpp"

#include "com_config.h"
#include "pid_controller.hpp"
#include "topic_pool.hpp"
#include "chassis_solution.hpp"
#include "chassis_task.h"
#include "math_utils.hpp"
#include "photogate.hpp"
#include "host_comm.hpp"

#include "UsbPort.hpp"
#include "UsbPortC.h"
#include "ws2812.hpp"
#include "led_indicator.hpp"

osThreadId_t Debug1_TaskHandle;

static TypedTopicSubscriber<pub_imu_data> imu_data_sub("imu_data", 8U);
static pub_imu_data imu_data{};

static TypedTopicSubscriber<pub_vision_pose> vision_pose_sub("vision_pose", 8U);
static pub_vision_pose vision_pose_msg{};

static TypedTopicSubscriber<pub_robot_led_state> robot_led_state_sub("robot_led_state", 8U);
static pub_robot_led_state robot_led_state{};

void debug1Task(void *argument)
{
    (void)argument;
    TickType_t currentTime = xTaskGetTickCount();
    uint8_t led_div = 0U;

    for(;;)
    {
        imu_data_sub.TryGet(&imu_data);
        vision_pose_sub.TryGet(&vision_pose_msg);
        while (robot_led_state_sub.TryGet(&robot_led_state)) {}

        // 20 ms（50 Hz）双灯带对称同步刷新整车状态灯
        if (++led_div >= 4U) {
            led_div = 0U;
            const uint32_t now_ms = HAL_GetTick();
            if (!ws2812_strip1.isBusy()) {
                renderRobotLed(ws2812_strip1, robot_led_state, now_ms);
                ws2812_strip1.show();
            }
            if (!ws2812_strip2.isBusy()) {
                renderRobotLed(ws2812_strip2, robot_led_state, now_ms);
                ws2812_strip2.show();
            }
        }

        vTaskDelayUntil(&currentTime, 5);
    }

}