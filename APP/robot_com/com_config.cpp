/**
 * @file com_config.cpp
 * @author lxlx (1729649497@qq.com)
 * @brief 
 * @version 0.1
 * @date 2026-09-20
 * 
 * @copyright Copyright (c) 2026
 * 
 */

#include "com_config.h"
#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"
#include "gpio.h"
#include "usart.h"
#include "fdcan.h"

#include "math_utils.hpp"

#include "memory_map.h"
#include "UartPort.hpp"
#include "WitMotionimu.hpp"
#include "rm_pocket.hpp"

#include "UsbPort.hpp"
#include "usbd_cdc.h"
#include "host_comm.hpp"
#include "host_msgs.hpp"

#include "Canbus.hpp"
#include "MotorBase.hpp"
#include "djiMotor.hpp"
#include "dmMotor.hpp"
#include "vescMotor.hpp"
#include "htdwMoter.hpp"
#include "robstrideMotor.hpp"
#include "claw_task.hpp"
#include "tail_grip.hpp"
#include <cmath>

#include "topics.hpp"
#include "topic_pool.hpp"
#include <array>
#include "chassis_solution.hpp"
#include "tim.h"
#include "ws2812.hpp"

/*-------------------------------------gpio----------------------------------------*/
PhotoGate chassis_photogate1(PHOTOGATE1_GPIO_Port, PHOTOGATE1_Pin);
PhotoGate chassis_photogate2(PHOTOGATE2_GPIO_Port, PHOTOGATE2_Pin);
PhotoGate chassis_photogate3(PHOTOGATE3_GPIO_Port, PHOTOGATE3_Pin);
PhotoGate chassis_photogate4(PHOTOGATE4_GPIO_Port, PHOTOGATE4_Pin);
std::array<PhotoGate*, kWheelNum> chassis_photogates
    {&chassis_photogate1, &chassis_photogate2,
     &chassis_photogate3, &chassis_photogate4};

Ws2812 ws2812_strip1(&htim15, TIM_CHANNEL_1, 57U);
Ws2812 ws2812_strip2(&htim3, TIM_CHANNEL_2, Ws2812::MAX_COUNT);
/*-------------------------------------gpio----------------------------------------*/


/*-------------------------------------fdcan1----------------------------------------*/

osThreadId_t can1Send_TaskHandle;
CanBus fdcan1_bus(hfdcan1);

C620Motor rise_motor(&fdcan1_bus, 0x202, false, 0x200, false, 3591.0f / 187.0f, 20000.0f);
C620Motor rise2_motor(&fdcan1_bus, 0x203, false, 0x200, false, 3591.0f / 187.0f, 20000.0f);

VESCMotor chassis_drivemotor1(&fdcan1_bus, 101, 
    VESCMotor::CAN_PACKET_SET_RPM, VESCMotor::CAN_PACKET_STATUS);
VESCMotor chassis_drivemotor2(&fdcan1_bus, 102,
    VESCMotor::CAN_PACKET_SET_RPM,VESCMotor::CAN_PACKET_STATUS);
VESCMotor chassis_drivemotor3(&fdcan1_bus, 103,
    VESCMotor::CAN_PACKET_SET_RPM, VESCMotor::CAN_PACKET_STATUS);
VESCMotor chassis_drivemotor4(&fdcan1_bus, 104,
    VESCMotor::CAN_PACKET_SET_RPM, VESCMotor::CAN_PACKET_STATUS);



std::array<VESCMotor*, 4> chassis_drivemotors{&chassis_drivemotor1, &chassis_drivemotor2,
                                              &chassis_drivemotor3, &chassis_drivemotor4};

/*-------------------------------------fdcan1----------------------------------------*/



/*-------------------------------------fdcan2----------------------------------------*/
osThreadId_t can2Send_TaskHandle;
CanBus fdcan2_bus(hfdcan2);

EL05Motor tail_grip_motor(&fdcan2_bus, 127U, 0xFDU, 0.0f, 0.0f, 6.0f,
                          tail_grip::open, tail_grip::closed);

C620Motor chassis_dirmotor1(&fdcan2_bus, 0x201, false, 0x200, false, 8.0f);
C620Motor chassis_dirmotor2(&fdcan2_bus, 0x202, false, 0x200, false, 8.0f);
C620Motor chassis_dirmotor3(&fdcan2_bus, 0x203, false, 0x200, false, 8.0f);
C620Motor chassis_dirmotor4(&fdcan2_bus, 0x204, false, 0x200, false, 8.0f);

std::array<C620Motor*, 4> chassis_dirmotors{&chassis_dirmotor1, &chassis_dirmotor2,
                                            &chassis_dirmotor3, &chassis_dirmotor4};

DM4310Motor middle_grip_motor(&fdcan2_bus, 0x06U, 0x06U, DM4310Motor::PosWithSpeed);
                                            

/*-------------------------------------fdcan2----------------------------------------*/



/*-------------------------------------fdcan3----------------------------------------*/



osThreadId_t can3Send_TaskHandle;

CanBus fdcan3_bus(hfdcan3);

C620Motor middle_rise_motor(&fdcan3_bus, 0x201U, false, 0x200, false);
C610Motor middle_rotate_motor(&fdcan3_bus, 0x204U, false, 0x200, false);

// 新版高擎的周期反馈与 MIT 控制均按夹爪任务的 5 ms 周期配置。
static constexpr uint32_t kRotateFeedbackPeriodUs = 5000U;
static constexpr uint8_t kRotateSendDiv = 1U;  // CAN3 task schedules each motor every 5 ms.
HtdwMotor rotate_motor(&fdcan3_bus, 1, 0.0f, 0.0f, 10.0f, -180.0f, 180.0f,
                       kRotateFeedbackPeriodUs, kRotateSendDiv);

EL05Motor grip_motor(&fdcan3_bus, 2, 0xFDU, 0.0f, 0.0f, 6.0f,
                     claw1_limits::kGripMinDeg, claw1_limits::kGripMaxDeg);

HtdwMotor rotate2_motor(&fdcan3_bus, 5, 0.0f, 0.0f, 10.0f,
                        claw2_limits::kRotateMinDeg, claw2_limits::kRotateMaxDeg,
                        kRotateFeedbackPeriodUs, kRotateSendDiv);

EL05Motor grip2_motor(&fdcan3_bus, 7, 0xFDU, 0.0f, 0.0f, 6.0f,
                      claw2_limits::kGripMinDeg, claw2_limits::kGripMaxDeg);
/*-------------------------------------fdcan3----------------------------------------*/

/*-------------------------------------usart2----------------------------------------*/
osThreadId_t uart2Process_TaskHandle;

void onUart2RxCb(const uint8_t *data, size_t len, void *user);

DMA_BUFFER_ATTR static uint8_t uart2_rx_dma[64];
DMA_BUFFER_ATTR static uint8_t uart2_tx_dma[64];


UartPort uart2_port(&huart2, uart2_rx_dma, sizeof(uart2_rx_dma),
                    uart2_tx_dma, sizeof(uart2_tx_dma), onUart2RxCb, nullptr);

osSemaphoreId_t uart2_rx_semaphore = NULL;

WitMotionimu wit_imu{};

static TypedTopicPublisher<pub_imu_data> imu_data_pub("imu_data");
static pub_imu_data imu_data{};
/*-------------------------------------usart2----------------------------------------*/


/*-------------------------------------usart3----------------------------------------*/
osThreadId_t uart3Process_TaskHandle;

void onUart3RxCb(const uint8_t *data, size_t len, void *user);

DMA_BUFFER_ATTR static uint8_t uart3_rx_dma[64];
DMA_BUFFER_ATTR static uint8_t uart3_tx_dma[64];


UartPort uart3_port(&huart3, uart3_rx_dma, sizeof(uart3_rx_dma),
                    uart3_tx_dma, sizeof(uart3_tx_dma), onUart3RxCb, nullptr);

osSemaphoreId_t uart3_rx_semaphore = NULL;

RmPocket rm_pocket{};

static TypedTopicPublisher<pub_rc_data> rc_data_pub("rc_data");
static pub_rc_data rc_data_msg{};

/*-------------------------------------usart3----------------------------------------*/


/*--------------------------------------usb------------------------------------------*/

osThreadId_t usbProcess_TaskHandle;

osSemaphoreId_t usb_semaphore = NULL;

void onUsbCb(void *user);


HostComm host_comm{};
extern "C" USBD_HandleTypeDef hUsbDeviceHS;
VisionPose host_visionPose_data{};
volatile uint32_t host_frame_ok{};//用来看有没有丢包的，如果跟seq相等，就是没丢。
void onVisionPoseMsg(const uint8_t *data, uint8_t len, void *user);

static TypedTopicPublisher<pub_vision_pose> vision_pose_pub("vision_pose");
static pub_vision_pose vision_pose_msg{};

//天空方块的状态
static TypedTopicPublisher<pub_kfs_status> kfs_status_pub("kfs_status");
static void on_usb_kfs_status(const uint8_t *data, uint8_t len, void *){
    if(len != kfs_status::reply_len){
        return;
    }
    (void) kfs_status_pub.Publish(pub_kfs_status{data[0]});
}

// 上位机下发车体速度指令（ID = 0x06）
HostVelCmd host_vel_cmd_data{};
volatile uint32_t host_vel_cmd_frame_ok{}; // 收到有效 0x06 帧计数（对比 seq 可看丢包）
static TypedTopicPublisher<pub_host_vel_cmd> host_vel_cmd_pub("host_vel_cmd");
static void on_usb_host_vel_cmd(const uint8_t *data, uint8_t len, void *){
    if (data == nullptr || len != HostVelCmd::len) {
        return;
    }
    HostVelCmd parsed{};
    HostVelCmd::unpack(data, parsed);
    if (!std::isfinite(parsed.vx) || !std::isfinite(parsed.vy) || !std::isfinite(parsed.wz)) {
        return;
    }
    host_vel_cmd_data = parsed;
    (void)host_vel_cmd_pub.Publish(pub_host_vel_cmd{
        parsed.vx, parsed.vy, parsed.wz, parsed.stamp_ms, parsed.seq, HAL_GetTick()
    });
    host_vel_cmd_frame_ok++;
}

static bool usbConfigured() {
    return hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED &&
           hUsbDeviceHS.pClassData != nullptr;
}

// 通用带载荷帧发送（下位机 -> 上位机）
uint8_t queue_host_frame(uint8_t id, const uint8_t *data, uint8_t len) {
    if (len > 0U && data == nullptr) {
        return 0U;
    }
    uint8_t frame[72]{}; // 8 字节协议头尾校验 + 最大 64 字节载荷
    const size_t size = host_comm.buildFrame(frame, sizeof(frame), id, data, len);
    if (size == 0U) {
        return 0U;
    }

    taskENTER_CRITICAL();
    const bool queued = usbConfigured() &&
                        UsbPort::Instance().WriteAsync(frame, static_cast<uint16_t>(size));
    taskEXIT_CRITICAL();
    return queued ? 1U : 0U;
}

// 通用空帧发送
uint8_t queue_empty_host_frame(uint8_t id) {
    return queue_host_frame(id, nullptr, 0U);
}
/*--------------------------------------usb------------------------------------------*/

void MotorsAllInit(){
    chassis_dirmotor1.deg_with_speed_init(400.0f, 5000.0f, 0.0f, 20000.0f, 20000.0f,
    Derivative_On_Measurement | INCREATEMENT_OF_OUT | OutputFilter, 0.1f,
    15.0f, 0.0f, 0.5f, 2800.0f, 2800.0f,
    Derivative_On_Measurement, 1.0f, 2800.0f, 0.01f);

    chassis_dirmotor2.deg_with_speed_init(400.0f, 5000.0f, 0.0f, 20000.0f, 20000.0f,
    Derivative_On_Measurement | INCREATEMENT_OF_OUT | OutputFilter, 0.1f,
    15.0f, 0.0f, 0.5f, 2800.0f, 2800.0f,
    Derivative_On_Measurement, 1.0f, 2800.0f, 0.01f);

    chassis_dirmotor3.deg_with_speed_init(400.0f, 5000.0f, 0.0f, 20000.0f, 20000.0f,
    Derivative_On_Measurement | INCREATEMENT_OF_OUT | OutputFilter, 0.1f,
    15.0f, 0.0f, 0.5f, 2800.0f, 2800.0f,
    Derivative_On_Measurement, 1.0f, 2800.0f, 0.01f);

    chassis_dirmotor4.deg_with_speed_init(400.0f, 5000.0f, 0.0f, 20000.0f, 20000.0f,
    Derivative_On_Measurement | INCREATEMENT_OF_OUT | OutputFilter, 0.1f,
    15.0f, 0.0f, 0.5f, 2800.0f, 2800.0f,
    Derivative_On_Measurement, 1.0f, 2800.0f, 0.01f);

    rise_motor.deg_init(400.0f, 5000.0f, 0.0f, 20000.0f, 20000.0f,
    Derivative_On_Measurement | INCREATEMENT_OF_OUT | OutputFilter, 0.1f,
    20.0f, 0.0f, 0.0f, 6000.0f, 6000.0f,
    Derivative_On_Measurement, 1.0f, 0.01f);

    rise2_motor.deg_init(400.0f, 5000.0f, 0.0f, 20000.0f, 20000.0f,
    Derivative_On_Measurement | INCREATEMENT_OF_OUT | OutputFilter, 0.1f,
    20.0f, 0.0f, 0.0f, 6000.0f, 6000.0f,
    Derivative_On_Measurement, 1.0f, 0.01f);

    middle_rise_motor.deg_init(400.0f, 5000.0f, 0.0f, 20000.0f, 20000.0f,
        Derivative_On_Measurement | INCREATEMENT_OF_OUT | OutputFilter, 0.1f,
        20.0f, 0.0f, 0.0f, 6000.0f, 6000.0f,
        Derivative_On_Measurement, 1.0f, 0.01f);

    middle_rotate_motor.deg_init(16.0f, 5.0f, 0.0f, 10000.0f, 10000.0f,
        Derivative_On_Measurement | INCREATEMENT_OF_OUT, 0.1f,
        5.0f, 0.0f, 0.0f, 5000.0f, 5000.0f,
        NONE, 0.001f, 0.005f);

}

uint8_t comServiceInit(){

    MotorsAllInit();

    canFilterInit(&hfdcan1, FDCAN_EXTENDED_ID, 0, 0, FDCAN_FILTER_TO_RXFIFO0, 0);
    canFilterInit(&hfdcan1, FDCAN_STANDARD_ID, 0, 0, FDCAN_FILTER_TO_RXFIFO1, 1);
    bspCanInit(&hfdcan1);

    canFilterInit(&hfdcan2, FDCAN_STANDARD_ID, 0, 0, FDCAN_FILTER_TO_RXFIFO0, 0);
    canFilterInit(&hfdcan2, FDCAN_EXTENDED_ID, 0, 0, FDCAN_FILTER_TO_RXFIFO1, 0);
    bspCanInit(&hfdcan2);

    canFilterInit(&hfdcan3, FDCAN_EXTENDED_ID, 0, 0, FDCAN_FILTER_TO_RXFIFO0, 0);
    canFilterInit(&hfdcan3, FDCAN_STANDARD_ID, 0, 0, FDCAN_FILTER_TO_RXFIFO1, 1);
    bspCanInit(&hfdcan3);

    fdcan1_bus.init();
    fdcan2_bus.init();
    fdcan3_bus.init();

    fdcan1_bus.registerDevice(&chassis_drivemotor1);
    fdcan1_bus.registerDevice(&chassis_drivemotor2);
    fdcan1_bus.registerDevice(&chassis_drivemotor3);
    fdcan1_bus.registerDevice(&chassis_drivemotor4);
    fdcan1_bus.registerDevice(&rise_motor);
    fdcan1_bus.registerDevice(&rise2_motor);

    fdcan2_bus.registerDevice(&chassis_dirmotor1);
    fdcan2_bus.registerDevice(&chassis_dirmotor2);
    fdcan2_bus.registerDevice(&chassis_dirmotor3);
    fdcan2_bus.registerDevice(&chassis_dirmotor4); 
    fdcan2_bus.registerDevice(&middle_grip_motor);
    fdcan2_bus.registerDevice(&tail_grip_motor);
    
    fdcan3_bus.registerDevice(&middle_rise_motor);
    fdcan3_bus.registerDevice(&middle_rotate_motor);
    fdcan3_bus.registerDevice(&rotate_motor);
    fdcan3_bus.registerDevice(&grip_motor);
    fdcan3_bus.registerDevice(&grip2_motor);
    fdcan3_bus.registerDevice(&rotate2_motor);

    uart2_rx_semaphore = osSemaphoreNew(1, 0, NULL);
    uart2_port.startRxDmaIdle();

    uart3_rx_semaphore = osSemaphoreNew(1, 0, NULL);
    uart3_port.startRxDmaIdle();

    usb_semaphore = osSemaphoreNew(1, 0, NULL);
    UsbPort::Instance().init(onUsbCb, nullptr);

    host_comm.init();
    if(!host_comm.registerMessage(VisionPose::id, sizeof(VisionPose), onVisionPoseMsg, nullptr)){
        Error_Handler();
    };
    if (!host_comm.registerMessage(kfs_status::reply_id,
                               kfs_status::reply_len,
                               on_usb_kfs_status, nullptr)) {
    Error_Handler();
    }
    if (!host_comm.registerMessage(HostVelCmd::id,
                                   HostVelCmd::len,
                                   on_usb_host_vel_cmd, nullptr)) {
        Error_Handler();
    }

    ws2812_strip1.init();
    ws2812_strip2.init();
    return 0;
}



/*-------------------------------------usart2----------------------------------------*/
void onUart2RxCb(const uint8_t *data, size_t len, void *user){
    (void)user;
    if(data != nullptr && len > 0 && uart2_rx_semaphore != nullptr){
        osSemaphoreRelease(uart2_rx_semaphore);
    }
}

void uart2RxProcessTask(void *argument){

    (void)argument;
    for(;;){
        osSemaphoreAcquire(uart2_rx_semaphore, osWaitForever);
        
        UartPort::Packet packet{};
        while(uart2_port.Read(packet)){
            for(uint8_t i = 0; i < packet.len; ++i){
                uint8_t frame_type = wit_imu.processByte(packet.data[i]);
                if(frame_type == 0x53){
                    imu_data = wit_imu.getImuData();
                    imu_data_pub.Publish(imu_data);
                }
            }
        }
    }
}
 
/*-------------------------------------usart2----------------------------------------*/

/*-------------------------------------usart3----------------------------------------*/
void onUart3RxCb(const uint8_t *data, size_t len, void *user){
    (void)user;
    if(data != nullptr && len > 0 && uart3_rx_semaphore != nullptr){
        osSemaphoreRelease(uart3_rx_semaphore);
    }
}

void uart3RxProcessTask(void *argument){

    (void)argument;
    for(;;){
        osSemaphoreAcquire(uart3_rx_semaphore, 50);
        
        UartPort::Packet packet{};
        while(uart3_port.Read(packet)){
            for(uint8_t i = 0; i < packet.len; ++i){
                if(rm_pocket.processByte(packet.data[i])){

                    const auto &rc_data = rm_pocket.getRCState();
                    rc_data_msg.joyRHori = rc_data.joyRHori;
                    rc_data_msg.joyRVert = rc_data.joyRVert;
                    rc_data_msg.joyLVert = rc_data.joyLVert;
                    rc_data_msg.joyLHori = rc_data.joyLHori;

                    rc_data_msg.swA = rc_data.swA;
                    rc_data_msg.swB = rc_data.swB;
                    rc_data_msg.swC = rc_data.swC;
                    rc_data_msg.swD = rc_data.swD;
                    rc_data_msg.last_swE = rc_data_msg.swE;
                    rc_data_msg.swE = rc_data.swE;
                    rc_data_msg.pot = rc_data.pot;
                    rc_data_msg.online = true;

                    rc_data_pub.Publish(rc_data_msg);

                }
            }
        }
        if(rm_pocket.isOffline()){
            rc_data_msg.joyRHori = 992U;
            rc_data_msg.joyRVert = 992U;
            rc_data_msg.joyLVert = 992U;
            rc_data_msg.joyLHori = 992U;

            rc_data_msg.swA = RC_2_Pos_SW_State_t::UP;
            rc_data_msg.swB = RC_3_Pos_SW_State_t::UP;
            rc_data_msg.swC = RC_3_Pos_SW_State_t::UP;
            rc_data_msg.swD = RC_2_Pos_SW_State_t::UP;
            rc_data_msg.swE = RC_BTN_SW_State_t::RELEASED;
            rc_data_msg.pot = 992U;
            rc_data_msg.online = false;

            rc_data_pub.Publish(rc_data_msg);
        }
    }
}

/*-------------------------------------usart3----------------------------------------*/


/*--------------------------------------usb------------------------------------------*/

void onUsbCb(void *user){
    (void)user;
    if(usb_semaphore != nullptr){
        osSemaphoreRelease(usb_semaphore);
    }
}

void usbProcessTask(void *argument){

    (void)argument;

    for(;;){
        osSemaphoreAcquire(usb_semaphore, osWaitForever);
        UsbPort::Packet packet{};
        while(UsbPort::Instance().Read(packet)){
            host_comm.processBuffer(packet.data, packet.len);
        }
        taskENTER_CRITICAL();
        const auto *cdc = static_cast<const USBD_CDC_HandleTypeDef *>(hUsbDeviceHS.pClassData);
        if(usbConfigured() && cdc->TxState == 0U){
            UsbPort::Instance().PumpTx();
        }
        taskEXIT_CRITICAL();
    }
}

void onVisionPoseMsg(const uint8_t *data, uint8_t len, void *user){
    if(data == nullptr || len != sizeof(VisionPose)) return;
    VisionPose::unpack(data, host_visionPose_data);
    vision_pose_msg.x = host_visionPose_data.x;
    vision_pose_msg.y = host_visionPose_data.y;
    vision_pose_msg.yaw_deg = host_visionPose_data.yaw;
    vision_pose_msg.timestamp_ms = host_visionPose_data.timestamp_ms;
    vision_pose_pub.Publish(vision_pose_msg);
    host_frame_ok++;
}

/*--------------------------------------usb------------------------------------------*/


/*-------------------------------------fdcan1----------------------------------------*/

static void sendDjiPair(CanBus &bus, const uint32_t (&ids)[2], const int16_t (&commands)[2]) {
    CanBus::ClassicPack pack{};
    pack.type = CanBus::Type::STANDARD;
    pack.dlc = FDCAN_DLC_BYTES_8;
    pack.id = 0x200;
    packDJIMotorCanMsg(pack.id, ids, commands, 2U, pack.data);
    bus.addCanMsg(pack);
}

void can1SendTask(void *argument){
    TickType_t current = xTaskGetTickCount();
    const uint32_t rise_ids[2] = {rise_motor.getID(), rise2_motor.getID()};
    bool send_dji = true;

    for(;;){        

        {
            chassis_drivemotor1.computeOutput();
            CanBus::ClassicPack pack = {};  
            pack.id = (chassis_drivemotor1.getCommandID() << 8) |
                (chassis_drivemotor1.getID() & 0xFFU);      
            pack.dlc = FDCAN_DLC_BYTES_4;
            pack.type = CanBus::Type::EXTENDED;

            if(chassis_drivemotor1.buildTx(pack.data)){
                fdcan1_bus.addCanMsg(pack);
            }
        }
        // vTaskDelayUntil(&current, 1);

        {
            chassis_drivemotor2.computeOutput();
            CanBus::ClassicPack pack = {};  
            pack.id = (chassis_drivemotor2.getCommandID() << 8) |
                (chassis_drivemotor2.getID() & 0xFFU);      
            pack.dlc = FDCAN_DLC_BYTES_4;
            pack.type = CanBus::Type::EXTENDED;

            if(chassis_drivemotor2.buildTx(pack.data)){
                fdcan1_bus.addCanMsg(pack);
            }
        }
        // vTaskDelayUntil(&current, 1);

        {
            chassis_drivemotor3.computeOutput();
            CanBus::ClassicPack pack = {};  
            pack.id = (chassis_drivemotor3.getCommandID() << 8) |
                (chassis_drivemotor3.getID() & 0xFFU);      
            pack.dlc = FDCAN_DLC_BYTES_4;
            pack.type = CanBus::Type::EXTENDED;

            if(chassis_drivemotor3.buildTx(pack.data)){
                fdcan1_bus.addCanMsg(pack);
            }
        }
        // vTaskDelayUntil(&current, 1);

        {
            chassis_drivemotor4.computeOutput();
            CanBus::ClassicPack pack = {};  
            pack.id = (chassis_drivemotor4.getCommandID() << 8) |
                (chassis_drivemotor4.getID() & 0xFFU);      
            pack.dlc = FDCAN_DLC_BYTES_4;
            pack.type = CanBus::Type::EXTENDED;

            if(chassis_drivemotor4.buildTx(pack.data)){
                fdcan1_bus.addCanMsg(pack);
            }
        }

        rise_motor.computeOutput();
        rise2_motor.computeOutput();
        if (send_dji) {
            const int16_t commands[2] = {
                static_cast<int16_t>(rise_motor.cmdTrans()),
                static_cast<int16_t>(rise2_motor.cmdTrans())
            };
            sendDjiPair(fdcan1_bus, rise_ids, commands);
        }
        send_dji = !send_dji;

        vTaskDelayUntil(&current, 1);
    }
}
/*-------------------------------------fdcan1----------------------------------------*/


/*-------------------------------------fdcan2----------------------------------------*/

static void sendTailGrip() {
    const auto target = getTailGripCommand();
    static tail_grip::Contact contact{};
    taskENTER_CRITICAL();
    const uint32_t rx_ms = tail_grip_motor.getLastRxTick();
    const bool ready = rx_ms != 0U && !tail_grip_motor.isOffline() &&
                       tail_grip_motor.isEnabled() && tail_grip_motor.getFaultState() == 0U;
    const float deg = tail_grip_motor.getSumDeg();
    const float speed = tail_grip_motor.getDegSpeed();
    const float torque = tail_grip_motor.getTorque();
    taskEXIT_CRITICAL();

    const bool active = target.grip_active && HAL_GetTick() - target.rc_ms < TailGripCmd::timeout_ms &&
                        ready && std::isfinite(target.grip_deg) && std::isfinite(deg) &&
                        std::isfinite(speed) && std::isfinite(torque);
    if (active) contact.update(target, deg, speed, torque, rx_ms);
    else contact.stop();

    if (active && contact.state == GripHoldState::TRACKING) {
        tail_grip_motor.setMIT(tail_grip::limit(target.grip_deg), tail_grip::kp, tail_grip::kd);
    } else {
        const float hold = active && contact.state == GripHoldState::HOLDING ? tail_grip::hold_torque_nm : 0.0f;
        tail_grip_motor.setMIT(0.0f, 0.0f, 0.0f, hold);
    }
    tail_grip::published.store(contact.state, std::memory_order_relaxed);

    CanBus::ClassicPack pack{};
    if (!tail_grip_motor.buildTx(pack.data)) return;
    pack.id = tail_grip_motor.getTxID();
    pack.type = CanBus::Type::EXTENDED;
    pack.dlc = FDCAN_DLC_BYTES_8;
    fdcan2_bus.addCanMsg(pack);
}

void can2SendTask(void *argument){
    uint8_t phase = 0;
    TickType_t current = xTaskGetTickCount();

    for(;;){     
        
        chassis_dirmotor1.computeOutput();
        chassis_dirmotor2.computeOutput();
        chassis_dirmotor3.computeOutput();
        chassis_dirmotor4.computeOutput();

        uint8_t data[8] = {0};
        CanBus::ClassicPack pack = {};

        uint32_t motor_ids[4] = {0x201, 0x202, 0x203 ,0x204};
        int16_t commands[4] = {
            static_cast<int16_t>(chassis_dirmotor1.cmdTrans()),
            static_cast<int16_t>(chassis_dirmotor2.cmdTrans()),
            static_cast<int16_t>(chassis_dirmotor3.cmdTrans()),
            static_cast<int16_t>(chassis_dirmotor4.cmdTrans())
        };

        packDJIMotorCanMsg(0x200, motor_ids, commands, 4U, data);

        pack.id = 0x200;
        pack.type = CanBus::Type::STANDARD;
        pack.dlc = FDCAN_DLC_BYTES_8;
        for(uint8_t i = 0; i < 8; ++i) pack.data[i] = data[i];
        fdcan2_bus.addCanMsg(pack);

        // 10 ms cycle: steering 1 kHz, middle gripper 500 Hz, tail 200 Hz.
        if (phase % 5U == 0U) sendTailGrip();
        if (phase % 2U == 1U) {
            const ClawUnitCmd middle = getMiddleClawCommand();
            CanBus::ClassicPack middle_pack{};
            middle_pack.id = middle_grip_motor.getTxID();
            middle_pack.type = CanBus::Type::STANDARD;
            middle_pack.dlc = FDCAN_DLC_BYTES_8;

            taskENTER_CRITICAL();
            const float grip_target = middle.grip_active && middle_grip_motor.isEnabled() &&
                                    !middle_grip_motor.isOffline()
                                        ? middle.grip_deg : middle_grip_motor.getSumDeg();
            middle_grip_motor.setDegWithSpeed(grip_target, middle_claw_limits::kGripSpeedDegS);
            const bool send_grip = middle_grip_motor.buildTx(middle_pack.data);
            taskEXIT_CRITICAL();
            if (send_grip) {
                fdcan2_bus.addCanMsg(middle_pack);
            }
        }

        if (++phase == 10U) phase = 0;

        vTaskDelayUntil(&current, 1);
    }
}
/*-------------------------------------fdcan2----------------------------------------*/


/*-------------------------------------fdcan3----------------------------------------*/

void can3SendTask(void *argument){
    TickType_t current = xTaskGetTickCount();
    // Send DJI every 2 ms independently of the 5 ms extended motor schedule.
    bool send_dji = true;
    CanDevice *const slots[] = {&grip_motor, &rotate_motor, nullptr, &grip2_motor, &rotate2_motor};
    uint8_t phase = 0;
    const uint32_t motor_ids[2] = {middle_rise_motor.getID(), middle_rotate_motor.getID()};

    for(;;){
        {
            const ClawUnitCmd middle = getMiddleClawCommand();
            int16_t commands[2]{};
            if (middle.rise_active && middle_rise_motor.getLastRxTick() != 0U) {
                middle_rise_motor.setDeg(middle.rise_deg);
                middle_rise_motor.computeOutput();
                commands[0] = static_cast<int16_t>(middle_rise_motor.cmdTrans());
            }
            if (middle.rotate_active && middle_rotate_motor.getLastRxTick() != 0U) {
                middle_rotate_motor.setDeg(middle.rotate_deg);
                middle_rotate_motor.computeOutput();
                commands[1] = static_cast<int16_t>(middle_rotate_motor.cmdTrans());
            }

            if (send_dji) {
                sendDjiPair(fdcan3_bus, motor_ids, commands);
            }
            send_dji = !send_dji;
        }

        if (auto *motor = slots[phase]) {
            CanBus::ClassicPack pack{};
            pack.dlc  = FDCAN_DLC_BYTES_8;
            pack.type = CanBus::Type::EXTENDED;
            if (motor->buildTx(pack.data)) {
                pack.id = motor->getTxID();
                fdcan3_bus.addCanMsg(pack);
            }
        }

        if (++phase == 5U) phase = 0;
        vTaskDelayUntil(&current, 1);
        
    }

}

/*-------------------------------------fdcan3----------------------------------------*/


