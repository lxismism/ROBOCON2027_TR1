/**
 * @file host_msgs.hpp
 * @author lxlx (1729649497@qq.com)
 * @brief   每条消息的结构体大小最好是4的倍数
 * @version 0.1
 * @date 2026-11-02
 * 
 * @copyright Copyright (c) 2026
 * 
 */

#pragma once

#include <cstdint>
#include <cstring>
#include <cstddef>

struct VisionPose {
    static constexpr uint8_t id = 0x01;

    float    x;
    float    y;
    float    yaw;
    uint32_t timestamp_ms;
    uint32_t seq;

    static void unpack(const uint8_t *data, VisionPose &out) {
        std::memcpy(&out.x,            &data[0],  4U);
        std::memcpy(&out.y,            &data[4],  4U);
        std::memcpy(&out.yaw,          &data[8],  4U);
        std::memcpy(&out.timestamp_ms, &data[12], 4U);
        std::memcpy(&out.seq,          &data[16], 4U);
    }
};


struct kfs_status {
    enum class Status : uint8_t {
        FullRed = 1,
        FullBlue = 2,
        UpBlueDownRed = 3,
        RightBlueLeftRed = 4,
        RightRedLeftBlue = 5,
        UpRedDownBlue = 6,
        Timeout = 0xDD,
        NoResponse = 0xFF,
    };

    static constexpr uint8_t request_id = 0x04;
    static constexpr uint8_t reply_id = 0x05;
    static constexpr uint8_t reply_len = 1;
};

// ID = 0x06：上位机 -> 下位机，车体坐标系速度指令（20 字节）
struct HostVelCmd {
    static constexpr uint8_t id = 0x06;
    static constexpr uint8_t len = 20U;

    float    vx;       // 车体向右速度，右为正，单位 m/s
    float    vy;       // 车体向前速度，前为正，单位 m/s
    float    wz;       // 绕 Z 轴角速度，逆时针为正，单位 deg/s
    uint32_t stamp_ms; // 上位机毫秒时间戳
    uint32_t seq;      // 递增序号（用于丢包/刷新检测）

    static void unpack(const uint8_t *data, HostVelCmd &out) {
        std::memcpy(&out.vx,       &data[0],  4U);
        std::memcpy(&out.vy,       &data[4],  4U);
        std::memcpy(&out.wz,       &data[8],  4U);
        std::memcpy(&out.stamp_ms, &data[12], 4U);
        std::memcpy(&out.seq,      &data[16], 4U);
    }
};

// ID = 0x07：下位机 -> 上位机，全上位机导航分段测试单字节指令（1 字节）
struct HostNavCmd {
    enum class Cmd : uint8_t {
        EmergencyStop = 0x00, // 急停 / 切回手动：取消上位机导航并连续下发 0.6 s 零速刹车
        SkyBlockArea  = 0x01, // 去天空方块放置区（若在坡道/交换区上先自动倒车下坡再导航）
        GroundArea    = 0x02, // 去大地块存储区（若在坡道/交换区上先自动倒车下坡再导航）
        ExchangeArea  = 0x03, // 去交换区平台（到坡口 -> 精对准 -> 闭环爬坡上平台）
        FiveColorBase = 0x04, // 去五色石基座旁（若在坡道上先下坡；全程倒车、车尾正对五色石停靠）
    };

    static constexpr uint8_t id = 0x07;
    static constexpr uint8_t len = 1U;
};

static_assert(sizeof(VisionPose) == 20U, "VisionPose的结构体大小必须是20字节");
static_assert(offsetof(VisionPose, timestamp_ms) == 12U, "timestamp_ms偏移错");
static_assert(offsetof(VisionPose, seq) == 16U, "seq偏移错");
static_assert(sizeof(HostVelCmd) == HostVelCmd::len, "HostVelCmd的结构体大小必须是20字节");
static_assert(offsetof(HostVelCmd, vx) == 0U, "HostVelCmd::vx偏移错");
static_assert(offsetof(HostVelCmd, vy) == 4U, "HostVelCmd::vy偏移错");
static_assert(offsetof(HostVelCmd, wz) == 8U, "HostVelCmd::wz偏移错");
static_assert(offsetof(HostVelCmd, stamp_ms) == 12U, "HostVelCmd::stamp_ms偏移错");
static_assert(offsetof(HostVelCmd, seq) == 16U, "HostVelCmd::seq偏移错");
