#pragma once

#include "com_config.h"
#include "host_msgs.hpp"
#include <cstdint>

namespace host_nav {

// 下位机 -> 上位机发送 0x07 导航单字节指令，入队成功返回 true
inline bool sendCmd(HostNavCmd::Cmd cmd) {
    const uint8_t raw = static_cast<uint8_t>(cmd);
    return queue_host_frame(HostNavCmd::id, &raw, HostNavCmd::len) != 0U;
}

// 下位机 -> 上位机发送 0x07 急停 / 切回手动指令
inline bool emergencyStop() {
    return sendCmd(HostNavCmd::Cmd::EmergencyStop);
}

} // namespace host_nav

