#include "piper_cpp/can_utils.h"
#include <iostream>

// 一次性 SocketCAN 激活工具。使用标准 `can` 接口命名和 1 Mbit/s 比特率启动所有检测到的
// CAN 端口，该比特率是 Piper 机械臂所要求的。
//
// 适用于刚启动系统、内核已识别 CAN 设备但尚未启用接口的场景。对每个检测到的适配器，
// 效果等同于执行 `ip link set can0 up type can bitrate 1000000`，但会自动获取接口名。
//
// 用法：
//   can_activate

/// 入口函数：自动发现并激活所有 CAN 适配器，比特率为 1 Mbit/s。
int main(int /*argc*/, char* /*argv*/[])
{
    piper_cpp::activate({}, "can", 1000000);
    return 0;
}
