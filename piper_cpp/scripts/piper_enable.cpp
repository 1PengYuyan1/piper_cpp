#include "piper_cpp/interface/piper_interface_v2.h"
#include <chrono>
#include <iostream>
#include <string>

// 使能或失能全部六个关节电机及夹爪电机（广播 0x471）。持续轮询 `isEnabled()`，直到各电机的
// 低速反馈反映目标状态，通常需要几百毫秒。
//
// 重要：`--disable` 会切断所有电机的力矩，若无物理支撑，机械臂会在重力作用下坠落。
// 失能前请托住腕部或将机械臂放稳。
//
// 用法：
//   piper_enable               # 使能所有关节 + 夹爪电机
//   piper_enable --disable     # 失能所有关节 + 夹爪电机
//
// 注意：该工具只控制关节 *电机*；夹爪在 0x159 命令帧中还有独立的位置控制使能，
// 完整说明参见 `piper_gripper_sweep`。
/// 入口函数：使能或失能全部机械臂/夹爪电机，并等待反馈状态一致。
int main(int argc, char* argv[])
{
    bool disable = false;
    if (argc > 1 && std::string(argv[1]) == "--disable")
    {
        disable = true;
    }

    // 1) 在 can0 上创建接口：
    piper_cpp::PiperInterfaceV2 piper("can0" /*, judge_flag, auto_init, dh_offset, ... */);

    // 2) 尝试打开端口、启动线程并发送初始化查询：
    if (!piper.connectPort(
            /*can_init=*/true,
            /*piper_init=*/true,
            /*start_threads=*/true
        ))
    {
        std::cerr << "Failed to open CAN port\n";
        return 1;
    }

    if (disable)
    {
        std::cout << "Connected. Disabling robot...\n";
        piper.disableRobot();
        while (piper.isEnabled())
        {
            std::cout << "Waiting for robot to be disabled...\n";
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }
        std::cout << "Robot disabled.\n";
    }
    else
    {
        std::cout << "Connected. Enabling robot...\n";
        piper.enableRobot();
        while (!piper.isEnabled())
        {
            std::cout << "Waiting for robot to be enabled...\n";
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }
        std::cout << "Robot enabled.\n";
    }

    // 4) 清理资源。
    piper.disconnectPort(std::chrono::milliseconds{200});
    std::cout << "Interface closed cleanly" << std::endl;
    return 0;
}
