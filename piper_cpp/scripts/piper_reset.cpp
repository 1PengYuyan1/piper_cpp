#include "piper_cpp/interface/piper_interface_v2.h"
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

// Piper 机械臂的一次性复位工具。发送带有 `EmergencyStop::Resume`（0x02）的 `0x150` 消息，
// 固件会将其视为“复位机械臂”命令：切断所有关节电源、清除全部已锁存错误码，并重置内部状态标志。
// 对应 `piper_ctrl_reset.py`。
//
// 重要：该操作会立即切断电源。若无物理支撑，机械臂必定会在重力作用下坠落。
// 运行前请托住腕部或将机械臂放稳。
//
// 常见用途：
//   - 机械臂锁存了无法通过 `clearJointError()` 清除的故障。
//   - 机械臂因上一次控制会话遗留了卡死状态（例如 MIT 模式或拖动示教模式仍处于激活状态），
//     需要恢复到干净状态。
//   - 在脚本中模拟一次重新上电，以重置臂控运行状态（主从角色和安装方向等固件存储配置会保留，
//     仅清除运行时状态）。
//
// 复位后需要重新调用 `enableRobot()` 并重新设置运动模式，才能再次下发运动命令。
//
// 用法：
//   piper_reset            # 先请求确认；传入 --force 可跳过提示
//   piper_reset --force    # 立即发送复位命令，不再确认

/// 入口函数：确认后发送软件复位命令。
int main(int argc, char* argv[])
{
    bool force = false;
    for (int i = 1; i < argc; ++i)
    {
        std::string a = argv[i];
        if (a == "--force")
            force = true;
        else
        {
            std::cerr << "usage: piper_reset [--force]\n";
            return 1;
        }
    }

    if (!force)
    {
        std::cout << "WARNING: piper_reset will drop power to ALL joints. The arm will fall.\n"
                     "Make sure the arm is supported, then type 'reset' to continue, anything else to cancel.\n"
                     "> " << std::flush;
        std::string input;
        std::getline(std::cin, input);
        if (input != "reset")
        {
            std::cout << "Cancelled.\n";
            return 0;
        }
    }

    using namespace piper_cpp;
    PiperInterfaceV2 piper("can0");
    if (!piper.connectPort(/*can_init=*/true, /*piper_init=*/false, /*start_threads=*/false))
    {
        std::cerr << "Failed to open CAN port\n";
        return 1;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    if (!piper.resetPiper())
    {
        std::cerr << "Failed to send reset command.\n";
        piper.disconnectPort(std::chrono::milliseconds{200});
        return 1;
    }

    std::cout << "Reset sent. Joints are now unpowered and all error/state flags cleared.\n"
                 "Run `piper_enable` and your motion-mode setup before commanding motion again.\n";

    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    piper.disconnectPort(std::chrono::milliseconds{200});
    return 0;
}
