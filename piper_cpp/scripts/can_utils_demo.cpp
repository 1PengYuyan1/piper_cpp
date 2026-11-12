#include "piper_cpp/can_utils.h"
#include <iostream>

// CAN 总线工具演示/多合一工具，封装 `piper_cpp::can_utils` 中的四个辅助函数：
//
//   --find                列出主机上检测到的所有支持 CAN 的 USB 适配器（厂商 ID + 序列号对），
//                         可在启动接口前确认机械臂使用的适配器是否已连接。
//
//   --active              列出当前已启动（UP）且可通信的所有 CAN 接口。
//
//   --activate [timeout]  以 1 Mbit/s 启动所有检测到的 CAN 端口。可选整数 `timeout` 参数会
//                         传给底层辅助函数（单位秒），省略时使用默认值。等同于运行 `can_activate`。
//
//   --get-serial <iface>  输出指定 CAN 接口（例如 `can0`）对应适配器的 USB 序列号，
//                         便于在多机械臂环境中把接口与具体物理适配器对应起来。
//
// 用法示例：
//   can_utils_demo --find
//   can_utils_demo --active
//   can_utils_demo --activate
//   can_utils_demo --activate 5
//   can_utils_demo --get-serial can0
/// 入口函数：分发并执行指定的 CAN 工具命令。
int main(int argc, char* argv[])
{
    if (argc < 2)
    {
        std::cerr << "Usage: " << argv[0] << " {--find|--active|--activate|--get-serial} [timeout/interface]\n";
        return 1;
    }
    std::string cmd = argv[1];
    if (cmd == "--find")
    {
        for (auto& p : piper_cpp::findPorts())
            std::cout << p.first << " " << p.second << "\n";
    }
    else if (cmd == "--active")
    {
        for (auto& iface : piper_cpp::activePorts())
            std::cout << iface << "\n";
    }
    else if (cmd == "--activate")
    {
        int timeout = (argc > 2) ? std::stoi(argv[2]) : 0;
        piper_cpp::activate({}, "can", 1000000, timeout > 0 ? std::optional<int>(timeout) : std::nullopt);
    }
    else if (cmd == "--get-serial")
    {
        if (argc < 3)
        {
            std::cerr << "Need interface name\n";
            return 1;
        }
        auto s = piper_cpp::getCanAdapterSerial(argv[2]);
        if (s)
            std::cout << *s << "\n";
    }
    else
    {
        std::cerr << "Unknown command\n";
        return 1;
    }
    return 0;
}
