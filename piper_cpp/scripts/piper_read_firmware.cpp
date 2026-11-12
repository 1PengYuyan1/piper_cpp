#include "piper_cpp/interface/piper_interface_v2.h"
#include <cctype>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

// 对应 `piper_read_firmware.py` / `piper_read_version.py`：连接机械臂，短暂等待固件信息字节
// 流式到达，然后输出解析后的版本标签。

/// 入口函数：查询并等待机械臂固件版本，然后打印结果。
int main(int argc, char* argv[])
{
    int wait_ms = 1000;
    bool show_raw = false;
    std::string can_name = "can0";

    for (int i = 1; i < argc; ++i)
    {
        std::string a = argv[i];
        if (a == "--wait-ms" && i + 1 < argc)
            wait_ms = std::atoi(argv[++i]);
        else if (a == "--can" && i + 1 < argc)
            can_name = argv[++i];
        else if (a == "--raw")
            show_raw = true;
        else
        {
            std::cerr << "usage: piper_read_firmware [--can NAME] [--wait-ms N] [--raw]\n";
            return 1;
        }
    }

    using namespace piper_cpp;
    PiperInterfaceV2 piper(can_name);
    if (!piper.connectPort(/*can_init=*/true, /*piper_init=*/true, /*start_threads=*/true))
    {
        std::cerr << "Failed to open CAN port " << can_name << "\n";
        return 1;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(wait_ms));

    auto version = piper.getFirmwareVersion();
    if (version)
    {
        std::cout << "Arm firmware version: " << *version << "\n";
    }
    else
    {
        std::cout << "Firmware version not received yet -- try increasing --wait-ms.\n";
    }

    if (show_raw)
    {
        const auto data = piper.getFirmwareData();
        std::cout << "Raw firmware-info buffer (" << data.size() << " bytes): ";
        for (uint8_t b : data)
            std::cout << (std::isprint(b) ? char(b) : '.');
        std::cout << "\n";
    }

    piper.disconnectPort(std::chrono::milliseconds{200});
    return version.has_value() ? 0 : 2;
}
