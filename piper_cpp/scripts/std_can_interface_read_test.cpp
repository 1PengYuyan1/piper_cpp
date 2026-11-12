#include "piper_cpp/std_can_interface.h"
#include <chrono>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <thread>

// 最底层的读取冒烟测试。不使用任何 Piper 协议解码，仅通过 `StdCanInterface` 打开 `can0`
// 并以十六进制输出每个原始 CAN 帧。效果类似 `candump can0`，但经过 SDK 其余部分所用的
// 同一个 SocketCAN 封装，因此适合确认该封装在目标系统上工作正常。
//
// 如果怀疑 SocketCAN 封装异常（例如 candump 能看到帧但程序收不到），可使用本工具。
// 协议级诊断请使用 `piper_parser_v2_read_test`；完整 SDK 请使用 `piper_interface_v2_read_test`。
//
// 用法：
//   piper_cpp_std_can_interface_read
//
// 可按 Ctrl+C 干净退出。无需参数。机械臂（或其他 CAN 流量源）必须位于 `can0`。

using namespace piper_cpp;

bool stop = false; ///< 由信号处理函数置位，用于结束接收循环。

/// 请求干净地退出阻塞接收循环。
void signalHandler(int) { stop = true; }

/// 以十六进制字节和时间戳格式打印一个原始 SocketCAN 帧。
void exampleReceiveCallback(const struct can_frame& frame, double timestamp)
{
    std::cout << "[Callback] Received CAN frame:" << " ID=0x" << std::hex << frame.can_id << " DLC=" << std::dec
              << (int)frame.can_dlc << " Data=";
    for (int i = 0; i < frame.can_dlc; ++i)
    {
        std::printf("%02X ", frame.data[i]);
    }
    std::cout << std::fixed << std::setprecision(6) << " Timestamp=" << timestamp << "s";
    std::cout << std::endl;
}

/// 入口函数：打开 `can0` 并持续输出所有原始帧，直到被中断。
int main(int argc, char* argv[])
{
    std::signal(SIGINT, signalHandler); // 处理 Ctrl+C。

    std::cout << "Initializing CAN interface..." << std::endl;

    try
    {
        std::cout << "Available CAN ports:" << std::endl;
        for (const auto& port : StdCanInterface::getCanPorts())
        {
            std::cout << " - " << port << std::endl;
            std::cout << StdCanInterface::getCanPortInfo(port) << std::endl;
        }

        StdCanInterface can("can0", 1000000, true, true, exampleReceiveCallback);
        std::cout << "CAN initialized on: can0" << std::endl;

        std::cout << "Listening for CAN messages (Ctrl+C to exit)..." << std::endl;
        while (!stop)
        {
            can.readCanMessage();
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }

        std::cout << "\nShutting down CAN..." << std::endl;
        can.close();
    }
    catch (const std::exception& e)
    {
        std::cerr << "[ERROR] " << e.what() << std::endl;
        return 1;
    }

    std::cout << "Exited cleanly.\n";
    return 0;
}
