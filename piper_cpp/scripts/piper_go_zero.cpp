#include "piper_cpp/interface/piper_interface_v2.h"
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

// 对应 `piper_ctrl_go_zero.py`：使用 MoveJ 将六个关节驱动到零位，并将夹爪驱动到闭合位置。
// 在循环中持续发送目标，直到被停止（Ctrl-C）或达到指定运行时长。
//
// 可安全响应 SIGINT 退出：停止命令流并断开连接，但不使能/失能关节。
//
// 参数：
//   --speed <0..100>   速度上限百分比（默认 30）
//   --duration-s <N>   总运行时长，单位秒（默认 10；传 0 表示永久运行）

static std::atomic<bool> g_stop_requested{false};

/// 记录 SIGINT/SIGTERM 信号，使命令流能够干净地停止。
static void on_signal(int) { g_stop_requested.store(true); }

/// 入口函数：驱动全部关节和夹爪返回零位。
int main(int argc, char* argv[])
{
    int speed_pct = 30;
    int duration_s = 10;

    for (int i = 1; i < argc; ++i)
    {
        std::string a = argv[i];
        if (a == "--speed" && i + 1 < argc)
            speed_pct = std::atoi(argv[++i]);
        else if (a == "--duration-s" && i + 1 < argc)
            duration_s = std::atoi(argv[++i]);
        else
        {
            std::cerr << "usage: piper_go_zero [--speed 0..100] [--duration-s N]\n";
            return 1;
        }
    }
    if (speed_pct < 0)
        speed_pct = 0;
    if (speed_pct > 100)
        speed_pct = 100;

    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);

    using namespace piper_cpp;
    PiperInterfaceV2 piper("can0");
    if (!piper.connectPort(/*can_init=*/true, /*piper_init=*/true, /*start_threads=*/true))
    {
        std::cerr << "Failed to open CAN port\n";
        return 1;
    }
    std::cout << "Connected. Enabling joints...\n";
    piper.enableRobot();
    while (!piper.isEnabled())
    {
        if (g_stop_requested.load())
        {
            piper.disconnectPort(std::chrono::milliseconds{200});
            return 0;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    piper.sendMotionCtrl2(
        CtrlMode::CanCmd, MoveMode::MoveJ, static_cast<uint8_t>(speed_pct), MitMode::PositionVelocity
    );
    std::cout << "Driving all joints + gripper to zero at " << speed_pct << "%.\n";

    const auto t_start = std::chrono::steady_clock::now();
    const auto loop_dt = std::chrono::milliseconds(20); // 50 Hz

    while (true)
    {
        if (g_stop_requested.load())
        {
            std::cout << "\nStop requested, exiting...\n";
            break;
        }
        if (duration_s > 0 && std::chrono::steady_clock::now() - t_start >= std::chrono::seconds(duration_s))
            break;

        piper.controlJoints(0, 0, 0, 0, 0, 0);
        piper.controlGripper(0, 1000, GripperStatusCode::Enable);

        auto js = piper.getArmJointStates();
        if (js.is_valid)
        {
            std::cout << "actual=[" << js.value.joint_1 << ", " << js.value.joint_2 << ", " << js.value.joint_3 << ", "
                      << js.value.joint_4 << ", " << js.value.joint_5 << ", " << js.value.joint_6 << "] mdeg\r"
                      << std::flush;
        }
        std::this_thread::sleep_for(loop_dt);
    }
    std::cout << "\n";

    // 断开连接前向夹爪发送若干 Disable 帧（与夹爪往复演示的退出流程一致，
    // 可避免夹爪固件锁存故障）。
    for (int i = 0; i < 5; ++i)
    {
        piper.controlGripper(0, 0, GripperStatusCode::Disable);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    piper.disconnectPort(std::chrono::milliseconds{200});
    std::cout << "Done. Joints left enabled and holding zero pose.\n";
    return 0;
}
