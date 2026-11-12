#include "piper_cpp/interface/piper_interface_v2.h"
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

// 对应官方 Python `piper_ctrl_joint.py` 演示。
//
// 流程：
//   1. 连接并启动接收线程。
//   2. 使能关节电机。
//   3. 将机械臂切换到 CAN 命令模式，并以指定速度上限使用 MoveJ。
//   4. 按固定周期让六个关节在两个位姿（零位和一个小偏移位姿）之间往复，以 50 Hz 发送关节控制帧。
//
// 循环结束后机械臂会保持在最后下发的位姿，退出时不会失能关节（失能会导致机械臂下坠）。
// 脚本会干净地捕获 SIGINT，避免固件停留在只收到半条命令帧的状态。
//
// 参数：
//   --speed <0..100>  速度上限百分比（默认 30）
//   --offset-rad <r>  备用位姿下各关节的偏移量（默认 0.1 rad，约 5.7 度）
//   --period-ms <N>   往复半个周期的时长，单位 ms（默认 3000）
//   --duration-s <N>  总运行时长，单位秒（默认永久运行）

static std::atomic<bool> g_stop_requested{false};

/// 记录 SIGINT/SIGTERM 信号，使控制循环能够干净地停止。
static void on_signal(int) { g_stop_requested.store(true); }

/// 将弧度转换为协议使用的 0.001° 单位。
static int32_t radToMilliDeg(double rad)
{
    constexpr double k = 1000.0 * 180.0 / M_PI;
    return static_cast<int32_t>(std::lround(rad * k));
}

/// 入口函数：使能机械臂，并驱动全部关节在两个位姿之间往复运动。
int main(int argc, char* argv[])
{
    int speed_pct = 30;
    double offset_rad = 0.1;
    int period_ms = 3000;
    int duration_s = 0;

    for (int i = 1; i < argc; ++i)
    {
        std::string a = argv[i];
        if (a == "--speed" && i + 1 < argc)
            speed_pct = std::atoi(argv[++i]);
        else if (a == "--offset-rad" && i + 1 < argc)
            offset_rad = std::atof(argv[++i]);
        else if (a == "--period-ms" && i + 1 < argc)
            period_ms = std::atoi(argv[++i]);
        else if (a == "--duration-s" && i + 1 < argc)
            duration_s = std::atoi(argv[++i]);
        else
        {
            std::cerr << "usage: piper_joint_ctrl_demo [--speed 0..100] [--offset-rad R] "
                         "[--period-ms N] [--duration-s N]\n";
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
    std::cout << "Connected.\n";

    std::cout << "Enabling joint motors...\n";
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
    std::cout << "Joint motors enabled.\n";

    piper.sendMotionCtrl2(
        CtrlMode::CanCmd, MoveMode::MoveJ, static_cast<uint8_t>(speed_pct), MitMode::PositionVelocity
    );
    std::cout << "Motion mode: CanCmd / MoveJ / " << speed_pct << "%.\n";

    // 两位姿往复：零位（全部为 0）以及每个关节都带有小偏移的位姿。
    const int32_t home_md = 0;
    const int32_t off_md = radToMilliDeg(offset_rad);
    std::cout << "Sweeping home <-> [" << offset_rad << " rad on each joint] (= " << off_md
              << " millideg) every " << period_ms << " ms.\n";

    const auto t_start = std::chrono::steady_clock::now();
    const auto period = std::chrono::milliseconds(period_ms);
    const auto loop_dt = std::chrono::milliseconds(20); // 50 Hz

    while (true)
    {
        if (g_stop_requested.load())
        {
            std::cout << "\nStop requested, exiting cleanly...\n";
            break;
        }
        auto now = std::chrono::steady_clock::now();
        if (duration_s > 0 && now - t_start >= std::chrono::seconds(duration_s))
            break;

        auto phase = ((now - t_start) / period) % 2;
        int32_t target = (phase == 0) ? home_md : off_md;

        // 反转关节 3 的符号，使肘部沿“自然”方向运动；与 Python 演示中
        // [0.2, 0.2, -0.2, 0.3, -0.2, 0.5] 的符号模式保持一致。
        piper.controlJoints(target, target, -target, target, -target, target);

        auto js = piper.getArmJointStates();
        if (js.is_valid)
        {
            std::cout << std::fixed << std::setprecision(0) << "target=" << target << " md"
                      << " | actual=[" << js.value.joint_1 << ", " << js.value.joint_2 << ", " << js.value.joint_3
                      << ", " << js.value.joint_4 << ", " << js.value.joint_5 << ", " << js.value.joint_6 << "] md\n";
        }

        std::this_thread::sleep_for(loop_dt);
    }

    // 退出时不要失能关节，否则机械臂会下坠。机械臂固件会抗重力保持最后下发的位姿；
    // 这里只需停止命令流并断开连接。
    piper.disconnectPort(std::chrono::milliseconds{200});
    std::cout << "Done. Joints left enabled and holding pose.\n";
    return 0;
}
