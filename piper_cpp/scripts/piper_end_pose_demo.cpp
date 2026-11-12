#include "piper_cpp/interface/piper_interface_v2.h"
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

// 对应 `piper_ctrl_end_pose.py`：使用 MoveP 在两个笛卡尔位姿之间循环移动末端
// （默认沿 Z 轴在较低位姿和较高位姿之间切换）。需配合 `setMoveMode(MoveP)` 调用，
// 机械臂会使用笛卡尔插补器。
//
// 可安全响应 SIGINT 退出：停止时让机械臂保持在最后下发的位姿，不使能/失能关节
// （失能会导致机械臂下坠）。如需完全释放关节，请在退出后运行 `piper_enable --disable`。
//
// 参数：
//   --speed <0..100>   速度上限百分比（默认 50）
//   --period-ms <N>    笛卡尔往返半个周期的时长，单位 ms（默认 2000）
//   --duration-s <N>   总运行时长，单位秒（默认永久运行）

static std::atomic<bool> g_stop_requested{false};

/// 记录 SIGINT/SIGTERM 信号，使主循环能在帧边界安全停止。
static void on_signal(int) { g_stop_requested.store(true); }

/// 入口函数：使能机械臂，并在两个笛卡尔位姿目标之间往复运动。
int main(int argc, char* argv[])
{
    int speed_pct = 50;
    int period_ms = 2000;
    int duration_s = 0;

    for (int i = 1; i < argc; ++i)
    {
        std::string a = argv[i];
        if (a == "--speed" && i + 1 < argc)
            speed_pct = std::atoi(argv[++i]);
        else if (a == "--period-ms" && i + 1 < argc)
            period_ms = std::atoi(argv[++i]);
        else if (a == "--duration-s" && i + 1 < argc)
            duration_s = std::atoi(argv[++i]);
        else
        {
            std::cerr << "usage: piper_end_pose_demo [--speed 0..100] [--period-ms N] [--duration-s N]\n";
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
    std::cout << "Joints enabled. Switching to MoveP at " << speed_pct << "%.\n";
    piper.sendMotionCtrl2(CtrlMode::CanCmd, MoveMode::MoveP, static_cast<uint8_t>(speed_pct), MitMode::PositionVelocity);

    // 两个笛卡尔目标。X/Y/Z 单位为 0.001 mm，RX/RY/RZ 单位为 0.001 度。
    // 默认值与 piper_ctrl_end_pose.py 一致：保持 XY/RY 不变，Z 在 215 mm 和 260 mm 之间变化。
    const int32_t pose_low[6]  = {57000,  0,    215000, 0, 85000, 0};
    const int32_t pose_high[6] = {57000,  0,    260000, 0, 85000, 0};

    const auto t_start = std::chrono::steady_clock::now();
    const auto period = std::chrono::milliseconds(period_ms);
    const auto loop_dt = std::chrono::milliseconds(20); // 50 Hz

    std::cout << "Sweeping end-pose Z between 215 mm and 260 mm with " << period_ms << " ms half-period.\n";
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
        const auto& target = (phase == 0) ? pose_low : pose_high;
        piper.controlEndPose(target[0], target[1], target[2], target[3], target[4], target[5]);

        auto pose = piper.getArmEndPose();
        if (pose.is_valid)
        {
            std::cout << std::fixed << std::setprecision(0) << "target=[" << target[0] << ", " << target[1] << ", "
                      << target[2] << ", " << target[3] << ", " << target[4] << ", " << target[5] << "] um/mdeg"
                      << " | actual_xyz=[" << pose.value.X_axis << ", " << pose.value.Y_axis << ", " << pose.value.Z_axis
                      << "]\n";
        }
        std::this_thread::sleep_for(loop_dt);
    }

    piper.disconnectPort(std::chrono::milliseconds{200});
    std::cout << "Done. Joints left enabled and holding pose.\n";
    return 0;
}
