#include "piper_cpp/interface/piper_interface_v2.h"
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>

// 用于安全响应 SIGINT/SIGTERM 的停止标志。如果夹爪在主动驱动时命令流被直接切断，其固件可能
// 进入锁存故障状态并需要重新上电才能恢复，因此应在 Ctrl+C 后发送显式失能命令，再干净退出。
static std::atomic<bool> g_stop_requested{false};

/// 记录 SIGINT/SIGTERM 信号，以便执行显式的夹爪失能流程。
static void on_signal(int) { g_stop_requested.store(true); }

// 对应官方 Python `piper_ctrl_gripper.py` 演示。
//
// 流程：
//   1. 连接并启动接收线程。
//   2. 使能关节电机（不会使能夹爪位置控制环）。
//   3. 可选地执行一次性置零。每次上电后至少需要执行一次，夹爪固件才会响应位置命令。
//      若已完成置零，可使用 --no-zero 跳过。除非有特殊零点参考，运行前请先手动闭合夹爪。
//   4. 按固定周期在完全闭合（0 mm）与 `--max-mm`（默认 50 mm）之间往复，每个循环周期都发送
//      `controlGripper(target, effort, Enable)`。
//
// 参数：
//   --no-zero        跳过置零步骤（夹爪已完成回零时使用）
//   --max-mm <N>     往复行程的半幅值，单位 mm（默认 50）
//   --period-ms <N>  往复半个周期的时长，单位 ms（默认 1500）
//   --duration-s <N> 总运行时长，单位秒（默认永久运行）
/// 入口函数：可选地将夹爪回零，然后往复改变夹爪开口。
int main(int argc, char *argv[])
{
    bool do_zero = true;
    int32_t max_mm = 50;
    int period_ms = 1500;
    int duration_s = 0; // 0 表示永久运行。

    for (int i = 1; i < argc; ++i)
    {
        std::string a = argv[i];
        if (a == "--no-zero")
            do_zero = false;
        else if (a == "--max-mm" && i + 1 < argc)
            max_mm = std::atoi(argv[++i]);
        else if (a == "--period-ms" && i + 1 < argc)
            period_ms = std::atoi(argv[++i]);
        else if (a == "--duration-s" && i + 1 < argc)
            duration_s = std::atoi(argv[++i]);
        else
        {
            std::cerr << "usage: piper_gripper_sweep [--no-zero] [--max-mm N] [--period-ms N] [--duration-s N]\n";
            return 1;
        }
    }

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
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    std::cout << "Joint motors enabled.\n";

    if (do_zero)
    {
        std::cout << "Set-zero. Make sure jaws are closed (or at the desired zero reference)...\n";
        // 严格对应官方 `piper_set_gripper_zero.py` 的时序：先发送普通 Disable，等待 1.5 秒
        // 让夹爪稳定，再发送一次性 SetZero 命令。
        piper.controlGripper(0, 1000, GripperStatusCode::Disable);
        std::this_thread::sleep_for(std::chrono::milliseconds(1500));
        piper.setGripperZero();
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        std::cout << "Zero set.\n";
    }

    // 将机械臂切换到 CAN 命令模式和关节空间运动模式。否则即使电机已使能，固件也会静默忽略
    // 关节及夹爪位置命令。该设置会保持到重新上电。
    piper.sendMotionCtrl2(CtrlMode::CanCmd, MoveMode::MoveJ, /*speed%=*/30, MitMode::PositionVelocity);
    std::cout << "Motion mode configured: CanCmd / MoveJ / 30%.\n";

    const int32_t max_micrometers = max_mm * 1000; // 单位 0.001 mm。
    const auto t_start = std::chrono::steady_clock::now();
    const auto period = std::chrono::milliseconds(period_ms);
    const auto loop_dt = std::chrono::milliseconds(20); // 50 Hz 控制循环。

    std::cout << "Sweeping 0 -> " << max_mm << " mm with period " << period_ms << " ms (each direction).\n";
    while (true)
    {
        if (g_stop_requested.load())
        {
            std::cout << "\nStop requested, shutting down gripper cleanly...\n";
            break;
        }
        auto now = std::chrono::steady_clock::now();
        if (duration_s > 0 && now - t_start >= std::chrono::seconds(duration_s))
            break;

        auto phase = ((now - t_start) / period) % 2;
        int32_t target = (phase == 0) ? 0 : max_micrometers;

        piper.controlGripper(target, 1000, GripperStatusCode::Enable);

        auto fb = piper.getGripperStates();
        if (fb.is_valid)
        {
            std::cout << "target=" << target << " um" << " | angle=" << fb.value.grippers_angle << " um ("
                      << fb.value.grippers_angle * 0.001 << " mm)" << " | effort=" << fb.value.grippers_effort
                      << " | enabled=" << fb.value.foc_status.driver_enable_status
                      << " | homed=" << fb.value.foc_status.homing_status << "\n";
        }

        std::this_thread::sleep_for(loop_dt);
    }

    for (int i = 0; i < 5; ++i)
    {
        piper.controlGripper(0, 0, GripperStatusCode::Disable);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    // piper.disableRobot();
    piper.disconnectPort(std::chrono::milliseconds{200});
    std::cout << "Done.\n";
    return 0;
}
