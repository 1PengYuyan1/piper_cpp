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

// 开始演示前，请确保机械臂大致处于零位附近。
//
// 连续实时关节流演示。使用小幅正弦波驱动六个关节，并以较高固定频率（默认 200 Hz）推送新的
// `controlJoints()` 设定值，与连续实时控制器（例如 ros control 或遥操作输入）产生的命令流形式相同。
//
// 正弦波以当前位姿为锚点：起始位姿是波谷（或波峰），而不是中心，因此每个关节只会从当前位置
// 朝安全方向运动。各关节的符号模式（`[+, +, -, +, -, +]`）与两位姿演示
// `piper_joint_ctrl_demo` 一致。
//
// 保持标准 PositionVelocity 模式（不使用 MIT）。机械臂固件侧的位置控制器跟踪流式目标；
// 本脚本与两位姿 `piper_joint_ctrl_demo` 的唯一区别是每个循环周期都发送平滑目标。
//
// 可安全响应 SIGINT 退出：关节保持使能，并保持最后下发的位姿。
//
// 参数：
//   --speed <0..100>     传递给 MoveJ 的速度上限百分比（默认 30）
//   --rate-hz <N>        命令流频率，单位 Hz（默认 200）
//   --amp-rad <R>        各关节正弦振幅，单位弧度（默认 0.05，约 2.9 度）
//   --freq-hz <F>        正弦频率，单位 Hz（默认 0.25，即周期 4 秒）
//   --duration-s <N>     总运行时长（默认永久运行）

static std::atomic<bool> g_stop_requested{false};

/// 记录 SIGINT/SIGTERM 信号，使流式控制循环能够干净地停止。
static void on_signal(int) { g_stop_requested.store(true); }

/// 将弧度转换为协议使用的 0.001° 单位。
static int32_t radToMilliDeg(double rad)
{
    constexpr double k = 1000.0 * 180.0 / M_PI;
    return static_cast<int32_t>(std::lround(rad * k));
}

/// 入口函数：以固定频率持续发送平滑的正弦关节轨迹。
int main(int argc, char* argv[])
{
    int speed_pct = 30;
    int rate_hz = 200;
    double amp_rad = 0.05;
    double freq_hz = 0.25;
    int duration_s = 0;

    for (int i = 1; i < argc; ++i)
    {
        std::string a = argv[i];
        if (a == "--speed" && i + 1 < argc)
            speed_pct = std::atoi(argv[++i]);
        else if (a == "--rate-hz" && i + 1 < argc)
            rate_hz = std::atoi(argv[++i]);
        else if (a == "--amp-rad" && i + 1 < argc)
            amp_rad = std::atof(argv[++i]);
        else if (a == "--freq-hz" && i + 1 < argc)
            freq_hz = std::atof(argv[++i]);
        else if (a == "--duration-s" && i + 1 < argc)
            duration_s = std::atoi(argv[++i]);
        else
        {
            std::cerr << "usage: piper_joint_sine_demo [--speed 0..100] [--rate-hz N] "
                         "[--amp-rad R] [--freq-hz F] [--duration-s N]\n";
            return 1;
        }
    }

    if (speed_pct < 0)
        speed_pct = 0;
    if (speed_pct > 100)
        speed_pct = 100;
    if (rate_hz < 10)
        rate_hz = 10;
    if (rate_hz > 500)
        rate_hz = 500;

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

    // 开始正弦循环前先将所有关节驱动到零位，使波形锚定在已知且可预测的位姿。
    // 以 50 Hz 连续发送零目标数秒，与 `piper_go_zero` 的模式相同。
    {
        std::cout << "Driving all joints to zero before starting the cycle...\n";
        const auto zero_dt = std::chrono::milliseconds(20);
        const auto zero_duration = std::chrono::seconds(3);
        const auto zero_t0 = std::chrono::steady_clock::now();
        while (std::chrono::steady_clock::now() - zero_t0 < zero_duration)
        {
            if (g_stop_requested.load())
            {
                piper.disconnectPort(std::chrono::milliseconds{200});
                return 0;
            }
            piper.controlJoints(0, 0, 0, 0, 0, 0);
            std::this_thread::sleep_for(zero_dt);
        }
    }

    // 采样当前起始位姿，作为正弦波的锚点。每个关节都会从该位姿朝安全方向摆动再返回，
    // 不会越过起始位姿进入相反方向。
    StateSnapshot<ArmMsgJointValues> js0 = piper.getArmJointStates();
    {
        auto wait_start = std::chrono::steady_clock::now();
        while (!js0.is_valid)
        {
            if (g_stop_requested.load())
            {
                piper.disconnectPort(std::chrono::milliseconds{200});
                return 0;
            }
            if (std::chrono::steady_clock::now() - wait_start > std::chrono::seconds(2))
            {
                std::cerr << "Timed out waiting for joint feedback before sampling start pose.\n";
                piper.disconnectPort(std::chrono::milliseconds{200});
                return 1;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            js0 = piper.getArmJointStates();
        }
    }
    const int32_t start_md[6] = {
        js0.value.joint_1, js0.value.joint_2, js0.value.joint_3,
        js0.value.joint_4, js0.value.joint_5, js0.value.joint_6,
    };
    // 各关节安全方向符号，与 `piper_joint_ctrl_demo` 一致。
    const int signs[6] = {+1, +1, -1, +1, -1, +1};

    std::cout << "Streaming sinusoidal joint targets at " << rate_hz << " Hz "
              << "(amp=" << amp_rad << " rad, freq=" << freq_hz << " Hz, "
              << "anchored on current pose). Ctrl-C to stop.\n";
    std::cout << "Start pose (md): [" << start_md[0] << ", " << start_md[1] << ", " << start_md[2] << ", "
              << start_md[3] << ", " << start_md[4] << ", " << start_md[5] << "]\n";

    const int32_t amp_md = radToMilliDeg(amp_rad);

    const auto t_start = std::chrono::steady_clock::now();
    const auto loop_dt = std::chrono::microseconds(1'000'000 / rate_hz);
    auto next_tick = t_start;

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

        const double t_s = std::chrono::duration<double>(now - t_start).count();
        const double w = 2.0 * M_PI * freq_hz;
        // (1 - cos)/2 映射到 [0, 1]，并从 0 开始，其基频与 sin() 相同。
        const double half = 0.5 * (1.0 - std::cos(w * t_s));
        const int32_t excursion = static_cast<int32_t>(std::lround(amp_md * half));

        int32_t targets[6];
        for (int j = 0; j < 6; ++j)
            targets[j] = start_md[j] + signs[j] * excursion;

        piper.controlJoints(targets[0], targets[1], targets[2], targets[3], targets[4], targets[5]);

        auto js = piper.getArmJointStates();
        if (js.is_valid)
        {
            std::cout << std::fixed << std::setprecision(0) << "t=" << std::setprecision(2) << t_s << "s"
                      << " | target=[" << targets[0] << ", " << targets[1] << ", " << targets[2] << ", " << targets[3]
                      << ", " << targets[4] << ", " << targets[5] << "]"
                      << " | actual=[" << js.value.joint_1 << ", " << js.value.joint_2 << ", " << js.value.joint_3
                      << ", " << js.value.joint_4 << ", " << js.value.joint_5 << ", " << js.value.joint_6 << "] md\r"
                      << std::flush;
        }

        next_tick += loop_dt;
        std::this_thread::sleep_until(next_tick);
    }
    std::cout << "\n";

    piper.disconnectPort(std::chrono::milliseconds{200});
    std::cout << "Done. Joints left enabled and holding last commanded pose.\n";
    return 0;
}
