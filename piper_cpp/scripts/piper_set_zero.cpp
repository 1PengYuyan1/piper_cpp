#include "piper_cpp/interface/piper_interface_v2.h"
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

// 一次性设置夹爪或单个关节零点参考的工具。
// 对应 `piper_set_gripper_zero.py` 以及 `piper_set_joint_zero.py` 的简单模式流程。
//
// 重要：运行前请先手动调整目标位置。该操作会把电机当前位置锁存为新的零点参考。
// 对于关节，脚本还会先失能选中的电机（便于手动摆放），并在退出前重新使能。
//
// 参数（必须指定一个）：
//   --can NAME         选择 SocketCAN 接口，默认 can0。
//   --gripper          将当前夹爪位置锁存为夹爪零点。
//   --joint <1..6>     将关节 N 的当前角度锁存为该关节零点。

/// 入口函数：将选定的夹爪或关节当前位置锁存为零点。
int main(int argc, char* argv[])
{
    bool do_gripper = false;
    int joint_num = 0; // 设置后取值为 1..6。
    std::string can_name = "can0";

    for (int i = 1; i < argc; ++i)
    {
        std::string a = argv[i];
        if (a == "--gripper")
            do_gripper = true;
        else if (a == "--can" && i + 1 < argc)
            can_name = argv[++i];
        else if (a == "--joint" && i + 1 < argc)
            joint_num = std::atoi(argv[++i]);
        else
        {
            std::cerr << "usage: piper_set_zero [--can NAME] (--gripper | --joint <1..6>)\n";
            return 1;
        }
    }
    if (do_gripper == (joint_num != 0))
    {
        std::cerr << "Specify exactly one of --gripper or --joint <N>.\n";
        return 1;
    }
    if (joint_num != 0 && (joint_num < 1 || joint_num > 6))
    {
        std::cerr << "--joint must be in [1, 6]\n";
        return 1;
    }

    using namespace piper_cpp;
    PiperInterfaceV2 piper(can_name);
    if (!piper.connectPort(/*can_init=*/true, /*piper_init=*/true, /*start_threads=*/true))
    {
        std::cerr << "Failed to open CAN port " << can_name << "\n";
        return 1;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    if (do_gripper)
    {
        std::cout << "Setting gripper zero. Position the jaws now (typically fully closed).\n";
        const auto before = piper.getGripperStates();
        const int32_t angle_before =
            before.is_valid ? before.value.grippers_angle : 0;
        // 对应 piper_set_gripper_zero.py 的时序：先 Disable，等待 1.5 秒，再发送 Disable+SetZero。
        if (!piper.controlGripper(0, 1000, GripperStatusCode::Disable))
            std::cerr << "warning: failed to send gripper disable command\n";
        std::this_thread::sleep_for(std::chrono::milliseconds(1500));
        if (!piper.setGripperZero())
        {
            std::cerr << "Failed to send gripper set-zero command on " << can_name << '\n';
            return 1;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        const auto after = piper.getGripperStates();
        if (after.is_valid && after.value.foc_status.homing_status)
        {
            std::cout << "Gripper zero latched and homing_status is set.\n";
        }
        else
        {
            std::cerr
                << "warning: set-zero frame was sent, but this firmware did not set "
                   "homing_status; raw opening before="
                << angle_before << " um, after="
                << (after.is_valid ? after.value.grippers_angle : 0) << " um.\n"
                << "Use relative gripper mapping in piper_bilateral_teleop.\n";
        }
    }
    else
    {
        const auto motor = static_cast<MotorIndex>(joint_num);
        std::cout << "Disabling joint " << joint_num << " so you can position it by hand.\n";
        piper.disableMotor(motor);
        std::cout << "Move joint " << joint_num << " to its desired zero position, then press Enter.\n";
        std::cin.get();
        std::cout << "Latching current position as joint " << joint_num << " zero...\n";
        piper.setJointAsCurrentZero(motor);
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        piper.enableMotor(motor);
        std::cout << "Joint " << joint_num << " zero set and motor re-enabled.\n";
    }

    piper.disconnectPort(std::chrono::milliseconds{200});
    return 0;
}
