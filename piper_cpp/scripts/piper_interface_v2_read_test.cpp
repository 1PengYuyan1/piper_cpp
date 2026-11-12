#include "piper_cpp/interface/piper_interface_v2.h"
#include "piper_cpp/types/types.h" // 用于 ArmMsg* 结构体。
#include <chrono>
#include <iomanip>
#include <iostream>
#include <thread>

// 综合读取冒烟测试。连接 `can0`，让解析器运行约 10 秒，并每 500 ms 输出接口上的所有状态读取结果。
// 效果相当于同时运行 Python SDK 中所有 `piper_read_*.py` 演示。
//
// 每个周期输出：
//   - 机械臂状态、末端位姿、关节角度、夹爪状态
//   - 各关节高速和低速反馈
//   - 当前末端速度/加速度、碰撞保护等级、夹爪示教器参数
//   - 各电机角度/速度/加速度限制（单电机与汇总）
//   - 总线上回显的最近关节/夹爪/运动模式控制命令
//   - 根据反馈值和命令值分别计算的正运动学
//   - isEnabled / isHealthy 标志
//
// 用法：
//   piper_interface_v2_read_test
//
// 无需参数。机械臂必须位于 `can0`，且总线已启动（否则请先运行 `can_activate`）。
/// 入口函数：连续十秒打印接口的全部缓存状态。
int main()
{
    // 1) 在 can0 上创建接口：
    piper_cpp::PiperInterfaceV2 piper("can0" /*, judge_flag, auto_init, dh_offset, ... */);

    // 2) 尝试打开端口、启动线程并发送初始化查询：
    if (!piper.connectPort(
            /*can_init=*/true,
            /*piper_init=*/true,
            /*start_threads=*/true
        ))
    {
        std::cerr << "Failed to open CAN port\n";
        return 1;
    }

    std::cout << "Connected. Reading states for 10 seconds...\n";

    // 3) 运行 10 秒循环，每 500 ms 轮询一次：
    for (int i = 0; i < 20; ++i)
    {

        // 1) 机械臂状态
        auto status = piper.getArmStatus();
        std::cout << std::fixed << std::setprecision(6) << status.toString() << std::endl;

        // 2) 末端位姿
        auto pose = piper.getArmEndPose();
        std::cout << std::fixed << std::setprecision(6) << pose.toString() << std::endl;

        // 3) 关节角度
        auto joints = piper.getArmJointStates();
        std::cout << std::fixed << std::setprecision(6) << joints.toString() << std::endl;

        // 4) 夹爪状态
        auto gripper = piper.getGripperStates();
        std::cout << std::fixed << std::setprecision(6) << gripper.toString() << std::endl;

        // 5) 高速反馈
        auto high_spd_fb = piper.getArmHighSpeedFeedbacks();
        std::cout << std::fixed << std::setprecision(6) << high_spd_fb.toString() << std::endl;

        // 6) 低速反馈
        auto low_spd_fb = piper.getArmLowSpeedFeedbacks();
        std::cout << std::fixed << std::setprecision(6) << low_spd_fb.toString() << std::endl;

        // 7) 当前末端速度和加速度
        auto end_vel_acc = piper.getArmCurrentEndVelAcc();
        std::cout << std::fixed << std::setprecision(6) << end_vel_acc.toString() << std::endl;

        // 8) 碰撞保护等级反馈
        auto crash_protection_rating_fb = piper.getArmCrashProtectionRating();
        std::cout << std::fixed << std::setprecision(6) << crash_protection_rating_fb.toString() << std::endl;

        // 9) 夹爪示教器参数反馈
        auto gripper_teaching_pendant_fb = piper.getGripperTeachingPendantParamFeedback();
        std::cout << std::fixed << std::setprecision(6) << gripper_teaching_pendant_fb.toString() << std::endl;

        // 10) 当前单电机角度限制和最大速度
        auto current_motor_angle_limit_max_spd = piper.getArmCurrentMotorAngleLimitMaxSpd();
        std::cout << std::fixed << std::setprecision(6) << current_motor_angle_limit_max_spd.toString() << std::endl;

        // 11) 当前单电机最大加速度限制
        auto current_motor_max_acc_limit = piper.getArmCurrentMotorMaxAccLimit();
        std::cout << std::fixed << std::setprecision(6) << current_motor_max_acc_limit.toString() << std::endl;

        // 12) 所有电机角度限制和最大速度
        auto all_motor_angle_limit_max_spd = piper.getArmAllMotorAngleLimitMaxSpd();
        std::cout << std::fixed << std::setprecision(6) << all_motor_angle_limit_max_spd.toString() << std::endl;

        // 13) 所有电机最大加速度限制
        auto all_motor_max_acc_limit = piper.getArmAllMotorMaxAccLimit();
        std::cout << std::fixed << std::setprecision(6) << all_motor_max_acc_limit.toString() << std::endl;

        // 14) 关节控制消息回显
        auto joint_ctrl_msgs = piper.getArmJointCtrlMsgs();
        std::cout << std::fixed << std::setprecision(6) << joint_ctrl_msgs.toString() << std::endl;

        // 15) 夹爪控制消息回显
        auto gripper_ctrl_msgs = piper.getArmGripperCtrlMsgs();
        std::cout << std::fixed << std::setprecision(6) << gripper_ctrl_msgs.toString() << std::endl;

        // 16) 运动控制 0x151 消息（运动控制 2）
        auto motion_ctrl_code_151 = piper.getArmMotionCtrlCode151();
        std::cout << std::fixed << std::setprecision(6) << motion_ctrl_code_151.toString() << std::endl;

        // 17) 根据反馈计算的正运动学
        auto fb_fk = piper.getCalculatedFeedbackFK();
        for (const auto& fk : fb_fk)
        {
            std::cout << std::fixed << std::setprecision(6) << "FK: " << fk[0] << ", " << fk[1] << ", " << fk[2] << ", "
                      << fk[3] << ", " << fk[4] << ", " << fk[5] << std::endl;
        }

        // 18) 根据控制命令计算的正运动学
        auto ctrl_fk = piper.getCalculatedControlFK();
        for (const auto& fk : ctrl_fk)
        {
            std::cout << std::fixed << std::setprecision(6) << "Ctrl FK: " << fk[0] << ", " << fk[1] << ", " << fk[2]
                      << ", " << fk[3] << ", " << fk[4] << ", " << fk[5] << std::endl;
        }

        bool robot_enabled = piper.isEnabled();
        std::cout << "Robot enabled: " << (robot_enabled ? "true" : "false") << std::endl;

        bool robot_healthy = piper.isHealthy();
        std::cout << "Robot healthy: " << (robot_healthy ? "true" : "false") << std::endl;

        // const auto& firmware_data = piper.getFirmwareData();
        // std::cout << "Firmware binary (" << firmware_data.size() << " bytes): ";
        // for (uint8_t byte : firmware_data)
        // {
        //     std::cout << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(byte) << " ";
        // }
        // std::cout << std::dec << std::endl;

        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }

    // 固件版本
    auto fw_version = piper.getFirmwareVersion();
    if (fw_version)
    {
        std::cout << "Firmware version: " << *fw_version << std::endl;
    }
    else
    {
        std::cout << "Firmware version not available yet.\n";
    }

    // 4) 清理资源。
    piper.disconnectPort(std::chrono::milliseconds{200});
    std::cout << "Disconnected.\n";
    return 0;
}
