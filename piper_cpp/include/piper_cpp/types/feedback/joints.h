#pragma once

#include <cstdint>
#include <sstream>
#include <string>

namespace piper_cpp
{

/// 各关节末端速度/加速度反馈（CAN ID 0x481..0x486）。
struct ArmMsgFeedbackJointVelAcc
{
    uint32_t can_id{0};         // 对应关节索引的 CAN ID（0x481~0x486）。
    int16_t end_linear_vel{0};  // 线速度，单位 0.001 m/s。
    int16_t end_angular_vel{0}; // 角速度，单位 0.001 rad/s。
    int16_t end_linear_acc{0};  // 线加速度，单位 0.001 m/s^2。
    int16_t end_angular_acc{0}; // 角加速度，单位 0.001 rad/s^2。

    /// 输出单个关节的速度/加速度反馈，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "ArmMsgFeedbackJointVelAcc(\n"
            << "  can_id: 0x" << std::hex << can_id << std::dec << "\n"
            << "  end_linear_vel: " << end_linear_vel << "\n"
            << "  end_angular_vel: " << end_angular_vel << "\n"
            << "  end_linear_acc: " << end_linear_acc << "\n"
            << "  end_angular_acc: " << end_angular_acc << "\n"
            << ")";
        return oss.str();
    }
};

/// 所有关节速度/加速度反馈的容器（便于统一访问）。
struct ArmMsgFeedbackAllJointVelAcc
{
    ArmMsgFeedbackJointVelAcc joint[7]; // 使用 1~6；索引 0 不使用（便于与从 1 开始的关节编号对齐）。

    /// 将全部七个槽位清零（索引 0 不使用）。
    ArmMsgFeedbackAllJointVelAcc()
    {
        for (int i = 0; i < 7; ++i)
            joint[i] = ArmMsgFeedbackJointVelAcc{};
    }

    /// 输出六个关节的速度/加速度反馈，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        for (int i = 1; i <= 6; ++i)
            oss << joint[i].toString() << "\n";
        return oss.str();
    }
};

} // piper_cpp 命名空间
