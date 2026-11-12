#pragma once

#include "piper_cpp/piper_params.h"

#include <cstdint>
#include <sstream>
#include <string>

namespace piper_cpp
{

/// 单电机最大加速度反馈，由查询命令触发。
struct ArmMsgFeedbackCurrentMotorMaxAccLimit
{
    uint8_t joint_motor_num{0}; ///< 电机索引 1-6。
    int16_t max_joint_acc{0};   ///< 已配置的最大关节加速度，单位 0.001 rad/s^2。

    /// 输出单个电机的最大加速度反馈，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "ArmMsgFeedbackCurrentMotorMaxAccLimit(\n"
            << "  joint_motor_num: " << int(joint_motor_num) << "\n"
            << "  max_joint_acc: " << max_joint_acc << "\n"
            << ")";
        return oss.str();
    }
};

/// 六个电机的最大加速度反馈汇总，关节 1-6 分别对应 `motor[0]..motor[5]`。
/// 在 `piperInit()` 期间随着单电机查询响应陆续到达而填充。
struct ArmMsgFeedbackAllCurrentMotorMaxAccLimit
{
    ArmMsgFeedbackCurrentMotorMaxAccLimit motor[6];

    /// 将各电机反馈条目清零。
    ArmMsgFeedbackAllCurrentMotorMaxAccLimit()
    {
        for (int i = 0; i < 6; ++i)
            motor[i] = ArmMsgFeedbackCurrentMotorMaxAccLimit{};
    }

    /// 输出六个电机的最大加速度限制，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        for (int i = 0; i <= 5; ++i)
            oss << motor[i].toString() << "\n";
        return oss.str();
    }
};

/// 各关节高速反馈（CAN ID 0x251..0x256，每个关节一帧，约 200 Hz）。
struct ArmMsgFeedbackHighSpd
{
    uint32_t can_id{0};     ///< 源 CAN ID 0x251..0x256，用于标识对应关节。
    int16_t motor_speed{0}; ///< 电机速度，单位 0.001 rad/s。
    int16_t current{0};     ///< 电机电流，单位 0.001 A，有符号。
    int32_t pos{0};         ///< 原始电机位置（编码器单位；如需可结合 DH 参数转换）。
    float effort{0.0f};     ///< 计算得到的力矩，单位 0.001 N*m，由 `calcEffort()` 填充。

    /// 使用厂商提供的 `k * b * c` 系数，根据电机电流估算关节力矩。关节 1-3 与 4-6
    /// 使用不同系数。应在设置 `can_id` 和 `current` 后调用；解析器在解码时会自动执行。
    float calcEffort()
    {
        if (can_id == 0x251 || can_id == 0x252 || can_id == 0x253)
            effort = float(current) * PiperParamManager::feedbackTorqueScale(can_id - 0x251);
        else if (can_id == 0x254 || can_id == 0x255 || can_id == 0x256)
            effort = float(current) * PiperParamManager::feedbackTorqueScale(can_id - 0x251);
        else
            effort = 0.0f;
        return effort;
    }

    /// 输出单个关节的高速反馈，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "ArmMsgFeedbackHighSpd(\n"
            << "  can_id: 0x" << std::hex << can_id << std::dec << "\n"
            << "  motor_speed: " << motor_speed << "\n"
            << "  current: " << current << "\n"
            << "  pos: " << pos << "\n"
            << "  effort: " << effort << "\n"
            << ")";
        return oss.str();
    }
};

/// 六个关节的高速反馈汇总。随着 0x251..0x256 帧到达总线，各条目独立更新。
struct ArmMsgFeedbackHighSpdArray
{
    std::array<ArmMsgFeedbackHighSpd, 6> high_spd_feedbacks; ///< 各关节反馈，关节 1..6 对应索引 0..5。

    /// 输出六个关节的高速反馈，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        for (size_t i = 0; i < high_spd_feedbacks.size(); ++i)
        {
            oss << "[Joint " << (i + 1) << "] " << high_spd_feedbacks[i].toString() << "\n";
        }
        return oss.str();
    }
};

/// 各关节低速反馈（CAN ID 0x261..0x266，每个关节一帧，约 40 Hz），包含热/电气健康指标和
/// 逐位驱动器状态标志。
struct ArmMsgFeedbackLowSpd
{
    uint32_t can_id{0};         ///< 源 CAN ID 0x261..0x266，用于标识对应关节。
    uint16_t vol{0};            ///< 总线电压，单位 0.1 V。
    int16_t foc_temp{0};        ///< 驱动器 IC 温度，单位摄氏度。
    int8_t motor_temp{0};       ///< 电机定子温度，单位摄氏度。
    uint8_t foc_status_code{0}; ///< 原始状态字节，由 `updateStatusFromCode()` 解码到 `foc_status`。
    uint16_t bus_current{0};    ///< 驱动器总线电流，单位 0.001 A。

    /// `foc_status_code` 的逐位解码。每个故障位均遵循“false 表示正常，true 表示故障触发”的
    /// 约定；`driver_enable_status` 则遵循“true 表示电机已通电”。
    struct FOC_Status
    {
        bool voltage_too_low{false};      ///< 第 0 位：电源电压低于阈值。
        bool motor_overheating{false};    ///< 第 1 位：电机过温保护触发。
        bool driver_overcurrent{false};   ///< 第 2 位：驱动器过流保护触发。
        bool driver_overheating{false};   ///< 第 3 位：驱动器过温保护触发。
        bool collision_status{false};     ///< 第 4 位：碰撞保护触发。
        bool driver_error_status{false};  ///< 第 5 位：驱动器错误已锁存。
        bool driver_enable_status{false}; ///< 第 6 位：电机已使能并处于力矩控制。
        bool stall_status{false};         ///< 第 7 位：电机堵转（已下发命令但未运动）。

        /// 将打包的 8 位低速状态解码到本结构。
        void fromCode(uint8_t code)
        {
            voltage_too_low = code & (1 << 0);
            motor_overheating = code & (1 << 1);
            driver_overcurrent = code & (1 << 2);
            driver_overheating = code & (1 << 3);
            collision_status = code & (1 << 4);
            driver_error_status = code & (1 << 5);
            driver_enable_status = code & (1 << 6);
            stall_status = code & (1 << 7);
        }

        /// 输出解码后的低速状态位，便于日志和调试。
        std::string toString() const
        {
            std::ostringstream oss;
            oss << "    voltage_too_low : " << voltage_too_low << "\n"
                << "    motor_overheating: " << motor_overheating << "\n"
                << "    driver_overcurrent: " << driver_overcurrent << "\n"
                << "    driver_overheating: " << driver_overheating << "\n"
                << "    collision_status: " << collision_status << "\n"
                << "    driver_error_status: " << driver_error_status << "\n"
                << "    driver_enable_status: " << driver_enable_status << "\n"
                << "    stall_status: " << stall_status << "\n";
            return oss.str();
        }
    } foc_status;

    /// 手动修改 `foc_status_code` 后刷新 `foc_status`。
    void updateStatusFromCode() { foc_status.fromCode(foc_status_code); }

    /// 输出电压、温度、电流和状态位，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "ArmMsgFeedbackLowSpd(\n"
            << "  can_id: 0x" << std::hex << can_id << std::dec << "\n"
            << "  vol: " << vol << ", " << (vol * 0.1f) << " V,\n"
            << "  foc_temp: " << foc_temp << " C,\n"
            << "  motor_temp: " << int(motor_temp) << " C,\n"
            << "  foc_status: \n"
            << foc_status.toString() << "  bus_current: " << bus_current << ", " << (bus_current * 0.001f) << " A\n"
            << ")";
        return oss.str();
    }
};

/// 六个关节的低速反馈汇总。随着 0x261..0x266 帧到达总线，各条目独立更新。
struct ArmMsgFeedbackLowSpdArray
{
    std::array<ArmMsgFeedbackLowSpd, 6> low_spd_feedbacks; ///< 各关节反馈，关节 1..6 对应索引 0..5。

    /// 输出六个关节的低速反馈，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        for (size_t i = 0; i < low_spd_feedbacks.size(); ++i)
        {
            oss << "[Joint " << (i + 1) << "] " << low_spd_feedbacks[i].toString() << "\n";
        }
        return oss.str();
    }
};

} // piper_cpp 命名空间
