#pragma once

#include <cstdint>
#include <sstream>
#include <string>

namespace piper_cpp
{

/// 夹爪反馈载荷（CAN ID 0x2A8），包含实测夹爪位置、实际力矩以及下方解码为逐位标志的状态字节。
struct ArmMsgFeedbackGripper
{
    int32_t grippers_angle{0};  ///< 实测夹爪行程，单位 0.001 mm。
    int16_t grippers_effort{0}; ///< 实测夹爪力，单位 0.001 N（旧文档曾标为 0.001 N*m）。
    uint8_t status_code{0};     ///< 原始状态字节，由 `updateFocStatus()` 解码到 `foc_status`。
    uint8_t mode{0};            ///< S-V1.9-1 反馈模式：0=宽度(m)，1=角度(deg)。

    /// `status_code` 的逐位解码。所有“故障”位（voltage_too_low、overheating 等）均遵循
    /// “false 表示正常，true 表示故障触发”的约定；`driver_enable_status` 和 `homing_status`
    /// 则遵循“true 表示处于活动状态，false 表示未激活”。
    struct FOCStatus
    {
        bool voltage_too_low = false;     ///< 第 0 位：电源电压低于阈值。
        bool motor_overheating = false;   ///< 第 1 位：电机过温保护触发。
        bool driver_overcurrent = false;  ///< 第 2 位：驱动器过流保护触发。
        bool driver_overheating = false;  ///< 第 3 位：驱动器过温保护触发。
        bool sensor_status = false;       ///< 第 4 位：传感器故障（false 表示正常）。
        bool driver_error_status = false; ///< 第 5 位：驱动器错误已锁存。
        bool driver_enable_status = false; ///< 第 6 位：夹爪位置控制环已激活。
        bool homing_status = false;       ///< 第 7 位：夹爪至少完成过一次置零。

        /// 将打包的 8 位夹爪状态解码到本结构。
        void fromStatusCode(uint8_t code)
        {
            voltage_too_low = code & (1 << 0);
            motor_overheating = code & (1 << 1);
            driver_overcurrent = code & (1 << 2);
            driver_overheating = code & (1 << 3);
            sensor_status = code & (1 << 4);
            driver_error_status = code & (1 << 5);
            driver_enable_status = code & (1 << 6);
            homing_status = code & (1 << 7);
        }

        /// 输出解码后的夹爪状态位，便于日志和调试。
        std::string toString() const
        {
            std::ostringstream oss;
            oss << "    voltage_too_low: " << voltage_too_low << "\n"
                << "    motor_overheating: " << motor_overheating << "\n"
                << "    driver_overcurrent: " << driver_overcurrent << "\n"
                << "    driver_overheating: " << driver_overheating << "\n"
                << "    sensor_status: " << sensor_status << "\n"
                << "    driver_error_status: " << driver_error_status << "\n"
                << "    driver_enable_status: " << driver_enable_status << "\n"
                << "    homing_status: " << homing_status;
            return oss.str();
        }
    };

    FOCStatus foc_status; ///< `status_code` 的解码视图，由 `updateFocStatus()` 填充。

    /// 将 `status_code` 解码到 `foc_status` 的各标志位。解析器在写入 `status_code` 后会自动调用；
    /// 仅在手动修改过 `status_code` 时才需要直接调用。
    void updateFocStatus() { foc_status.fromStatusCode(status_code); }

    /// 输出夹爪位置、力矩和状态信息，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "ArmMsgFeedbackGripper(\n"
            << "  grippers_angle: " << grippers_angle << " (" << grippers_angle * 0.001 << " mm)\n"
            << "  grippers_effort: " << grippers_effort << " (" << grippers_effort * 0.001 << " N)\n"
            << "  status_code: 0x" << std::hex << int(status_code) << std::dec << "\n"
            << "  mode: " << int(mode) << "\n"
            << "  FOCStatus:\n"
            << foc_status.toString() << "\n)";
        return oss.str();
    }
};

} // piper_cpp 命名空间
