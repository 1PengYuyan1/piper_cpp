#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_component_interface_params.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace piper_cpp
{
class PiperInterfaceV2;
}

namespace piper_cpp_ros
{

/// 面向 AgileX Piper 六自由度机械臂及其可选平行夹爪的 ros2_control 硬件接口。
///
/// 生命周期：
///   - on_init      ：解析关节列表和硬件参数（`can_interface`、`speed_pct`、
///                    `go_to_zero_on_activate`、`with_gripper`、`gripper_max_effort`、
///                    `home_gripper_on_activate`），并分配状态/命令缓冲区。
///   - on_configure ：打开 CAN 端口并启动 piper_cpp 接收线程。
///   - on_activate  ：使能关节电机，设置运动模式（CanCmd/MoveJ/PositionVelocity），
///                    可选地将所有关节驱动到零位，然后用实时反馈初始化命令缓冲区，
///                    避免首次 write 时机械臂产生跳动。若 `with_gripper` 为 true，
///                    还会用反馈初始化夹爪命令，并可选地将当前位置设为零点。
///   - on_deactivate：停止发送目标。关节保持使能并维持最后命令位姿；在此处失能会使机械臂下坠。
///   - on_cleanup   ：断开 CAN 端口。
///
/// 机械臂状态接口：各关节的位置（rad）、速度（rad/s）、力矩（N*m）。
///                    速度和力矩来自各关节高速反馈（约 200 Hz）。力矩由 piper_cpp 根据电机电流
///                    和厂商提供的各关节系数表计算。
/// 机械臂命令接口：各关节的位置（rad）。
///
/// 夹爪（`with_gripper:=true` 时）作为第 7 个移动关节出现。状态接口为位置（m，夹爪行程）
///                    和力矩（N*m）；命令接口为位置（m）。夹爪最大力矩固定为
///                    `gripper_max_effort`（N*m，硬件参数），每次 write() 会同时发送位置命令和
///                    `controlGripper(..., Enable)` 帧。
///
/// 关节顺序：URDF 的 `<ros2_control>` 块必须声明恰好六个机械臂关节（按声明顺序映射到电机 1..6，
/// 与关节名无关），启用 `with_gripper` 时再声明一个夹爪关节。关节名本身会原样传给 ros2_control。
class PiperHardware : public hardware_interface::SystemInterface
{
public:
    RCLCPP_SHARED_PTR_DEFINITIONS(PiperHardware)

    /// 解析硬件参数，校验 ros2_control 的关节/接口布局，
    /// 并分配固定大小的状态与命令缓冲区。此阶段不进行任何硬件 I/O。
    /// @param params URDF 提供的 ros2_control 硬件组件参数。
    /// @return 配置有效时返回 SUCCESS，否则返回 ERROR。
    hardware_interface::CallbackReturn
        on_init(const hardware_interface::HardwareComponentInterfaceParams& params) override;

    /// 打开配置的 SocketCAN 接口，并启动 piper_cpp 的接收/反馈线程。
    /// @param previous_state 进入配置状态前的生命周期状态。
    /// @return CAN 端口打开成功时返回 SUCCESS，否则返回 ERROR。
    hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;

    /// 使能机械臂，选择 CanCmd/MoveJ 模式，可选地回到零位，
    /// 并使用最新反馈初始化命令缓冲区。同时初始化夹爪，并可选地执行夹爪回零。
    /// @param previous_state 进入激活状态前的生命周期状态。
    /// @return 可以开始发送目标时返回 SUCCESS，否则返回 ERROR。
    hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;

    /// 停止写入新目标，但保持电机使能，使机械臂继续维持当前位姿。
    /// @param previous_state 进入去激活状态前的生命周期状态。
    /// @return 正常情况下返回 SUCCESS。
    hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

    /// 进入清理状态后关闭 CAN 会话，不改变电机使能状态。
    /// @param previous_state 进入清理状态前的生命周期状态。
    /// @return 端口释放完成后返回 SUCCESS。
    hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;

    /// 错误恢复钩子：停止发送并释放 CAN 端口，以便后续重新配置时再次打开。
    /// 电机被有意保持使能，以继续维持最后的目标位置。
    /// @param previous_state 发生错误时所在的生命周期状态。
    /// @return 本地资源释放完成后返回 SUCCESS。
    hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State& previous_state) override;

    /// 构建机械臂及可选夹爪声明的 ros2_control 状态接口。
    /// @return 由内部状态缓冲区提供数据支撑的接口列表。
    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

    /// 为每个机械臂关节构建一个位置命令接口；启用夹爪时也为其构建接口。
    /// @return 由内部命令缓冲区提供数据支撑的接口列表。
    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

    /// 将最新的机械臂/夹爪反馈复制到导出的状态缓冲区。
    /// 仅在激活期间，反馈过期才视为致命错误；激活前允许机器人仍处于启动过程。
    /// @param time 当前 ros2_control 时间（未使用）。
    /// @param period 距上次读取的时间（未使用）。
    /// @return 成功时返回 OK；端口不可用或激活期间反馈过期时返回 ERROR。
    hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override;

    /// 校验并下发关节/夹爪位置命令。发送任何帧之前会先检查全部数值，
    /// 避免错误命令导致机械臂只收到部分目标。
    /// @param time 当前 ros2_control 时间（未使用）。
    /// @param period 距上次写入的时间（未使用）。
    /// @return 成功或未激活时返回 OK；单位转换或发送失败时返回 ERROR。
    hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) override;

private:
    static constexpr std::size_t kArmJoints = 6;

    std::unique_ptr<piper_cpp::PiperInterfaceV2> piper_;

    // 可通过 URDF 的 <ros2_control> 块中的 <hardware><param ...> 配置。
    std::string can_interface_ = "can0";
    int speed_pct_ = 30;
    bool go_to_zero_on_activate_ = true;
    bool with_gripper_ = false;
    double gripper_max_effort_nm_ = 1.0;
    bool home_gripper_on_activate_ = false;

    // gripper_max_effort_nm_ 的缓存 u16 形式，单位为 0.001 N*m，范围 0..5000。
    uint16_t gripper_effort_milli_nm_ = 1000;

    std::vector<double> hw_states_position_;   ///< 位置，单位 rad。
    std::vector<double> hw_states_velocity_;   ///< 速度，单位 rad/s。
    std::vector<double> hw_states_effort_;     ///< 力矩，单位 N*m。
    std::vector<double> hw_commands_position_; ///< 位置命令，单位 rad。

    double hw_state_gripper_position_ = 0.0;   ///< 夹爪位置，单位 m。
    double hw_state_gripper_effort_ = 0.0;     ///< 夹爪力矩，单位 N*m。
    double hw_command_gripper_position_ = 0.0; ///< 夹爪位置命令，单位 m。

    std::atomic<bool> active_{false};
};

} // piper_cpp_ros 命名空间
