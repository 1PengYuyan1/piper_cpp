#pragma once

#include <cstdint>

namespace piper_teleop
{
namespace algorithm
{
namespace gripper_control
{

struct GripperHapticFeedbackConfig
{
    /// 从臂闭合方向实测夹爪力超过 start 时进入接触反馈，低于 release 时退出。
    double contact_force_start_n{0.35};
    double contact_force_release_n{0.15};

    /// 从臂接触力映射到主臂夹爪最大反作用力。
    double force_gain{2.5};
    double minimum_active_force_n{0.4};
    double maximum_force_n{5.0};

    /// 接触力到主臂力限制的低通系数，0 保持旧值，1 不使用滤波。
    double force_filter_alpha{0.35};

    /// 接触时主臂保持点允许慢慢跟随操作者，避免形成完全刚性锁死。
    double compliance_speed_m_s{0.004};

    /// 单帧开度变化超过该值才认为操作者正在闭合或打开主臂夹爪。
    double direction_deadband_m{0.00004};
};

struct GripperHapticFeedbackOutput
{
    int32_t target_um{0};
    uint16_t force_millinewton{0};
    double contact_force_n{0.0};
    bool active{false};
    bool resistance_enabled{false};
};

/// 用从臂夹爪夹持方向的接触力调制主臂夹爪的位置环阻力。
///
/// 固件没有直接夹爪力矩接口，因此采用“接触时冻结主臂目标 + 调整最大力”的方式。
/// 无接触时目标跟随主臂当前位置且最大力为零，操作者仍可自由开合。
class GripperHapticFeedback
{
public:
    explicit GripperHapticFeedback(GripperHapticFeedbackConfig config);

    GripperHapticFeedbackOutput update(
        double master_opening_m,
        double slave_measured_force_n,
        double delta_time_s
    );

    void reset(double master_opening_m);

private:
    GripperHapticFeedbackConfig config_;
    double hold_target_m_{0.0};
    double filtered_force_n_{0.0};
    double previous_master_opening_m_{0.0};
    bool active_{false};
    bool resistance_enabled_{false};
    bool has_previous_opening_{false};
    bool initialized_{false};
};

} // namespace gripper_control
} // namespace algorithm
} // namespace piper_teleop
