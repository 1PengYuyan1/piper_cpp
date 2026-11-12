#pragma once

#include <array>

#include "piper_teleop/algorithm/gravity_compensation/gravity_compensator.hpp"

namespace piper_teleop
{
namespace algorithm
{
namespace force_feedback
{

using gravity_compensation::JointVector;
using gravity_compensation::kJointCount;

struct TrackingForceFeedbackConfig
{
    /// 将对侧跟踪误差对应的 PD 力矩映射到主臂时的比例。
    double feedback_scale{0.5};

    /// 关节位置误差死区，单位弧度。
    double position_deadband_rad{0.004};

    /// 关节速度误差死区，单位 rad/s。
    double velocity_deadband_rad_s{0.05};

    /// 反馈力矩低通滤波系数，0 保持旧值，1 不使用滤波。
    double filter_alpha{0.12};
};

/// 根据从臂位置跟踪误差生成主臂反馈力矩。
///
/// 当操作者推动主臂、但从臂被阻挡时，从臂会滞后于目标。该方法把从臂位置控制器需要的
/// 修正力矩反向作用到主臂，使主臂感受到阻力。自由跟随且误差小于死区时输出为零。
class TrackingForceFeedback
{
public:
    explicit TrackingForceFeedback(TrackingForceFeedbackConfig config);

    JointVector compute(
        const JointVector& target_positions_rad,
        const JointVector& actual_positions_rad,
        const JointVector& target_velocities_rad_s,
        const JointVector& actual_velocities_rad_s,
        double position_gain,
        const std::array<double, kJointCount>& damping_gain
    );

    void reset();

private:
    TrackingForceFeedbackConfig config_;
    JointVector filtered_feedback_{};
    bool initialized_{false};
};

} // namespace force_feedback
} // namespace algorithm
} // namespace piper_teleop
