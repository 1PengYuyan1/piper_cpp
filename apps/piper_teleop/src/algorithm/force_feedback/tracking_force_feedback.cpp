#include "piper_teleop/algorithm/force_feedback/tracking_force_feedback.hpp"

#include <cmath>
#include <stdexcept>

namespace piper_teleop
{
namespace algorithm
{
namespace force_feedback
{

namespace
{
double removeDeadband(double value, double deadband)
{
    if (std::abs(value) <= deadband)
        return 0.0;
    return std::copysign(std::abs(value) - deadband, value);
}
} // namespace

TrackingForceFeedback::TrackingForceFeedback(TrackingForceFeedbackConfig config) : config_(config)
{
    if (!std::isfinite(config_.feedback_scale) || config_.feedback_scale < 0.0)
        throw std::invalid_argument("tracking feedback_scale must be finite and non-negative");
    if (!std::isfinite(config_.position_deadband_rad) || config_.position_deadband_rad < 0.0)
        throw std::invalid_argument("position_deadband_rad must be finite and non-negative");
    if (!std::isfinite(config_.velocity_deadband_rad_s) || config_.velocity_deadband_rad_s < 0.0)
        throw std::invalid_argument("velocity_deadband_rad_s must be finite and non-negative");
    if (!std::isfinite(config_.filter_alpha) || config_.filter_alpha < 0.0 ||
        config_.filter_alpha > 1.0)
    {
        throw std::invalid_argument("tracking feedback filter_alpha must be in [0, 1]");
    }
}

JointVector TrackingForceFeedback::compute(
    const JointVector& target_positions_rad,
    const JointVector& actual_positions_rad,
    const JointVector& target_velocities_rad_s,
    const JointVector& actual_velocities_rad_s,
    double position_gain,
    const std::array<double, kJointCount>& damping_gain
)
{
    if (!std::isfinite(position_gain) || position_gain < 0.0)
        throw std::invalid_argument("position_gain must be finite and non-negative");

    JointVector instant_feedback{};
    for (std::size_t i = 0; i < kJointCount; ++i)
    {
        const double values[] = {
            target_positions_rad[i], actual_positions_rad[i],
            target_velocities_rad_s[i], actual_velocities_rad_s[i], damping_gain[i],
        };
        for (const double value : values)
        {
            if (!std::isfinite(value))
                throw std::invalid_argument("tracking force input must be finite");
        }

        const double position_error = removeDeadband(
            target_positions_rad[i] - actual_positions_rad[i],
            config_.position_deadband_rad
        );
        const double velocity_error = removeDeadband(
            target_velocities_rad_s[i] - actual_velocities_rad_s[i],
            config_.velocity_deadband_rad_s
        );
        const double slave_correction_torque =
            position_gain * position_error + damping_gain[i] * velocity_error;

        // 从臂需要正向修正，说明环境正在阻止这个方向；主臂收到反向阻力。
        instant_feedback[i] = -config_.feedback_scale * slave_correction_torque;
    }

    if (!initialized_)
    {
        // 从零开始平滑建立，避免进入主从控制的第一帧把对齐误差直接变成冲击力矩。
        for (std::size_t i = 0; i < kJointCount; ++i)
            filtered_feedback_[i] = config_.filter_alpha * instant_feedback[i];
        initialized_ = true;
    }
    else
    {
        for (std::size_t i = 0; i < kJointCount; ++i)
        {
            filtered_feedback_[i] +=
                config_.filter_alpha * (instant_feedback[i] - filtered_feedback_[i]);
        }
    }
    return filtered_feedback_;
}

void TrackingForceFeedback::reset()
{
    filtered_feedback_.fill(0.0);
    initialized_ = false;
}

} // namespace force_feedback
} // namespace algorithm
} // namespace piper_teleop
