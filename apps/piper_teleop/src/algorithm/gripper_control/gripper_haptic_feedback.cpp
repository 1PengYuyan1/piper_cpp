#include "piper_teleop/algorithm/gripper_control/gripper_haptic_feedback.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace piper_teleop
{
namespace algorithm
{
namespace gripper_control
{

namespace
{
constexpr double kMetersToMicrometers = 1.0e6;
constexpr double kNewtonsToMillinewtons = 1.0e3;
constexpr double kMaximumFirmwareForceN = 5.0;
} // namespace

GripperHapticFeedback::GripperHapticFeedback(GripperHapticFeedbackConfig config)
    : config_(config)
{
    if (!std::isfinite(config_.contact_force_start_n) ||
        !std::isfinite(config_.contact_force_release_n) ||
        config_.contact_force_release_n < 0.0 ||
        config_.contact_force_start_n <= config_.contact_force_release_n)
    {
        throw std::invalid_argument("invalid gripper contact-force hysteresis");
    }
    if (!std::isfinite(config_.force_gain) || config_.force_gain <= 0.0 ||
        !std::isfinite(config_.minimum_active_force_n) ||
        config_.minimum_active_force_n < 0.0 ||
        !std::isfinite(config_.maximum_force_n) ||
        config_.maximum_force_n < config_.minimum_active_force_n ||
        config_.maximum_force_n > kMaximumFirmwareForceN)
    {
        throw std::invalid_argument("invalid gripper haptic force settings");
    }
    if (!std::isfinite(config_.force_filter_alpha) ||
        config_.force_filter_alpha < 0.0 ||
        config_.force_filter_alpha > 1.0 ||
        !std::isfinite(config_.compliance_speed_m_s) ||
        config_.compliance_speed_m_s < 0.0 ||
        !std::isfinite(config_.direction_deadband_m) ||
        config_.direction_deadband_m < 0.0)
    {
        throw std::invalid_argument("invalid gripper haptic filter or compliance");
    }
}

void GripperHapticFeedback::reset(double master_opening_m)
{
    if (!std::isfinite(master_opening_m))
        throw std::invalid_argument("master gripper opening must be finite");
    hold_target_m_ = master_opening_m;
    filtered_force_n_ = 0.0;
    previous_master_opening_m_ = master_opening_m;
    active_ = false;
    resistance_enabled_ = false;
    has_previous_opening_ = true;
    initialized_ = true;
}

GripperHapticFeedbackOutput GripperHapticFeedback::update(
    double master_opening_m,
    double slave_measured_force_n,
    double delta_time_s
)
{
    if (!std::isfinite(master_opening_m) ||
        !std::isfinite(slave_measured_force_n) ||
        !std::isfinite(delta_time_s) || delta_time_s < 0.0)
    {
        throw std::invalid_argument("invalid gripper haptic input");
    }
    if (!initialized_)
        reset(master_opening_m);

    const double opening_delta_m =
        has_previous_opening_ ? master_opening_m - previous_master_opening_m_ : 0.0;
    previous_master_opening_m_ = master_opening_m;
    has_previous_opening_ = true;
    const bool opening_attempt =
        opening_delta_m > config_.direction_deadband_m;
    const bool closing_attempt =
        opening_delta_m < -config_.direction_deadband_m;

    // S-V1.9-1 中夹持物体时从臂反馈为负向力；正向力主要是张开执行器自身出力，
    // 不能当作夹持接触，否则从臂追大目标时会让主臂错误变重。
    const double grasp_contact_force_n =
        std::max(0.0, -slave_measured_force_n);
    bool just_activated = false;
    if (!active_ && grasp_contact_force_n >= config_.contact_force_start_n)
    {
        active_ = true;
        just_activated = true;
        hold_target_m_ = master_opening_m;
        resistance_enabled_ = true;
    }
    else if (active_ && grasp_contact_force_n <= config_.contact_force_release_n)
    {
        active_ = false;
        resistance_enabled_ = false;
    }

    if (active_)
    {
        // 松开方向必须自由：一旦主臂开度增加，停止位置环阻力并把保持点移到当前位置。
        if (opening_attempt)
        {
            resistance_enabled_ = false;
            hold_target_m_ = master_opening_m;
        }
        else if (closing_attempt)
        {
            if (!resistance_enabled_)
                hold_target_m_ = master_opening_m;
            resistance_enabled_ = true;
        }
    }

    double desired_force_n = 0.0;
    if (active_ && resistance_enabled_)
    {
        const double useful_force_n =
            std::max(0.0, grasp_contact_force_n - config_.contact_force_start_n);
        desired_force_n = std::clamp(
            config_.minimum_active_force_n + config_.force_gain * useful_force_n,
            config_.minimum_active_force_n,
            config_.maximum_force_n
        );

        // 允许主臂目标缓慢跟随实际位置，操作者仍能推动夹爪，但会持续感受到阻力。
        const double maximum_target_step_m =
            config_.compliance_speed_m_s * delta_time_s;
        hold_target_m_ += std::clamp(
            master_opening_m - hold_target_m_,
            -maximum_target_step_m,
            maximum_target_step_m
        );
    }
    else
    {
        hold_target_m_ = master_opening_m;
    }

    if (!active_ || !resistance_enabled_)
        filtered_force_n_ = 0.0;
    else if (just_activated)
        filtered_force_n_ = desired_force_n;
    else
        filtered_force_n_ +=
            config_.force_filter_alpha * (desired_force_n - filtered_force_n_);
    filtered_force_n_ = std::clamp(
        filtered_force_n_, 0.0, config_.maximum_force_n
    );

    GripperHapticFeedbackOutput output;
    output.target_um = static_cast<int32_t>(
        std::lround(hold_target_m_ * kMetersToMicrometers)
    );
    output.force_millinewton = static_cast<uint16_t>(
        std::lround(filtered_force_n_ * kNewtonsToMillinewtons)
    );
    output.contact_force_n = grasp_contact_force_n;
    output.active = active_;
    output.resistance_enabled = resistance_enabled_;
    return output;
}

} // namespace gripper_control
} // namespace algorithm
} // namespace piper_teleop
