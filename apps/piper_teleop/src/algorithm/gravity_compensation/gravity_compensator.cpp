#include "piper_teleop/algorithm/gravity_compensation/gravity_compensator.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace piper_teleop
{
namespace algorithm
{
namespace gravity_compensation
{

namespace
{
void validateConfig(const CompensationConfig& config)
{
    if (!std::isfinite(config.filter_alpha) || config.filter_alpha < 0.0 || config.filter_alpha > 1.0)
        throw std::invalid_argument("filter_alpha must be finite and in [0, 1]");
    if (!std::isfinite(config.friction_velocity_scale) || config.friction_velocity_scale <= 0.0)
        throw std::invalid_argument("friction_velocity_scale must be finite and positive");

    for (std::size_t i = 0; i < kJointCount; ++i)
    {
        if (!std::isfinite(config.gain[i]) || config.gain[i] < 0.0)
            throw std::invalid_argument("gravity compensation gain must be finite and non-negative");
        if (!std::isfinite(config.sign[i]) || config.sign[i] == 0.0)
            throw std::invalid_argument("gravity compensation sign must be finite and non-zero");
        if (!std::isfinite(config.offset[i]))
            throw std::invalid_argument("gravity compensation offset must be finite");
        if (!std::isfinite(config.max_abs_torque[i]) || config.max_abs_torque[i] < 0.0)
            throw std::invalid_argument("max_abs_torque must be finite and non-negative");
        if (!std::isfinite(config.friction_torque[i]) || config.friction_torque[i] < 0.0)
            throw std::invalid_argument("friction_torque must be finite and non-negative");
    }
}
} // namespace

GravityCompensator::GravityCompensator(CompensationConfig config) : config_(config)
{
    validateConfig(config_);
}

CompensationOutput GravityCompensator::compute(
    const GravityTorqueModel& model, const GravityModelInput& input
)
{
    CompensationOutput output;
    output.raw_model_torque = model.computeGravityTorques(input);
    for (const double value : output.raw_model_torque)
    {
        if (!std::isfinite(value))
            throw std::runtime_error("gravity model returned a non-finite torque");
    }

    if (!initialized_)
    {
        filtered_torque_ = output.raw_model_torque;
        initialized_ = true;
    }
    else
    {
        for (std::size_t i = 0; i < kJointCount; ++i)
        {
            filtered_torque_[i] += config_.filter_alpha * (output.raw_model_torque[i] - filtered_torque_[i]);
        }
    }

    for (std::size_t i = 0; i < kJointCount; ++i)
    {
        const double velocity = input.joint_velocities_rad[i];
        if (!std::isfinite(velocity))
            throw std::runtime_error("gravity model input contains a non-finite joint velocity");
        output.friction_compensation_torque[i] =
            config_.friction_torque[i] * std::tanh(velocity / config_.friction_velocity_scale);

        const double target = config_.sign[i] * config_.gain[i] * filtered_torque_[i] +
                              config_.offset[i] + output.friction_compensation_torque[i];
        const double limit = config_.max_abs_torque[i];
        output.limited_target_torque[i] = std::clamp(target, -limit, limit);
        output.saturated[i] = std::abs(target) > limit;
    }

    output.applied_torque = output.limited_target_torque;
    return output;
}

void GravityCompensator::reset()
{
    filtered_torque_.fill(0.0);
    initialized_ = false;
}

} // namespace gravity_compensation
} // namespace algorithm
} // namespace piper_teleop
