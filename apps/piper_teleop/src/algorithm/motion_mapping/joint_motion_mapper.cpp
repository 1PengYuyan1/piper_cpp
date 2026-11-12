#include "piper_teleop/algorithm/motion_mapping/joint_motion_mapper.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace piper_teleop
{
namespace algorithm
{
namespace motion_mapping
{

namespace
{
using gravity_compensation::kJointCount;
}

JointMotionMapper::JointMotionMapper(JointMotionMapperConfig config) : config_(config)
{
    if (!std::isfinite(config_.velocity_filter_alpha) || config_.velocity_filter_alpha < 0.0 ||
        config_.velocity_filter_alpha > 1.0)
    {
        throw std::invalid_argument("velocity_filter_alpha must be in [0, 1]");
    }
    if (!std::isfinite(config_.max_velocity_rad_s) || config_.max_velocity_rad_s <= 0.0)
        throw std::invalid_argument("max_velocity_rad_s must be finite and positive");

    for (std::size_t i = 0; i < kJointCount; ++i)
    {
        if (!std::isfinite(config_.sign[i]) || config_.sign[i] == 0.0)
            throw std::invalid_argument("mapping sign must be finite and non-zero");
        if (!std::isfinite(config_.offset_rad[i]))
            throw std::invalid_argument("mapping offset must be finite");
    }
}

void JointMotionMapper::setReferences(
    const gravity_compensation::JointVector& master_positions_rad,
    const gravity_compensation::JointVector& slave_positions_rad
)
{
    master_reference_rad_ = master_positions_rad;
    slave_reference_rad_ = slave_positions_rad;
    previous_master_positions_rad_ = master_positions_rad;
    filtered_master_velocity_rad_s_.fill(0.0);
    initialized_ = true;
    has_previous_position_ = true;
}

JointMappingOutput JointMotionMapper::map(
    const gravity_compensation::JointVector& master_positions_rad,
    double delta_time_s
)
{
    if (!initialized_)
        throw std::logic_error("JointMotionMapper references have not been initialized");
    if (!std::isfinite(delta_time_s) || delta_time_s <= 0.0)
        throw std::invalid_argument("delta_time_s must be finite and positive");

    JointMappingOutput output;
    for (std::size_t i = 0; i < kJointCount; ++i)
    {
        if (config_.mode == JointMappingMode::Absolute)
        {
            output.target_positions_rad[i] =
                config_.sign[i] * master_positions_rad[i] + config_.offset_rad[i];
        }
        else
        {
            const double relative_master_position =
                master_positions_rad[i] - master_reference_rad_[i];
            output.target_positions_rad[i] =
                slave_reference_rad_[i] + config_.sign[i] * relative_master_position +
                config_.offset_rad[i];
        }

        const double measured_velocity =
            has_previous_position_
                ? (master_positions_rad[i] - previous_master_positions_rad_[i]) / delta_time_s
                : 0.0;
        filtered_master_velocity_rad_s_[i] +=
            config_.velocity_filter_alpha *
            (measured_velocity - filtered_master_velocity_rad_s_[i]);
        output.target_velocities_rad_s[i] = std::clamp(
            config_.sign[i] * filtered_master_velocity_rad_s_[i],
            -config_.max_velocity_rad_s,
            config_.max_velocity_rad_s
        );
    }

    previous_master_positions_rad_ = master_positions_rad;
    has_previous_position_ = true;
    return output;
}

void JointMotionMapper::reset()
{
    master_reference_rad_.fill(0.0);
    slave_reference_rad_.fill(0.0);
    previous_master_positions_rad_.fill(0.0);
    filtered_master_velocity_rad_s_.fill(0.0);
    initialized_ = false;
    has_previous_position_ = false;
}

} // namespace motion_mapping
} // namespace algorithm
} // namespace piper_teleop
