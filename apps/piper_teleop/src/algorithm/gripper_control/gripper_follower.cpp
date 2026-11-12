#include "piper_teleop/algorithm/gripper_control/gripper_follower.hpp"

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

uint16_t forceToMillinewton(double force_n)
{
    const auto value = static_cast<long>(std::lround(
        std::clamp(force_n, 0.0, kMaximumFirmwareForceN) * kNewtonsToMillinewtons
    ));
    return static_cast<uint16_t>(value);
}
} // namespace

GripperFollower::GripperFollower(GripperFollowerConfig config)
    : config_(config)
{
    if (!std::isfinite(config_.minimum_opening_m) ||
        !std::isfinite(config_.maximum_opening_m) ||
        config_.minimum_opening_m < 0.0 ||
        config_.maximum_opening_m <= config_.minimum_opening_m)
    {
        throw std::invalid_argument("invalid gripper opening range");
    }
    if (!std::isfinite(config_.base_force_n) ||
        !std::isfinite(config_.opening_boost_force_n) ||
        config_.base_force_n < 0.0 ||
        config_.opening_boost_force_n < config_.base_force_n ||
        config_.opening_boost_force_n > kMaximumFirmwareForceN)
    {
        throw std::invalid_argument("invalid gripper force limits");
    }
    if (!std::isfinite(config_.opening_boost_start_error_m) ||
        !std::isfinite(config_.opening_boost_release_error_m) ||
        config_.opening_boost_release_error_m < 0.0 ||
        config_.opening_boost_start_error_m <= config_.opening_boost_release_error_m)
    {
        throw std::invalid_argument("invalid opening boost hysteresis");
    }
    if (!std::isfinite(config_.force_ramp_n_per_s) ||
        config_.force_ramp_n_per_s <= 0.0 ||
        !std::isfinite(config_.target_quantization_m) ||
        config_.target_quantization_m < 0.0)
    {
        throw std::invalid_argument("invalid gripper ramp or quantization");
    }
    current_force_n_ = config_.base_force_n;
}

void GripperFollower::setReferences(
    double master_opening_m, double slave_opening_m
)
{
    if (!std::isfinite(master_opening_m) || !std::isfinite(slave_opening_m))
        throw std::invalid_argument("gripper references must be finite");
    master_reference_m_ = master_opening_m;
    slave_reference_m_ = slave_opening_m;
    initialized_ = true;
}

void GripperFollower::reset()
{
    master_reference_m_ = 0.0;
    slave_reference_m_ = 0.0;
    current_force_n_ = config_.base_force_n;
    previous_target_um_ = 0;
    opening_boost_active_ = false;
    initialized_ = false;
}

GripperFollowerOutput GripperFollower::update(
    double master_opening_m,
    double slave_opening_m,
    double delta_time_s,
    double relative_sign,
    double offset_m,
    bool relative_mapping
)
{
    if (!std::isfinite(master_opening_m) || !std::isfinite(slave_opening_m) ||
        !std::isfinite(delta_time_s) || delta_time_s < 0.0 ||
        !std::isfinite(relative_sign) || relative_sign == 0.0 ||
        !std::isfinite(offset_m))
    {
        throw std::invalid_argument("invalid gripper follow input");
    }
    if (!initialized_)
        setReferences(master_opening_m, slave_opening_m);

    const double target_m = relative_mapping
                                ? slave_reference_m_ +
                                      relative_sign *
                                          (master_opening_m - master_reference_m_) +
                                      offset_m
                                : relative_sign * master_opening_m + offset_m;
    const double clamped_target_m =
        std::clamp(target_m, config_.minimum_opening_m, config_.maximum_opening_m);

    int32_t target_um = static_cast<int32_t>(
        std::lround(clamped_target_m * kMetersToMicrometers)
    );
    if (config_.target_quantization_m > 0.0)
    {
        const auto quantum_um = std::max<int32_t>(
            1, static_cast<int32_t>(
                   std::lround(config_.target_quantization_m * kMetersToMicrometers)
               )
        );
        target_um = static_cast<int32_t>(
            std::lround(static_cast<double>(target_um) / quantum_um) * quantum_um
        );
    }

    const double clamped_slave_m =
        std::clamp(slave_opening_m, config_.minimum_opening_m, config_.maximum_opening_m);
    const double opening_error_m = clamped_target_m - clamped_slave_m;
    if (opening_error_m < 0.0)
        opening_boost_active_ = false;
    else if (!opening_boost_active_ &&
             opening_error_m >= config_.opening_boost_start_error_m)
        opening_boost_active_ = true;
    else if (opening_boost_active_ &&
             opening_error_m <= config_.opening_boost_release_error_m)
        opening_boost_active_ = false;

    const double desired_force_n =
        opening_boost_active_ ? config_.opening_boost_force_n : config_.base_force_n;
    const double maximum_force_step_n = config_.force_ramp_n_per_s * delta_time_s;
    current_force_n_ += std::clamp(
        desired_force_n - current_force_n_,
        -maximum_force_step_n,
        maximum_force_step_n
    );
    current_force_n_ = std::clamp(current_force_n_, 0.0, kMaximumFirmwareForceN);

    GripperFollowerOutput output;
    output.target_um = target_um;
    output.force_millinewton = forceToMillinewton(current_force_n_);
    output.target_changed = target_um != previous_target_um_;
    output.opening_boost_active = opening_boost_active_;
    previous_target_um_ = target_um;
    return output;
}

} // namespace gripper_control
} // namespace algorithm
} // namespace piper_teleop
