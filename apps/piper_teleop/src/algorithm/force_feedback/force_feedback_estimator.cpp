#include "piper_teleop/algorithm/force_feedback/force_feedback_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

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

void validateVector(const JointVector& values, const char* name, bool non_negative)
{
    for (const double value : values)
    {
        if (!std::isfinite(value))
            throw std::invalid_argument(std::string(name) + " must contain finite values");
        if (non_negative && value < 0.0)
            throw std::invalid_argument(std::string(name) + " must be non-negative");
    }
}
} // namespace

ForceFeedbackEstimator::ForceFeedbackEstimator(ForceFeedbackConfig config) : config_(config)
{
    validateVector(config_.gain, "gain", true);
    validateVector(config_.sign, "sign", false);
    validateVector(config_.deadband_nm, "deadband_nm", true);
    validateVector(config_.max_abs_torque, "max_abs_torque", true);
    for (const double sign : config_.sign)
    {
        if (sign == 0.0)
            throw std::invalid_argument("force feedback sign must be non-zero");
    }
    if (!std::isfinite(config_.filter_alpha) || config_.filter_alpha < 0.0 ||
        config_.filter_alpha > 1.0)
    {
        throw std::invalid_argument("filter_alpha must be in [0, 1]");
    }
    if (config_.calibration_samples == 0)
        calibrated_ = true;
}

ForceFeedbackOutput ForceFeedbackEstimator::compute(
    const JointVector& model_required_torque,
    const JointVector& measured_motor_torque
)
{
    validateVector(model_required_torque, "model_required_torque", false);
    validateVector(measured_motor_torque, "measured_motor_torque", false);

    ForceFeedbackOutput output;
    if (!calibrated_)
    {
        for (std::size_t i = 0; i < kJointCount; ++i)
        {
            // 零外力时，g(q) 与电机保持在位所需力矩之间的残差就是校准偏置。
            calibration_residual_sum_[i] += measured_motor_torque[i] - model_required_torque[i];
        }
        ++calibration_sample_count_;
        if (calibration_sample_count_ >= config_.calibration_samples)
        {
            for (std::size_t i = 0; i < kJointCount; ++i)
            {
                calibration_bias_[i] =
                    calibration_residual_sum_[i] /
                    static_cast<double>(calibration_sample_count_);
            }
            calibrated_ = true;
        }
        output.calibrated = calibrated_;
        return output;
    }

    for (std::size_t i = 0; i < kJointCount; ++i)
    {
        output.raw_external_torque[i] =
            model_required_torque[i] - measured_motor_torque[i] + calibration_bias_[i];

        const double deadband_filtered =
            removeDeadband(output.raw_external_torque[i], config_.deadband_nm[i]);
        filtered_external_torque_[i] +=
            config_.filter_alpha * (deadband_filtered - filtered_external_torque_[i]);
        output.filtered_external_torque[i] = filtered_external_torque_[i];

        const double requested =
            config_.sign[i] * config_.gain[i] * filtered_external_torque_[i];
        output.feedback_torque[i] =
            std::clamp(requested, -config_.max_abs_torque[i], config_.max_abs_torque[i]);
    }
    output.calibrated = true;
    return output;
}

void ForceFeedbackEstimator::reset()
{
    calibration_residual_sum_.fill(0.0);
    calibration_bias_.fill(0.0);
    filtered_external_torque_.fill(0.0);
    calibration_sample_count_ = 0;
    calibrated_ = false;
}

} // namespace force_feedback
} // namespace algorithm
} // namespace piper_teleop
