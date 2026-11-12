#pragma once

#include <cstddef>

#include "piper_teleop/algorithm/gravity_compensation/gravity_compensator.hpp"

namespace piper_teleop
{
namespace algorithm
{
namespace force_feedback
{

using gravity_compensation::JointVector;
using gravity_compensation::kJointCount;

struct ForceFeedbackConfig
{
    /// 从臂估计外力映射到主臂时的比例。
    JointVector gain{0.2, 0.2, 0.2, 0.2, 0.2, 0.2};

    /// 从臂关节坐标到主臂关节坐标的符号。
    JointVector sign{1.0, 1.0, 1.0, 1.0, 1.0, 1.0};

    /// 外力死区，单位 N*m。
    JointVector deadband_nm{0.08, 0.08, 0.08, 0.05, 0.05, 0.05};

    /// 主臂反馈力矩上限，单位 N*m。
    JointVector max_abs_torque{1.5, 2.0, 2.0, 1.0, 1.0, 0.6};

    /// 滤波器系数，0 表示保持旧值，1 表示不使用滤波。
    double filter_alpha{0.08};

    /// 启动自由度为零时的校准周期数。
    std::size_t calibration_samples{200};
};

struct ForceFeedbackOutput
{
    JointVector raw_external_torque{};
    JointVector filtered_external_torque{};
    JointVector feedback_torque{};
    bool calibrated{false};
};

/// 根据从臂“重力模型要求力矩 - 电机实际力矩”估计关节外力，并映射到主臂。
///
/// 公式中不包含主臂位置误差，因此不会产生位置保持力。启动校准用于扣除 URDF 误差、
/// 齿轮摩擦和安装偏差造成的固定残差。
class ForceFeedbackEstimator
{
public:
    explicit ForceFeedbackEstimator(ForceFeedbackConfig config);

    ForceFeedbackOutput compute(
        const JointVector& model_required_torque,
        const JointVector& measured_motor_torque
    );

    void reset();
    std::size_t calibrationSampleCount() const { return calibration_sample_count_; }

private:
    ForceFeedbackConfig config_;
    JointVector calibration_residual_sum_{};
    JointVector calibration_bias_{};
    JointVector filtered_external_torque_{};
    std::size_t calibration_sample_count_{0};
    bool calibrated_{false};
};

} // namespace force_feedback
} // namespace algorithm
} // namespace piper_teleop
