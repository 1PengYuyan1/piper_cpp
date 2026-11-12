#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <string>

#include "piper_teleop/algorithm/force_feedback/force_feedback_estimator.hpp"
#include "piper_teleop/algorithm/force_feedback/tracking_force_feedback.hpp"
#include "piper_teleop/algorithm/gripper_control/gripper_follower.hpp"
#include "piper_teleop/algorithm/gripper_control/gripper_haptic_feedback.hpp"
#include "piper_teleop/algorithm/gravity_compensation/gravity_compensator.hpp"
#include "piper_teleop/algorithm/motion_mapping/joint_motion_mapper.hpp"

namespace piper_teleop
{
namespace application
{

struct BilateralTeleopConfig
{
    std::string master_can_interface{"can0"};
    std::string slave_can_interface{"can1"};

    double rate_hz{200.0};
    double duration_s{0.0};
    int speed_pct{50};

    double master_kp{0.0};
    std::array<double, 6> master_kd{};
    double slave_kp{20.0};
    std::array<double, 6> slave_kd{1.2, 1.2, 1.2, 1.0, 1.0, 0.8};

    double hold_kp{10.0};
    double hold_kd{1.0};
    int hold_duration_ms{500};
    double calibration_duration_s{1.0};

    bool with_gripper{true};
    bool gripper_follow_enabled{true};
    bool gripper_relative_mapping{false};
    double gripper_follow_sign{1.0};
    double gripper_offset_m{0.0};
    uint16_t gripper_effort_millinewton{2000};
    uint16_t gripper_boost_effort_millinewton{5000};
    double gripper_command_rate_hz{50.0};
    double gripper_max_opening_m{0.100};
    bool gripper_force_feedback_enabled{true};
    algorithm::gripper_control::GripperHapticFeedbackConfig gripper_haptic_config;
    bool force_feedback_enabled{true};
    std::string csv_log_path;

    algorithm::motion_mapping::JointMotionMapperConfig mapper_config;
    algorithm::force_feedback::ForceFeedbackConfig force_feedback_config;
    algorithm::force_feedback::TrackingForceFeedbackConfig tracking_force_config;

    /// Absolute 模式启动时允许的最大主从关节差。
    double absolute_alignment_tolerance_deg{1.5};
    bool align_slave_on_start{true};
    double alignment_timeout_s{8.0};
    double max_initial_alignment_error_deg{15.0};
};

class BilateralArmTeleoperation
{
public:
    explicit BilateralArmTeleoperation(BilateralTeleopConfig config);

    /// 只打开两路 CAN 并读取固件、关节角和使能状态，不发送使能或力矩。
    int checkHardware(const std::atomic_bool& stop_requested) const;

    /// 运行双臂相对位置遥操作，并把从臂外力估计反馈给主臂。
    int runHardware(
        algorithm::gravity_compensation::GravityCompensator& master_compensator,
        algorithm::gravity_compensation::GravityCompensator& slave_compensator,
        const algorithm::gravity_compensation::GravityTorqueModel& gravity_model,
        const std::atomic_bool& stop_requested
    ) const;

private:
    BilateralTeleopConfig config_;
};

} // namespace application
} // namespace piper_teleop
