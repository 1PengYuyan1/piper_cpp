#pragma once

#include <cstdint>
#include <fstream>
#include <string>

#include "piper_teleop/algorithm/gravity_compensation/gravity_compensator.hpp"

namespace piper_teleop
{
namespace infrastructure
{
namespace logging
{

struct BilateralTeleopTelemetrySample
{
    double elapsed_s{0.0};
    algorithm::gravity_compensation::JointVector master_positions_rad{};
    algorithm::gravity_compensation::JointVector slave_positions_rad{};
    algorithm::gravity_compensation::JointVector slave_target_positions_rad{};
    algorithm::gravity_compensation::JointVector master_gripper_model_torque{};
    algorithm::gravity_compensation::JointVector slave_gripper_model_torque{};
    algorithm::gravity_compensation::JointVector master_measured_torque{};
    algorithm::gravity_compensation::JointVector slave_measured_torque{};
    algorithm::gravity_compensation::JointVector estimated_external_torque{};
    algorithm::gravity_compensation::JointVector tracking_force_torque{};
    algorithm::gravity_compensation::JointVector master_feedback_torque{};
    algorithm::gravity_compensation::JointVector master_command_torque{};
    algorithm::gravity_compensation::JointVector slave_feedforward_torque{};
    double master_gripper_opening_m{0.0};
    double slave_gripper_opening_m{0.0};
    int32_t master_gripper_target_um{0};
    double master_gripper_target_force_n{0.0};
    double master_gripper_measured_force_n{0.0};
    double slave_gripper_contact_force_n{0.0};
    bool gripper_haptic_active{false};
    bool gripper_haptic_resisting{false};
    int32_t slave_gripper_target_um{0};
    double slave_gripper_target_force_n{0.0};
    double slave_gripper_measured_force_n{0.0};
    uint8_t master_gripper_status_code{0};
    uint8_t slave_gripper_status_code{0};
    uint8_t master_gripper_mode{0};
    uint8_t slave_gripper_mode{0};
    bool master_gripper_enabled{false};
    bool slave_gripper_enabled{false};
    bool master_gripper_homed{false};
    bool slave_gripper_homed{false};
    bool gripper_opening_boost_active{false};
    bool master_healthy{false};
    bool slave_healthy{false};
};

class BilateralTeleopCsvLogger
{
public:
    explicit BilateralTeleopCsvLogger(const std::string& path);

    void write(const BilateralTeleopTelemetrySample& sample);
    bool isOpen() const { return stream_.is_open(); }

private:
    std::ofstream stream_;
};

} // namespace logging
} // namespace infrastructure
} // namespace piper_teleop
