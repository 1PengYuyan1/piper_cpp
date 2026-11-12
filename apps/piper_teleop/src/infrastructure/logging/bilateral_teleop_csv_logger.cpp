#include "piper_teleop/infrastructure/logging/bilateral_teleop_csv_logger.hpp"

#include <iomanip>
#include <stdexcept>

namespace piper_teleop
{
namespace infrastructure
{
namespace logging
{

namespace
{
void writeHeader(
    std::ostream& stream, const char* prefix,
    const char* suffix
)
{
    for (std::size_t i = 1; i <= algorithm::gravity_compensation::kJointCount; ++i)
        stream << ',' << prefix << i << suffix;
}

template <typename Values>
void writeValues(std::ostream& stream, const Values& values)
{
    for (const double value : values)
        stream << ',' << value;
}
} // namespace

BilateralTeleopCsvLogger::BilateralTeleopCsvLogger(const std::string& path)
    : stream_(path, std::ios::out | std::ios::trunc)
{
    if (!stream_)
        throw std::runtime_error("failed to open CSV log: " + path);

    stream_ << "elapsed_s";
    writeHeader(stream_, "master_q", "_rad");
    writeHeader(stream_, "slave_q", "_rad");
    writeHeader(stream_, "slave_target_q", "_rad");
    writeHeader(stream_, "master_model_tau", "_nm");
    writeHeader(stream_, "slave_model_tau", "_nm");
    writeHeader(stream_, "master_measured_tau", "_nm");
    writeHeader(stream_, "slave_measured_tau", "_nm");
    writeHeader(stream_, "external_estimate_tau", "_nm");
    writeHeader(stream_, "tracking_force_tau", "_nm");
    writeHeader(stream_, "master_feedback_tau", "_nm");
    writeHeader(stream_, "master_command_tau", "_nm");
    writeHeader(stream_, "slave_feedforward_tau", "_nm");
    stream_ << ",master_gripper_m,slave_gripper_m"
            << ",master_gripper_target_um,master_gripper_target_force_n"
            << ",master_gripper_measured_force_n,slave_gripper_contact_force_n"
            << ",gripper_haptic_active,gripper_haptic_resisting,slave_gripper_target_um"
            << ",slave_gripper_target_force_n,slave_gripper_measured_force_n"
            << ",master_gripper_status,slave_gripper_status"
            << ",master_gripper_mode,slave_gripper_mode"
            << ",master_gripper_enabled,slave_gripper_enabled"
            << ",master_gripper_homed,slave_gripper_homed"
            << ",gripper_opening_boost_active"
            << ",master_healthy,slave_healthy\n" << std::setprecision(9);
}

void BilateralTeleopCsvLogger::write(const BilateralTeleopTelemetrySample& sample)
{
    if (!stream_)
        throw std::runtime_error("CSV log stream is not writable");

    stream_ << sample.elapsed_s;
    writeValues(stream_, sample.master_positions_rad);
    writeValues(stream_, sample.slave_positions_rad);
    writeValues(stream_, sample.slave_target_positions_rad);
    writeValues(stream_, sample.master_gripper_model_torque);
    writeValues(stream_, sample.slave_gripper_model_torque);
    writeValues(stream_, sample.master_measured_torque);
    writeValues(stream_, sample.slave_measured_torque);
    writeValues(stream_, sample.estimated_external_torque);
    writeValues(stream_, sample.tracking_force_torque);
    writeValues(stream_, sample.master_feedback_torque);
    writeValues(stream_, sample.master_command_torque);
    writeValues(stream_, sample.slave_feedforward_torque);
    stream_ << ',' << sample.master_gripper_opening_m
            << ',' << sample.slave_gripper_opening_m
            << ',' << sample.master_gripper_target_um
            << ',' << sample.master_gripper_target_force_n
            << ',' << sample.master_gripper_measured_force_n
            << ',' << sample.slave_gripper_contact_force_n
            << ',' << (sample.gripper_haptic_active ? 1 : 0)
            << ',' << (sample.gripper_haptic_resisting ? 1 : 0)
            << ',' << sample.slave_gripper_target_um
            << ',' << sample.slave_gripper_target_force_n
            << ',' << sample.slave_gripper_measured_force_n
            << ',' << static_cast<unsigned int>(sample.master_gripper_status_code)
            << ',' << static_cast<unsigned int>(sample.slave_gripper_status_code)
            << ',' << static_cast<unsigned int>(sample.master_gripper_mode)
            << ',' << static_cast<unsigned int>(sample.slave_gripper_mode)
            << ',' << (sample.master_gripper_enabled ? 1 : 0)
            << ',' << (sample.slave_gripper_enabled ? 1 : 0)
            << ',' << (sample.master_gripper_homed ? 1 : 0)
            << ',' << (sample.slave_gripper_homed ? 1 : 0)
            << ',' << (sample.gripper_opening_boost_active ? 1 : 0)
            << ',' << (sample.master_healthy ? 1 : 0)
            << ',' << (sample.slave_healthy ? 1 : 0) << '\n';
    stream_.flush();
}

} // namespace logging
} // namespace infrastructure
} // namespace piper_teleop
