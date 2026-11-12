#include "piper_teleop/infrastructure/logging/gravity_csv_logger.hpp"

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
template <typename Values>
void writeValues(std::ostream& stream, const Values& values)
{
    for (std::size_t i = 0; i < values.size(); ++i)
    {
        if (i != 0)
            stream << ',';
        stream << values[i];
    }
}
} // namespace

GravityCsvLogger::GravityCsvLogger(const std::string& path)
    : stream_(path, std::ios::out | std::ios::trunc)
{
    if (!stream_)
        throw std::runtime_error("failed to open CSV log: " + path);

    stream_ << "elapsed_s,gripper_opening_m";
    for (std::size_t i = 1; i <= algorithm::gravity_compensation::kJointCount; ++i)
        stream_ << ",q" << i << "_rad";
    for (std::size_t i = 1; i <= algorithm::gravity_compensation::kJointCount; ++i)
        stream_ << ",gravity_raw_j" << i << "_nm";
    for (std::size_t i = 1; i <= algorithm::gravity_compensation::kJointCount; ++i)
        stream_ << ",friction_cmd_j" << i << "_nm";
    for (std::size_t i = 1; i <= algorithm::gravity_compensation::kJointCount; ++i)
        stream_ << ",gravity_cmd_j" << i << "_nm";
    for (std::size_t i = 1; i <= algorithm::gravity_compensation::kJointCount; ++i)
        stream_ << ",motor_effort_j" << i << "_nm";
    for (std::size_t i = 1; i <= algorithm::gravity_compensation::kJointCount; ++i)
        stream_ << ",motor_speed_j" << i << "_rad_s";
    stream_ << ",enabled,healthy\n";
    stream_ << std::setprecision(9);
}

void GravityCsvLogger::write(const GravityTelemetrySample& sample)
{
    if (!stream_)
        throw std::runtime_error("CSV log stream is not writable");

    stream_ << sample.elapsed_s << ',' << sample.input.gripper_opening_m << ',';
    writeValues(stream_, sample.input.joint_positions_rad);
    stream_ << ',';
    writeValues(stream_, sample.raw_gravity_torque);
    stream_ << ',';
    writeValues(stream_, sample.friction_compensation_torque);
    stream_ << ',';
    writeValues(stream_, sample.commanded_torque);
    stream_ << ',';
    writeValues(stream_, sample.measured_motor_effort);
    stream_ << ',';
    writeValues(stream_, sample.measured_motor_speed);
    stream_ << ',' << (sample.enabled ? 1 : 0) << ',' << (sample.healthy ? 1 : 0) << '\n';
    stream_.flush();
}

} // namespace logging
} // namespace infrastructure
} // namespace piper_teleop
