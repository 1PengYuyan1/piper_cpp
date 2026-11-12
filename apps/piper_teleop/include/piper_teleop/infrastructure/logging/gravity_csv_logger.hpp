#pragma once

#include <fstream>
#include <string>

#include "piper_teleop/algorithm/gravity_compensation/gravity_compensator.hpp"

namespace piper_teleop
{
namespace infrastructure
{
namespace logging
{

struct GravityTelemetrySample
{
    double elapsed_s{0.0};
    algorithm::gravity_compensation::GravityModelInput input;
    algorithm::gravity_compensation::JointVector raw_gravity_torque{};
    algorithm::gravity_compensation::JointVector friction_compensation_torque{};
    algorithm::gravity_compensation::JointVector commanded_torque{};
    algorithm::gravity_compensation::JointVector measured_motor_effort{};
    algorithm::gravity_compensation::JointVector measured_motor_speed{};
    bool enabled{false};
    bool healthy{false};
};

/// 逐周期记录重力补偿测试数据，便于比较不同 scale/sign/offset 参数。
class GravityCsvLogger
{
public:
    explicit GravityCsvLogger(const std::string& path);

    void write(const GravityTelemetrySample& sample);
    bool isOpen() const { return stream_.is_open(); }

private:
    std::ofstream stream_;
};

} // namespace logging
} // namespace infrastructure
} // namespace piper_teleop
