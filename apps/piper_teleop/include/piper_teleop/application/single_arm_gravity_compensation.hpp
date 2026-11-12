#pragma once

#include <array>
#include <atomic>
#include <string>

#include "piper_teleop/algorithm/gravity_compensation/gravity_compensator.hpp"

namespace piper_teleop
{
namespace application
{

struct SingleArmGravityCompensationConfig
{
    std::string can_interface{"can0"};
    double rate_hz{200.0};
    double duration_s{0.0};
    int speed_pct{50};
    double kp{0.0};
    std::array<double, 6> kd{};
    bool with_gripper{true};
    double hold_kp{10.0};
    double hold_kd{1.0};
    int hold_duration_ms{500};
    std::string csv_log_path;
};

class SingleArmGravityCompensation
{
public:
    explicit SingleArmGravityCompensation(SingleArmGravityCompensationConfig config);

    /// 在真实机械臂上运行重力补偿。调用方必须显式选择该模式。
    int runHardware(
        algorithm::gravity_compensation::GravityCompensator& compensator,
        const algorithm::gravity_compensation::GravityTorqueModel& gravity_model,
        const std::atomic_bool& stop_requested
    ) const;

private:
    SingleArmGravityCompensationConfig config_;
};

} // namespace application
} // namespace piper_teleop
