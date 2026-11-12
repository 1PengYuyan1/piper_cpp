#include "piper_teleop/application/bilateral_arm_teleoperation.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <thread>
#include <utility>

#include "piper_cpp/interface/piper_interface_v2.h"
#include "piper_cpp/piper_params.h"
#include "piper_teleop/infrastructure/logging/bilateral_teleop_csv_logger.hpp"

namespace piper_teleop
{
namespace application
{

namespace gravity_compensation = algorithm::gravity_compensation;

namespace
{
using Clock = std::chrono::steady_clock;
using algorithm::gripper_control::GripperFollower;
using algorithm::gripper_control::GripperFollowerConfig;
using algorithm::gripper_control::GripperFollowerOutput;
using algorithm::gripper_control::GripperHapticFeedback;
using algorithm::gripper_control::GripperHapticFeedbackOutput;
using gravity_compensation::JointVector;
using gravity_compensation::kJointCount;

constexpr double kMillidegreeToRad = 0.001 * 3.14159265358979323846 / 180.0;
constexpr double kRadToDegree = 180.0 / 3.14159265358979323846;
constexpr double kTenthDegreeToRad = 0.1 * 3.14159265358979323846 / 180.0;
constexpr double kModelGripperOpeningM = 0.035;

struct ArmFeedback
{
    JointVector positions_rad{};
    JointVector velocities_rad_s{};
    JointVector measured_torque{};
    double gripper_opening_m{0.0};
    double gripper_measured_force_n{0.0};
    uint8_t gripper_status_code{0};
    uint8_t gripper_mode{0};
    bool gripper_enabled{false};
    bool gripper_homed{false};
};

constexpr std::array<std::array<double, 2>, kJointCount> kJointLimitsRad{{
    {-3.1, 3.1},
    {-3.1, 3.1},
    {-3.1, 3.1},
    {-3.1, 3.1},
    {-1.4, 1.4},
    {-3.1, 3.1},
}};

void printVector(const char* label, const JointVector& values)
{
    std::cout << label << '[';
    for (std::size_t i = 0; i < values.size(); ++i)
    {
        if (i != 0)
            std::cout << ", ";
        std::cout << values[i];
    }
    std::cout << "]\n";
}

void printPositionsDeg(const char* label, const JointVector& positions_rad)
{
    JointVector degrees{};
    for (std::size_t i = 0; i < kJointCount; ++i)
        degrees[i] = positions_rad[i] * kRadToDegree;
    printVector(label, degrees);
}

void verifyFirmware(piper_cpp::PiperInterfaceV2& arm, const char* role)
{
    const auto firmware = arm.getFirmwareVersion();
    if (!firmware)
    {
        throw std::runtime_error(
            std::string(role) +
            " firmware version is unavailable; refusing to choose an unverified MIT encoding"
        );
    }
    std::cout << role << " firmware: " << *firmware << "\n";
    if (!arm.configureFirmwareProtocolFromVersion())
        throw std::runtime_error(std::string(role) + " firmware protocol is not recognized");
}

std::optional<std::string> waitForFirmware(
    const piper_cpp::PiperInterfaceV2& arm, const std::atomic_bool& stop_requested
)
{
    const auto deadline = Clock::now() + std::chrono::seconds(2);
    while (Clock::now() < deadline && !stop_requested.load())
    {
        const auto version = arm.getFirmwareVersion();
        if (version)
            return version;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return std::nullopt;
}

void waitForFeedback(
    const piper_cpp::PiperInterfaceV2& arm, const std::atomic_bool& stop_requested,
    const char* role
)
{
    const auto deadline = Clock::now() + std::chrono::seconds(3);
    while (!arm.getArmJointStates().is_healthy)
    {
        if (Clock::now() >= deadline)
            throw std::runtime_error(std::string(role) + " joint feedback timed out");
        if (stop_requested.load())
            throw std::runtime_error("stopped while waiting for feedback");
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

void waitForMitMode(
    const piper_cpp::PiperInterfaceV2& arm, const std::atomic_bool& stop_requested,
    const char* role
)
{
    const auto deadline = Clock::now() + std::chrono::seconds(1);
    while (Clock::now() < deadline)
    {
        const auto status = arm.getArmStatus();
        if (status.is_healthy &&
            status.value.mode_feed ==
                piper_cpp::ArmMsgFeedbackStatusEnum::ModeFeed::MOVE_M)
        {
            return;
        }
        if (stop_requested.load())
            throw std::runtime_error("stopped while verifying MIT mode");
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    throw std::runtime_error(std::string(role) + " firmware did not report MOVE_M");
}

ArmFeedback readFeedback(
    const piper_cpp::PiperInterfaceV2& arm, bool with_gripper, const char* role
)
{
    const auto joints = arm.getArmJointStates();
    if (!joints.is_healthy)
        throw std::runtime_error(std::string(role) + " joint feedback is stale");

    const auto high_speed = arm.getArmHighSpeedFeedbacks();
    if (!high_speed.is_healthy)
        throw std::runtime_error(std::string(role) + " high-speed feedback is stale");

    ArmFeedback feedback;
    feedback.positions_rad = {
        joints.value.joint_1 * kMillidegreeToRad,
        joints.value.joint_2 * kMillidegreeToRad,
        joints.value.joint_3 * kMillidegreeToRad,
        joints.value.joint_4 * kMillidegreeToRad,
        joints.value.joint_5 * kMillidegreeToRad,
        joints.value.joint_6 * kMillidegreeToRad,
    };
    for (std::size_t i = 0; i < kJointCount; ++i)
    {
        feedback.velocities_rad_s[i] =
            static_cast<double>(high_speed.value.high_spd_feedbacks[i].motor_speed) * 1.0e-3;
        feedback.measured_torque[i] =
            static_cast<double>(high_speed.value.high_spd_feedbacks[i].effort) * 1.0e-3;
    }

    if (with_gripper)
    {
        const auto gripper = arm.getGripperStates();
        if (!gripper.is_healthy)
            throw std::runtime_error(std::string(role) + " gripper feedback is stale");
        feedback.gripper_opening_m =
            std::max(0.0, static_cast<double>(gripper.value.grippers_angle) * 1.0e-6);
        feedback.gripper_measured_force_n =
            static_cast<double>(gripper.value.grippers_effort) * 1.0e-3;
        feedback.gripper_status_code = gripper.value.status_code;
        feedback.gripper_mode = gripper.value.mode;
        feedback.gripper_enabled = gripper.value.foc_status.driver_enable_status;
        feedback.gripper_homed = gripper.value.foc_status.homing_status;
    }
    return feedback;
}

void validateStartupPositions(const JointVector& positions, const char* role)
{
    for (std::size_t i = 0; i < kJointCount; ++i)
    {
        if (!std::isfinite(positions[i]) ||
            positions[i] < kJointLimitsRad[i][0] ||
            positions[i] > kJointLimitsRad[i][1])
        {
            throw std::runtime_error(
                std::string(role) + " joint " + std::to_string(i + 1) +
                " is outside the safe startup range"
            );
        }
    }
}

void clampSlaveTargets(JointVector& targets)
{
    for (std::size_t i = 0; i < kJointCount; ++i)
    {
        if (!std::isfinite(targets[i]))
            throw std::runtime_error("non-finite slave target");
        targets[i] = std::clamp(targets[i], kJointLimitsRad[i][0], kJointLimitsRad[i][1]);
    }
}

double absoluteMappingErrorDeg(
    const JointVector& master_positions,
    const JointVector& slave_positions,
    const algorithm::motion_mapping::JointMotionMapperConfig& mapper_config
)
{
    double max_error_deg = 0.0;
    for (std::size_t i = 0; i < kJointCount; ++i)
    {
        const double expected_slave =
            mapper_config.sign[i] * master_positions[i] + mapper_config.offset_rad[i];
        const double error_deg = std::abs(expected_slave - slave_positions[i]) * kRadToDegree;
        if (error_deg > max_error_deg)
            max_error_deg = error_deg;
    }
    return max_error_deg;
}

void validateAbsoluteAlignment(
    const JointVector& master_positions,
    const JointVector& slave_positions,
    const algorithm::motion_mapping::JointMotionMapperConfig& mapper_config,
    double tolerance_deg
)
{
    if (!std::isfinite(tolerance_deg) || tolerance_deg < 0.0)
        throw std::invalid_argument("absolute alignment tolerance must be finite and non-negative");

    const double max_error_deg =
        absoluteMappingErrorDeg(master_positions, slave_positions, mapper_config);
    if (max_error_deg > tolerance_deg)
    {
        std::size_t max_joint = 0;
        double detail = 0.0;
        for (std::size_t i = 0; i < kJointCount; ++i)
        {
            const double expected_slave =
                mapper_config.sign[i] * master_positions[i] + mapper_config.offset_rad[i];
            const double error_deg =
                std::abs(expected_slave - slave_positions[i]) * kRadToDegree;
            if (error_deg > detail)
            {
                detail = error_deg;
                max_joint = i;
            }
        }
        throw std::runtime_error(
            "absolute joint mapping rejected: J" + std::to_string(max_joint + 1) +
            " differs by " + std::to_string(detail) +
            " deg; align both arms or use --joint-mapping relative"
        );
    }
}

bool sendMitCommand(
    piper_cpp::PiperInterfaceV2& arm, int speed_pct,
    const JointVector& positions, const JointVector& velocities,
    double kp, const std::array<double, kJointCount>& kd,
    const JointVector& feedforward_torque
)
{
    if (!arm.sendMotionCtrl2(
            piper_cpp::CtrlMode::CanCmd, piper_cpp::MoveMode::MoveM,
            static_cast<std::uint8_t>(speed_pct), piper_cpp::MitMode::MIT
        ))
    {
        return false;
    }

    for (std::size_t i = 0; i < kJointCount; ++i)
    {
        if (!arm.controlJointMit(
                static_cast<std::uint8_t>(i + 1), positions[i], velocities[i], kp, kd[i],
                feedforward_torque[i]
            ))
        {
            return false;
        }
    }
    return true;
}

void sendPositionHold(
    piper_cpp::PiperInterfaceV2& arm, const JointVector& positions,
    double hold_kp, double hold_kd, std::chrono::milliseconds duration
)
{
    const JointVector zero_velocity{};
    const JointVector zero_torque{};
    const std::array<double, kJointCount> kd = {
        hold_kd, hold_kd, hold_kd, hold_kd, hold_kd, hold_kd
    };
    const auto end = Clock::now() + duration;
    while (Clock::now() < end)
    {
        if (!sendMitCommand(
                arm, 50, positions, zero_velocity, hold_kp, kd, zero_torque
            ))
        {
            throw std::runtime_error("failed to send position hold");
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

void holdBothArms(
    piper_cpp::PiperInterfaceV2& master, piper_cpp::PiperInterfaceV2& slave,
    const BilateralTeleopConfig& config
)
{
    std::optional<JointVector> master_positions;
    std::optional<JointVector> slave_positions;
    try
    {
        master_positions =
            readFeedback(master, config.with_gripper, "master").positions_rad;
    }
    catch (const std::exception& error)
    {
        std::cerr << "master hold feedback unavailable: " << error.what() << "\n";
    }
    try
    {
        slave_positions =
            readFeedback(slave, config.with_gripper, "slave").positions_rad;
    }
    catch (const std::exception& error)
    {
        std::cerr << "slave hold feedback unavailable: " << error.what() << "\n";
    }

    if (master_positions)
    {
        try
        {
            sendPositionHold(
                master, *master_positions, config.hold_kp, config.hold_kd,
                std::chrono::milliseconds(config.hold_duration_ms)
            );
        }
        catch (const std::exception& error)
        {
            std::cerr << "master safe hold failed: " << error.what() << "\n";
        }
    }
    if (slave_positions)
    {
        try
        {
            sendPositionHold(
                slave, *slave_positions, config.hold_kp, config.hold_kd,
                std::chrono::milliseconds(config.hold_duration_ms)
            );
        }
        catch (const std::exception& error)
        {
            std::cerr << "slave safe hold failed: " << error.what() << "\n";
        }
    }
}

void releaseMasterGripper(piper_cpp::PiperInterfaceV2& master)
{
    const auto gripper = master.getGripperStates();
    if (!gripper.is_valid)
        return;
    master.controlGripper(
        std::max(0, gripper.value.grippers_angle), 0,
        piper_cpp::GripperStatusCode::Disable
    );
}

void printCheckState(
    const char* role, const piper_cpp::PiperInterfaceV2& arm, bool with_gripper
)
{
    const auto feedback = readFeedback(arm, with_gripper, role);
    std::cout << role << " enabled: " << (arm.isEnabled() ? "yes" : "no")
              << ", healthy: " << (arm.isHealthy() ? "yes" : "no") << "\n";
    const auto status = arm.getArmStatus();
    if (status.is_healthy)
    {
        std::cout << role << " control mode: "
                  << piper_cpp::ArmMsgFeedbackStatusEnum::toString(status.value.ctrl_mode)
                  << ", motion mode: "
                  << piper_cpp::ArmMsgFeedbackStatusEnum::toString(status.value.mode_feed)
                  << "\n";
    }
    printPositionsDeg(role, feedback.positions_rad);
    const auto gripper = arm.getGripperStates();
    if (gripper.is_healthy)
    {
        std::cout << role << " gripper[mm]: "
                  << gripper.value.grippers_angle * 0.001
                  << ", force[N]: "
                  << gripper.value.grippers_effort * 0.001
                  << ", mode: "
                  << (gripper.value.mode == 1 ? "angle" : "width")
                  << ", status: 0x"
                  << std::hex << static_cast<unsigned int>(gripper.value.status_code)
                  << std::dec
                  << ", enabled: "
                  << (gripper.value.foc_status.driver_enable_status ? "yes" : "no")
                  << ", homed: "
                  << (gripper.value.foc_status.homing_status ? "yes" : "no")
                  << "\n";
    }
    const auto limits = arm.getArmAllMotorAngleLimitMaxSpd();
    if (limits.is_valid)
    {
        JointVector minimum{};
        JointVector maximum{};
        for (std::size_t i = 0; i < kJointCount; ++i)
        {
            minimum[i] = limits.value.motor[i].min_angle_limit * kTenthDegreeToRad;
            maximum[i] = limits.value.motor[i].max_angle_limit * kTenthDegreeToRad;
        }
        printPositionsDeg("firmware min[deg]: ", minimum);
        printPositionsDeg("firmware max[deg]: ", maximum);
    }
}

} // namespace

BilateralArmTeleoperation::BilateralArmTeleoperation(BilateralTeleopConfig config)
    : config_(std::move(config))
{
    if (config_.master_can_interface.empty() || config_.slave_can_interface.empty())
        throw std::invalid_argument("both CAN interfaces must be specified");
    if (config_.master_can_interface == config_.slave_can_interface)
        throw std::invalid_argument("master and slave CAN interfaces must be different");
    if (!std::isfinite(config_.rate_hz) || config_.rate_hz <= 0.0)
        throw std::invalid_argument("rate_hz must be finite and positive");
    if (!std::isfinite(config_.duration_s) || config_.duration_s < 0.0)
        throw std::invalid_argument("duration_s must be finite and non-negative");
    if (config_.speed_pct < 0 || config_.speed_pct > 100)
        throw std::invalid_argument("speed_pct must be in [0, 100]");
    if (!std::isfinite(config_.calibration_duration_s) || config_.calibration_duration_s < 0.0)
        throw std::invalid_argument("calibration_duration_s must be finite and non-negative");
    if (!std::isfinite(config_.gripper_follow_sign) || config_.gripper_follow_sign == 0.0)
        throw std::invalid_argument("gripper_follow_sign must be finite and non-zero");
    if (!std::isfinite(config_.gripper_offset_m))
        throw std::invalid_argument("gripper_offset_m must be finite");
    if (config_.gripper_boost_effort_millinewton < config_.gripper_effort_millinewton)
        throw std::invalid_argument("gripper boost force must not be below base force");
    if (!std::isfinite(config_.gripper_command_rate_hz) ||
        config_.gripper_command_rate_hz <= 0.0)
        throw std::invalid_argument("gripper_command_rate_hz must be finite and positive");
    if (!std::isfinite(config_.gripper_max_opening_m) ||
        config_.gripper_max_opening_m <= 0.0 ||
        config_.gripper_max_opening_m > 0.1)
        throw std::invalid_argument("gripper_max_opening_m must be in (0, 0.1]");
    if (!std::isfinite(config_.absolute_alignment_tolerance_deg) ||
        config_.absolute_alignment_tolerance_deg < 0.0)
    {
        throw std::invalid_argument(
            "absolute_alignment_tolerance_deg must be finite and non-negative"
        );
    }
    if (!std::isfinite(config_.alignment_timeout_s) || config_.alignment_timeout_s <= 0.0)
        throw std::invalid_argument("alignment_timeout_s must be finite and positive");
    if (!std::isfinite(config_.max_initial_alignment_error_deg) ||
        config_.max_initial_alignment_error_deg < 0.0)
    {
        throw std::invalid_argument("max_initial_alignment_error_deg must be non-negative");
    }
}

int BilateralArmTeleoperation::checkHardware(
    const std::atomic_bool& stop_requested
) const
{
    try
    {
        piper_cpp::PiperInterfaceV2 master(config_.master_can_interface);
        piper_cpp::PiperInterfaceV2 slave(config_.slave_can_interface);
        if (!master.connectPort(true, true, true) || !slave.connectPort(true, true, true))
        {
            std::cerr << "failed to open one or both CAN interfaces\n";
            return 1;
        }
        waitForFeedback(master, stop_requested, "master");
        waitForFeedback(slave, stop_requested, "slave");
        if (waitForFirmware(master, stop_requested) && waitForFirmware(slave, stop_requested))
        {
            verifyFirmware(master, "master");
            verifyFirmware(slave, "slave");
        }
        else
        {
            verifyFirmware(master, "master");
            verifyFirmware(slave, "slave");
        }
        // 后台接收线程可能已缓存了配置 V188 前的一帧状态；等待下一帧刷新模式枚举。
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        printCheckState("master", master, config_.with_gripper);
        printCheckState("slave", slave, config_.with_gripper);
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "bilateral check failed: " << error.what() << "\n";
        return 1;
    }
}

int BilateralArmTeleoperation::runHardware(
    gravity_compensation::GravityCompensator& master_compensator,
    gravity_compensation::GravityCompensator& slave_compensator,
    const gravity_compensation::GravityTorqueModel& gravity_model,
    const std::atomic_bool& stop_requested
) const
{
    std::unique_ptr<infrastructure::logging::BilateralTeleopCsvLogger> csv_logger;
    if (!config_.csv_log_path.empty())
    {
        csv_logger =
            std::make_unique<infrastructure::logging::BilateralTeleopCsvLogger>(
                config_.csv_log_path
            );
        std::cout << "CSV log: " << config_.csv_log_path << "\n";
    }

    piper_cpp::PiperInterfaceV2 master(config_.master_can_interface);
    piper_cpp::PiperInterfaceV2 slave(config_.slave_can_interface);
    if (!master.connectPort(true, true, true) || !slave.connectPort(true, true, true))
    {
        std::cerr << "failed to open master/slave CAN interfaces\n";
        return 1;
    }

    try
    {
        waitForFeedback(master, stop_requested, "master");
        waitForFeedback(slave, stop_requested, "slave");
        if (waitForFirmware(master, stop_requested) && waitForFirmware(slave, stop_requested))
        {
            verifyFirmware(master, "master");
            verifyFirmware(slave, "slave");
        }
        else
        {
            verifyFirmware(master, "master");
            verifyFirmware(slave, "slave");
        }

        if (config_.with_gripper)
        {
            const auto max_range_mm = static_cast<uint8_t>(std::lround(
                config_.gripper_max_opening_m * 1.0e3
            ));
            if (!master.setGripperTeachingPendantParam(100, max_range_mm, 1) ||
                !slave.setGripperTeachingPendantParam(100, max_range_mm, 1))
            {
                throw std::runtime_error(
                    "failed to configure the master/slave gripper travel range"
                );
            }
            std::cout << "Gripper width range configured: "
                      << static_cast<unsigned int>(max_range_mm) << " mm\n";
        }

        const auto master_start = readFeedback(master, config_.with_gripper, "master");
        const auto slave_start = readFeedback(slave, config_.with_gripper, "slave");
        validateStartupPositions(master_start.positions_rad, "master");
        validateStartupPositions(slave_start.positions_rad, "slave");
        printPositionsDeg("master start[deg]: ", master_start.positions_rad);
        printPositionsDeg("slave start[deg]:  ", slave_start.positions_rad);
        if (config_.mapper_config.mode ==
            algorithm::motion_mapping::JointMappingMode::Absolute)
        {
            const double initial_error = absoluteMappingErrorDeg(
                master_start.positions_rad, slave_start.positions_rad,
                config_.mapper_config
            );
            if (config_.align_slave_on_start)
            {
                if (initial_error > config_.max_initial_alignment_error_deg)
                {
                    throw std::runtime_error(
                        "initial master/slave difference is " +
                        std::to_string(initial_error) +
                        " deg, larger than the safe auto-alignment limit of " +
                        std::to_string(config_.max_initial_alignment_error_deg) +
                        " deg"
                    );
                }
            }
            else
            {
                validateAbsoluteAlignment(
                    master_start.positions_rad, slave_start.positions_rad,
                    config_.mapper_config, config_.absolute_alignment_tolerance_deg
                );
            }
        }

        if (!master.enableRobot() || !slave.enableRobot())
            throw std::runtime_error("failed to send enable command");

        const auto enable_deadline = Clock::now() + std::chrono::seconds(5);
        while (!master.isEnabled() || !slave.isEnabled())
        {
            if (Clock::now() >= enable_deadline)
                throw std::runtime_error("timed out waiting for both arms to enable");
            if (stop_requested.load())
                throw std::runtime_error("stopped while enabling");
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }

        if (config_.with_gripper && config_.gripper_follow_enabled)
        {
            const auto master_gripper = master.getGripperStates();
            if (master_gripper.is_healthy)
            {
                // 主臂夹爪作为输入手爪使用。释放其位置闭环，避免固件继续保持上一次
                // 目标而妨碍操作者手动开合；从臂夹爪在控制循环中单独 Enable。
                if (!master.controlGripper(
                        master_gripper.value.grippers_angle, 0,
                        piper_cpp::GripperStatusCode::Disable
                    ))
                {
                    std::cerr << "warning: failed to release the master gripper control loop\n";
                }
            }
        }

        std::cout << "Applying two-arm position hold before teleoperation...\n";
        holdBothArms(master, slave, config_);
        waitForMitMode(master, stop_requested, "master");
        waitForMitMode(slave, stop_requested, "slave");

        if (config_.mapper_config.mode ==
                algorithm::motion_mapping::JointMappingMode::Absolute &&
            config_.align_slave_on_start)
        {
            std::cout << "Aligning slave to master pose...\n";
            const auto alignment_start = Clock::now();
            const auto alignment_deadline =
                alignment_start + std::chrono::duration_cast<Clock::duration>(
                                       std::chrono::duration<double>(config_.alignment_timeout_s)
                                   );
            const auto period = std::chrono::duration_cast<Clock::duration>(
                std::chrono::duration<double>(1.0 / config_.rate_hz)
            );
            double last_error_deg = std::numeric_limits<double>::infinity();
            while (!stop_requested.load() && Clock::now() < alignment_deadline)
            {
                const auto cycle_start = Clock::now();
                const auto master_feedback =
                    readFeedback(master, config_.with_gripper, "master");
                const auto slave_feedback =
                    readFeedback(slave, config_.with_gripper, "slave");

                gravity_compensation::GravityModelInput master_input;
                master_input.joint_positions_rad = master_feedback.positions_rad;
                master_input.joint_velocities_rad = master_feedback.velocities_rad_s;
                master_input.gripper_opening_m = std::min(
                    master_feedback.gripper_opening_m, kModelGripperOpeningM
                );
                gravity_compensation::GravityModelInput slave_input;
                slave_input.joint_positions_rad = slave_feedback.positions_rad;
                slave_input.joint_velocities_rad = slave_feedback.velocities_rad_s;
                slave_input.gripper_opening_m = std::min(
                    slave_feedback.gripper_opening_m, kModelGripperOpeningM
                );
                const auto master_gravity =
                    master_compensator.compute(gravity_model, master_input);
                const auto slave_gravity =
                    slave_compensator.compute(gravity_model, slave_input);

                JointVector slave_target{};
                for (std::size_t i = 0; i < kJointCount; ++i)
                {
                    slave_target[i] =
                        config_.mapper_config.sign[i] * master_feedback.positions_rad[i] +
                        config_.mapper_config.offset_rad[i];
                }
                clampSlaveTargets(slave_target);
                last_error_deg = absoluteMappingErrorDeg(
                    master_feedback.positions_rad, slave_feedback.positions_rad,
                    config_.mapper_config
                );
                if (last_error_deg <= config_.absolute_alignment_tolerance_deg)
                    break;

                const JointVector zero_velocity{};
                const std::array<double, kJointCount> hold_kd = {
                    config_.hold_kd, config_.hold_kd, config_.hold_kd,
                    config_.hold_kd, config_.hold_kd, config_.hold_kd
                };
                if (!sendMitCommand(
                        master, config_.speed_pct, master_feedback.positions_rad,
                        zero_velocity, config_.hold_kp, hold_kd,
                        master_gravity.applied_torque
                    ) ||
                    !sendMitCommand(
                        slave, config_.speed_pct, slave_target, zero_velocity,
                        config_.slave_kp, config_.slave_kd,
                        slave_gravity.applied_torque
                    ))
                {
                    throw std::runtime_error("failed to send startup alignment command");
                }
                std::this_thread::sleep_until(cycle_start + period);
            }
            if (last_error_deg > config_.absolute_alignment_tolerance_deg)
            {
                throw std::runtime_error(
                    "timed out aligning slave to master; remaining error " +
                    std::to_string(last_error_deg) + " deg"
                );
            }
            std::cout << "Slave aligned to master, error=" << last_error_deg << " deg\n";
        }

        const auto master_reference = readFeedback(master, config_.with_gripper, "master");
        const auto slave_reference = readFeedback(slave, config_.with_gripper, "slave");
        algorithm::motion_mapping::JointMotionMapper mapper(config_.mapper_config);
        mapper.setReferences(master_reference.positions_rad, slave_reference.positions_rad);

        bool gripper_follow_active = config_.gripper_follow_enabled;
        if (gripper_follow_active)
        {
            if (master_start.gripper_mode != 0 || slave_start.gripper_mode != 0)
            {
                std::cerr
                    << "warning: gripper following requires width mode; detected "
                    << "master_mode=" << static_cast<unsigned int>(master_start.gripper_mode)
                    << ", slave_mode=" << static_cast<unsigned int>(slave_start.gripper_mode)
                    << "; gripper following is disabled\n";
                gripper_follow_active = false;
            }
            const auto slave_gripper = slave.getGripperStates();
            if (gripper_follow_active && !slave_gripper.is_healthy)
            {
                std::cerr
                    << "warning: slave gripper feedback is stale; gripper following is disabled\n";
                gripper_follow_active = false;
            }
            else if (gripper_follow_active &&
                     !slave_gripper.value.foc_status.homing_status)
            {
                // S-V1.7/S-V1.8-2 部分夹爪不会置位 homing_status，但直接发送 Enable
                // 和位置目标仍可工作。保留提示并继续控制，避免把可用夹爪错误禁用。
                std::cerr
                    << "warning: slave gripper reports homing_status=false; "
                       "continuing with direct position control\n";
            }
        }

        auto force_feedback_config = config_.force_feedback_config;
        for (std::size_t i = 0; i < kJointCount; ++i)
        {
            // 外力估计位于从臂关节坐标。若该关节的位置映射方向反转，反馈力矩方向也必须
            // 同步反转；--feedback-sign 只作为额外的逐关节符号修正。
            force_feedback_config.sign[i] *= config_.mapper_config.sign[i];
        }
        force_feedback_config.calibration_samples =
            config_.calibration_duration_s > 0.0
                ? static_cast<std::size_t>(
                      std::ceil(config_.calibration_duration_s * config_.rate_hz)
                  )
                : 0;
        algorithm::force_feedback::ForceFeedbackEstimator force_estimator(
            force_feedback_config
        );
        algorithm::force_feedback::TrackingForceFeedback tracking_force(
            config_.tracking_force_config
        );

        double calibration_elapsed_s = 0.0;
        auto previous_cycle = Clock::now();
        while ((calibration_elapsed_s < config_.calibration_duration_s ||
                force_estimator.calibrationSampleCount() <
                    force_feedback_config.calibration_samples) &&
               !stop_requested.load())
        {
            const auto cycle_start = Clock::now();
            const auto master_feedback =
                readFeedback(master, config_.with_gripper, "master");
            const auto slave_feedback =
                readFeedback(slave, config_.with_gripper, "slave");
            gravity_compensation::GravityModelInput slave_model_input;
            slave_model_input.joint_positions_rad = slave_feedback.positions_rad;
            slave_model_input.joint_velocities_rad = slave_feedback.velocities_rad_s;
            slave_model_input.gripper_opening_m = std::min(
                slave_feedback.gripper_opening_m, kModelGripperOpeningM
            );
            gravity_compensation::GravityModelInput master_model_input;
            master_model_input.joint_positions_rad = master_feedback.positions_rad;
            master_model_input.joint_velocities_rad = master_feedback.velocities_rad_s;
            master_model_input.gripper_opening_m = std::min(
                master_feedback.gripper_opening_m, kModelGripperOpeningM
            );
            const auto master_gravity =
                master_compensator.compute(gravity_model, master_model_input);
            const auto slave_gravity = slave_compensator.compute(gravity_model, slave_model_input);
            force_estimator.compute(slave_gravity.raw_model_torque, slave_feedback.measured_torque);

            const JointVector zero_velocity{};
            const std::array<double, kJointCount> hold_kd = {
                config_.hold_kd, config_.hold_kd, config_.hold_kd,
                config_.hold_kd, config_.hold_kd, config_.hold_kd
            };
            if (!sendMitCommand(
                    master, config_.speed_pct, master_feedback.positions_rad,
                    zero_velocity, config_.hold_kp, hold_kd,
                    master_gravity.applied_torque
                ) ||
                !sendMitCommand(
                    slave, config_.speed_pct, slave_feedback.positions_rad,
                    zero_velocity, config_.hold_kp, hold_kd,
                    slave_gravity.applied_torque
                ))
            {
                throw std::runtime_error("failed to send calibration position hold");
            }

            calibration_elapsed_s +=
                std::chrono::duration<double>(Clock::now() - previous_cycle).count();
            previous_cycle = Clock::now();
            const auto period = std::chrono::duration_cast<Clock::duration>(
                std::chrono::duration<double>(1.0 / config_.rate_hz)
            );
            std::this_thread::sleep_until(
                cycle_start + period
            );
        }

        if (stop_requested.load())
        {
            holdBothArms(master, slave, config_);
            return 0;
        }

        const auto calibrated_reference =
            readFeedback(master, config_.with_gripper, "master");
        const auto calibrated_slave_reference =
            readFeedback(slave, config_.with_gripper, "slave");
        mapper.setReferences(
            calibrated_reference.positions_rad, calibrated_slave_reference.positions_rad
        );
        const JointVector master_position_target =
            config_.master_kp > 0.0 ? calibrated_reference.positions_rad : JointVector{};
        GripperFollowerConfig gripper_follower_config;
        gripper_follower_config.maximum_opening_m = config_.gripper_max_opening_m;
        gripper_follower_config.base_force_n =
            static_cast<double>(config_.gripper_effort_millinewton) * 1.0e-3;
        gripper_follower_config.opening_boost_force_n =
            static_cast<double>(config_.gripper_boost_effort_millinewton) * 1.0e-3;
        GripperFollower gripper_follower(gripper_follower_config);
        gripper_follower.setReferences(
            calibrated_reference.gripper_opening_m,
            calibrated_slave_reference.gripper_opening_m
        );
        GripperHapticFeedback gripper_haptic(config_.gripper_haptic_config);
        gripper_haptic.reset(calibrated_reference.gripper_opening_m);

        std::cout << "BILATERAL TELEOP ACTIVE: master=" << config_.master_can_interface
                  << ", slave=" << config_.slave_can_interface
                  << ", rate=" << config_.rate_hz
                  << " Hz, force feedback="
                  << (config_.force_feedback_enabled ? "enabled" : "disabled") << "\n";

        const auto start = Clock::now();
        const auto end = config_.duration_s > 0.0
                             ? start + std::chrono::duration_cast<Clock::duration>(
                                           std::chrono::duration<double>(config_.duration_s)
                                       )
                             : Clock::time_point::max();
        const auto period = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(1.0 / config_.rate_hz)
        );
        const auto gripper_period = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(1.0 / config_.gripper_command_rate_hz)
        );
        auto next_cycle = start;
        auto next_gripper_command = start;
        auto previous_gripper_command = start - gripper_period;
        auto next_log = start;
        auto previous_time = start;
        GripperFollowerOutput gripper_output;
        gripper_output.target_um = static_cast<int32_t>(std::lround(
            calibrated_reference.gripper_opening_m * 1.0e6
        ));
        gripper_output.force_millinewton = config_.gripper_effort_millinewton;
        GripperHapticFeedbackOutput haptic_output;
        haptic_output.target_um = gripper_output.target_um;

        while (!stop_requested.load() && Clock::now() < end)
        {
            const auto cycle_start = Clock::now();
            const double delta_time_s =
                std::max(1.0e-4, std::chrono::duration<double>(cycle_start - previous_time).count());
            previous_time = cycle_start;

            const auto master_feedback =
                readFeedback(master, config_.with_gripper, "master");
            const auto slave_feedback =
                readFeedback(slave, config_.with_gripper, "slave");

            gravity_compensation::GravityModelInput master_input;
            master_input.joint_positions_rad = master_feedback.positions_rad;
            master_input.joint_velocities_rad = master_feedback.velocities_rad_s;
            master_input.gripper_opening_m = std::min(
                master_feedback.gripper_opening_m, kModelGripperOpeningM
            );

            gravity_compensation::GravityModelInput slave_input;
            slave_input.joint_positions_rad = slave_feedback.positions_rad;
            slave_input.joint_velocities_rad = slave_feedback.velocities_rad_s;
            slave_input.gripper_opening_m = std::min(
                slave_feedback.gripper_opening_m, kModelGripperOpeningM
            );

            const auto master_gravity = master_compensator.compute(gravity_model, master_input);
            const auto slave_gravity = slave_compensator.compute(gravity_model, slave_input);
            auto force_feedback =
                force_estimator.compute(slave_gravity.raw_model_torque, slave_feedback.measured_torque);
            if (!config_.force_feedback_enabled)
                force_feedback.feedback_torque.fill(0.0);

            auto slave_mapping =
                mapper.map(master_feedback.positions_rad, delta_time_s);
            clampSlaveTargets(slave_mapping.target_positions_rad);

            const auto tracking_force_torque = tracking_force.compute(
                slave_mapping.target_positions_rad, slave_feedback.positions_rad,
                slave_mapping.target_velocities_rad_s, slave_feedback.velocities_rad_s,
                config_.slave_kp, config_.slave_kd
            );
            JointVector feedback_torque{};
            for (std::size_t i = 0; i < kJointCount; ++i)
            {
                const double requested =
                    force_feedback.feedback_torque[i] +
                    config_.mapper_config.sign[i] * tracking_force_torque[i];
                feedback_torque[i] = std::clamp(
                    requested,
                    -force_feedback_config.max_abs_torque[i],
                    force_feedback_config.max_abs_torque[i]
                );
                if (!config_.force_feedback_enabled)
                    feedback_torque[i] = 0.0;
            }

            JointVector master_command = master_gravity.applied_torque;
            for (std::size_t i = 0; i < kJointCount; ++i)
            {
                master_command[i] += feedback_torque[i];
                const double limit = master.mitTorqueLimit(i);
                master_command[i] = std::clamp(master_command[i], -limit, limit);
            }

            if (!sendMitCommand(
                    master, config_.speed_pct, master_position_target, JointVector{},
                    config_.master_kp, config_.master_kd, master_command
                ))
            {
                throw std::runtime_error("failed to command master arm");
            }
            if (!sendMitCommand(
                    slave, config_.speed_pct, slave_mapping.target_positions_rad,
                    slave_mapping.target_velocities_rad_s, config_.slave_kp,
                    config_.slave_kd, slave_gravity.applied_torque
                ))
            {
                throw std::runtime_error("failed to command slave arm");
            }

            if (gripper_follow_active && cycle_start >= next_gripper_command)
            {
                const double gripper_delta_time_s = std::clamp(
                    std::chrono::duration<double>(
                        cycle_start - previous_gripper_command
                    ).count(),
                    1.0e-4, 0.2
                );
                previous_gripper_command = cycle_start;
                gripper_output = gripper_follower.update(
                    master_feedback.gripper_opening_m,
                    slave_feedback.gripper_opening_m,
                    gripper_delta_time_s,
                    config_.gripper_follow_sign,
                    config_.gripper_offset_m,
                    config_.gripper_relative_mapping
                );
                if (!slave.controlGripper(
                        gripper_output.target_um, gripper_output.force_millinewton,
                        piper_cpp::GripperStatusCode::Enable
                    ))
                {
                    throw std::runtime_error("failed to command slave gripper");
                }

                if (config_.gripper_force_feedback_enabled)
                {
                    haptic_output = gripper_haptic.update(
                        master_feedback.gripper_opening_m,
                        slave_feedback.gripper_measured_force_n,
                        gripper_delta_time_s
                    );
                    // Enable + force=0 仍会让固件位置环产生明显机械阻力。
                    // 因此无接触时必须真正 Disable，只在接触期间启用触觉位置环。
                    const auto haptic_status =
                        haptic_output.resistance_enabled
                            ? piper_cpp::GripperStatusCode::Enable
                            : piper_cpp::GripperStatusCode::Disable;
                    const auto haptic_target_um =
                        haptic_output.resistance_enabled
                            ? haptic_output.target_um
                            : static_cast<int32_t>(std::lround(
                                  master_feedback.gripper_opening_m * 1.0e6
                              ));
                    const auto haptic_force_millinewton =
                        haptic_output.resistance_enabled
                            ? haptic_output.force_millinewton
                            : 0;
                    if (!master.controlGripper(
                            haptic_target_um, haptic_force_millinewton, haptic_status
                        ))
                    {
                        throw std::runtime_error(
                            "failed to command master gripper force feedback"
                        );
                    }
                }

                next_gripper_command += gripper_period;
                if (next_gripper_command <= cycle_start)
                    next_gripper_command = cycle_start + gripper_period;
            }

            if (csv_logger)
            {
                infrastructure::logging::BilateralTeleopTelemetrySample sample;
                sample.elapsed_s = std::chrono::duration<double>(cycle_start - start).count();
                sample.master_positions_rad = master_feedback.positions_rad;
                sample.slave_positions_rad = slave_feedback.positions_rad;
                sample.slave_target_positions_rad = slave_mapping.target_positions_rad;
                sample.master_gripper_model_torque = master_gravity.raw_model_torque;
                sample.slave_gripper_model_torque = slave_gravity.raw_model_torque;
                sample.master_measured_torque = master_feedback.measured_torque;
                sample.slave_measured_torque = slave_feedback.measured_torque;
                sample.estimated_external_torque = force_feedback.filtered_external_torque;
                sample.tracking_force_torque = tracking_force_torque;
                sample.master_feedback_torque = feedback_torque;
                sample.master_command_torque = master_command;
                sample.slave_feedforward_torque = slave_gravity.applied_torque;
                sample.master_gripper_opening_m = master_feedback.gripper_opening_m;
                sample.slave_gripper_opening_m = slave_feedback.gripper_opening_m;
                sample.master_gripper_target_um = haptic_output.target_um;
                sample.master_gripper_target_force_n =
                    static_cast<double>(haptic_output.force_millinewton) * 1.0e-3;
                sample.master_gripper_measured_force_n =
                    master_feedback.gripper_measured_force_n;
                sample.slave_gripper_contact_force_n = haptic_output.contact_force_n;
                sample.gripper_haptic_active = haptic_output.active;
                sample.gripper_haptic_resisting = haptic_output.resistance_enabled;
                sample.slave_gripper_target_um = gripper_output.target_um;
                sample.slave_gripper_target_force_n =
                    static_cast<double>(gripper_output.force_millinewton) * 1.0e-3;
                sample.slave_gripper_measured_force_n =
                    slave_feedback.gripper_measured_force_n;
                sample.master_gripper_status_code = master_feedback.gripper_status_code;
                sample.slave_gripper_status_code = slave_feedback.gripper_status_code;
                sample.master_gripper_mode = master_feedback.gripper_mode;
                sample.slave_gripper_mode = slave_feedback.gripper_mode;
                sample.master_gripper_enabled = master_feedback.gripper_enabled;
                sample.slave_gripper_enabled = slave_feedback.gripper_enabled;
                sample.master_gripper_homed = master_feedback.gripper_homed;
                sample.slave_gripper_homed = slave_feedback.gripper_homed;
                sample.gripper_opening_boost_active =
                    gripper_output.opening_boost_active;
                sample.master_healthy = master.isHealthy();
                sample.slave_healthy = slave.isHealthy();
                csv_logger->write(sample);
            }

            if (Clock::now() >= next_log)
            {
                std::cout << "slave external[Nm]: ";
                printVector("", force_feedback.filtered_external_torque);
                std::cout << "master feedback[Nm]: ";
                printVector("", feedback_torque);
                std::cout << "gripper contact[N]: "
                          << haptic_output.contact_force_n
                          << ", master haptic[N]: "
                          << haptic_output.force_millinewton * 1.0e-3
                          << ", active: "
                          << (haptic_output.active ? "yes" : "no")
                          << ", resisting-close: "
                          << (haptic_output.resistance_enabled ? "yes" : "no") << "\n";
                next_log += std::chrono::seconds(1);
            }

            next_cycle += period;
            if (Clock::now() > next_cycle + period)
                next_cycle = Clock::now();
            std::this_thread::sleep_until(next_cycle);
        }

        releaseMasterGripper(master);
        std::cout << "Bilateral teleoperation ending; holding both arms...\n";
        holdBothArms(master, slave, config_);
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "bilateral teleoperation stopped: " << error.what() << "\n";
        releaseMasterGripper(master);
        holdBothArms(master, slave, config_);
        return 1;
    }
}

} // namespace application
} // namespace piper_teleop
