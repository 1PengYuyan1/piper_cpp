#include "piper_teleop/application/single_arm_gravity_compensation.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <thread>
#include <utility>

#include "piper_cpp/interface/piper_interface_v2.h"
#include "piper_teleop/infrastructure/logging/gravity_csv_logger.hpp"

namespace piper_teleop
{
namespace application
{

namespace
{
constexpr double kMillidegreeToRad = 0.001 * 3.14159265358979323846 / 180.0;
using Clock = std::chrono::steady_clock;

algorithm::gravity_compensation::JointVector readJointPositionsRad(const piper_cpp::PiperInterfaceV2& piper)
{
    const auto feedback = piper.getArmJointStates();
    if (!feedback.is_healthy)
        throw std::runtime_error("joint feedback is not valid or not healthy");

    return {
        feedback.value.joint_1 * kMillidegreeToRad,
        feedback.value.joint_2 * kMillidegreeToRad,
        feedback.value.joint_3 * kMillidegreeToRad,
        feedback.value.joint_4 * kMillidegreeToRad,
        feedback.value.joint_5 * kMillidegreeToRad,
        feedback.value.joint_6 * kMillidegreeToRad,
    };
}

double readGripperOpeningM(const piper_cpp::PiperInterfaceV2& piper)
{
    const auto feedback = piper.getGripperStates();
    if (!feedback.is_healthy)
        throw std::runtime_error("gripper feedback is not valid or not healthy");

    // 协议单位为 0.001 mm，即 1e-6 m。反馈偶尔会越过机械行程边界，
    // 动力学模型只能接受 URDF 的 [0, 35] mm 范围。
    const double opening_m = static_cast<double>(feedback.value.grippers_angle) * 1.0e-6;
    return std::clamp(opening_m, 0.0, 0.035);
}

void printTorques(
    const algorithm::gravity_compensation::CompensationOutput& output
)
{
    std::cout << "gravity raw[Nm]: [";
    for (std::size_t i = 0; i < algorithm::gravity_compensation::kJointCount; ++i)
    {
        if (i != 0)
            std::cout << ", ";
        std::cout << output.raw_model_torque[i];
    }
    std::cout << "]\n";

    std::cout << "gravity out[Nm]: [";
    for (std::size_t i = 0; i < algorithm::gravity_compensation::kJointCount; ++i)
    {
        if (i != 0)
            std::cout << ", ";
        std::cout << output.applied_torque[i];
        if (output.saturated[i])
            std::cout << "!";
    }
    std::cout << "]\n";
}
} // namespace

SingleArmGravityCompensation::SingleArmGravityCompensation(SingleArmGravityCompensationConfig config)
    : config_(std::move(config))
{
    if (config_.can_interface.empty())
        throw std::invalid_argument("CAN interface cannot be empty");
    if (!std::isfinite(config_.rate_hz) || config_.rate_hz <= 0.0)
        throw std::invalid_argument("rate_hz must be finite and positive");
    if (!std::isfinite(config_.duration_s) || config_.duration_s < 0.0)
        throw std::invalid_argument("duration_s must be finite and non-negative");
    if (config_.speed_pct < 0 || config_.speed_pct > 100)
        throw std::invalid_argument("speed_pct must be in [0, 100]");
    if (!std::isfinite(config_.kp) || std::any_of(
            config_.kd.begin(), config_.kd.end(), [](double value) { return !std::isfinite(value); }
        ))
        throw std::invalid_argument("MIT gains must be finite");
    if (!std::isfinite(config_.hold_kp) || !std::isfinite(config_.hold_kd) ||
        config_.hold_kp < 0.0 || config_.hold_kd < 0.0)
        throw std::invalid_argument("hold MIT gains must be finite and non-negative");
    if (config_.hold_duration_ms < 0)
        throw std::invalid_argument("hold_duration_ms must be non-negative");
}

int SingleArmGravityCompensation::runHardware(
    algorithm::gravity_compensation::GravityCompensator& compensator,
    const algorithm::gravity_compensation::GravityTorqueModel& gravity_model,
    const std::atomic_bool& stop_requested
) const
{
    std::unique_ptr<infrastructure::logging::GravityCsvLogger> csv_logger;
    if (!config_.csv_log_path.empty())
    {
        csv_logger = std::make_unique<infrastructure::logging::GravityCsvLogger>(config_.csv_log_path);
        std::cout << "CSV log: " << config_.csv_log_path << "\n";
    }

    piper_cpp::PiperInterfaceV2 piper(config_.can_interface);
    if (!piper.connectPort(/*can_init=*/true, /*piper_init=*/true, /*start_threads=*/true))
    {
        std::cerr << "failed to open CAN interface " << config_.can_interface << "\n";
        return 1;
    }

    const auto feedback_deadline = Clock::now() + std::chrono::seconds(3);
    while (!piper.getArmJointStates().is_healthy)
    {
        if (Clock::now() >= feedback_deadline)
        {
            std::cerr << "timed out waiting for healthy joint feedback\n";
            return 1;
        }
        if (stop_requested.load())
            return 0;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    auto firmware = piper.getFirmwareVersion();
    const auto firmware_deadline = Clock::now() + std::chrono::seconds(2);
    while (!firmware && Clock::now() < firmware_deadline && !stop_requested.load())
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        firmware = piper.getFirmwareVersion();
    }
    if (firmware)
    {
        std::cout << "Firmware: " << *firmware << "\n";
        if (!piper.configureFirmwareProtocolFromVersion())
            throw std::runtime_error("unrecognized Piper firmware protocol: " + *firmware);
    }
    else
    {
        throw std::runtime_error(
            "firmware version is unavailable; refusing to choose an unverified MIT encoding"
        );
    }

    if (!piper.enableRobot())
    {
        std::cerr << "failed to send the enable command\n";
        return 1;
    }

    const auto enable_deadline = Clock::now() + std::chrono::seconds(5);
    while (!piper.isEnabled())
    {
        if (Clock::now() >= enable_deadline)
        {
            std::cerr << "timed out waiting for all joints to report enabled\n";
            return 1;
        }
        if (stop_requested.load())
            return 0;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    if (!piper.sendMotionCtrl2(
            piper_cpp::CtrlMode::CanCmd, piper_cpp::MoveMode::MoveM,
            static_cast<std::uint8_t>(config_.speed_pct), piper_cpp::MitMode::MIT
        ))
    {
        std::cerr << "failed to select CanCmd / MoveM / MIT mode\n";
        return 1;
    }

    const auto sendHold = [&]()
    {
        try
        {
            const auto hold_positions = readJointPositionsRad(piper);
            const auto hold_end =
                Clock::now() + std::chrono::milliseconds(config_.hold_duration_ms);
            const auto hold_period = std::chrono::milliseconds(10);
            while (Clock::now() < hold_end)
            {
                for (std::size_t i = 0; i < algorithm::gravity_compensation::kJointCount; ++i)
                {
                    piper.controlJointMit(
                        static_cast<std::uint8_t>(i + 1), hold_positions[i], 0.0, config_.hold_kp,
                        config_.hold_kd, 0.0
                    );
                }
                std::this_thread::sleep_for(hold_period);
            }
        }
        catch (const std::exception& error)
        {
            std::cerr << "failed to send the safe MIT hold: " << error.what() << "\n";
        }
    };

    // 避免从使能切换到重力补偿时出现无阻尼的自由下落。
    std::cout << "Applying MIT position hold before gravity compensation...\n";
    sendHold();

    std::cout << "GRAVITY COMPENSATION ACTIVE: can=" << config_.can_interface
              << ", rate=" << config_.rate_hz << " Hz"
              << ", kp=" << config_.kp << ", per-joint kd configured\n";

    const auto start = Clock::now();
    const auto end = config_.duration_s > 0.0
                         ? start + std::chrono::duration_cast<Clock::duration>(
                                       std::chrono::duration<double>(config_.duration_s)
                                   )
                         : Clock::time_point::max();
    const auto period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1.0 / config_.rate_hz)
    );
    auto next_cycle = start;
    auto next_log = start;

    while (!stop_requested.load() && Clock::now() < end)
    {
        try
        {
            const auto joint_positions = readJointPositionsRad(piper);
            const auto high_speed = piper.getArmHighSpeedFeedbacks();
            if (!high_speed.is_valid)
                throw std::runtime_error("high-speed joint feedback is not valid");

            algorithm::gravity_compensation::GravityModelInput input;
            input.joint_positions_rad = joint_positions;
            for (std::size_t i = 0; i < algorithm::gravity_compensation::kJointCount; ++i)
            {
                input.joint_velocities_rad[i] =
                    static_cast<double>(high_speed.value.high_spd_feedbacks[i].motor_speed) * 1.0e-3;
            }
            input.gripper_opening_m = config_.with_gripper ? readGripperOpeningM(piper) : 0.0;
            const auto output = compensator.compute(gravity_model, input);

            // 官方 MIT 示例在每组 JointMitCtrl 前都会重发模式帧。Piper 固件在若干条件下
            // 会退出 MIT 模式并恢复位置控制；每周期刷新可避免 J2/J3 被旧的保持目标拉回。
            if (!piper.sendMotionCtrl2(
                    piper_cpp::CtrlMode::CanCmd, piper_cpp::MoveMode::MoveM,
                    static_cast<std::uint8_t>(config_.speed_pct), piper_cpp::MitMode::MIT
                ))
            {
                std::cerr << "failed to refresh MIT mode\n";
                sendHold();
                return 1;
            }

            for (std::size_t i = 0; i < algorithm::gravity_compensation::kJointCount; ++i)
            {
                if (!piper.controlJointMit(
                        static_cast<std::uint8_t>(i + 1), 0.0, 0.0, config_.kp, config_.kd[i],
                        output.applied_torque[i]
                    ))
                {
                    std::cerr << "failed to send MIT command for joint " << (i + 1) << "\n";
                    sendHold();
                    return 1;
                }
            }

            if (csv_logger)
            {
                infrastructure::logging::GravityTelemetrySample sample;
                sample.elapsed_s =
                    std::chrono::duration<double>(Clock::now() - start).count();
                sample.input = input;
                sample.raw_gravity_torque = output.raw_model_torque;
                sample.friction_compensation_torque = output.friction_compensation_torque;
                sample.commanded_torque = output.applied_torque;
                if (high_speed.is_valid)
                {
                    for (std::size_t i = 0; i < algorithm::gravity_compensation::kJointCount; ++i)
                    {
                        sample.measured_motor_effort[i] =
                            static_cast<double>(high_speed.value.high_spd_feedbacks[i].effort) * 1.0e-3;
                        sample.measured_motor_speed[i] =
                            static_cast<double>(high_speed.value.high_spd_feedbacks[i].motor_speed) * 1.0e-3;
                    }
                }
                sample.enabled = piper.isEnabled();
                sample.healthy = piper.isHealthy();
                csv_logger->write(sample);
            }

            if (Clock::now() >= next_log)
            {
                printTorques(output);
                next_log += std::chrono::seconds(1);
            }
        }
        catch (const std::exception& error)
        {
            std::cerr << "gravity compensation stopped: " << error.what() << "\n";
            sendHold();
            return 1;
        }

        next_cycle += period;
        std::this_thread::sleep_until(next_cycle);
    }

    // 固件会保持最后一帧 MIT 指令，因此退出前必须用位置保持命令覆盖最后的补偿力矩。
    std::cout << "Gravity compensation ending; applying MIT position hold...\n";
    sendHold();
    std::cout << "GRAVITY COMPENSATION ENDED: joints remain enabled under the final MIT hold.\n";
    return 0;
}

} // namespace application
} // namespace piper_teleop
