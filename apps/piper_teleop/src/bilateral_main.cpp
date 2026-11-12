#include <ament_index_cpp/get_package_share_directory.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <exception>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "piper_teleop/algorithm/gravity_compensation/gravity_compensator.hpp"
#include "piper_teleop/application/bilateral_arm_teleoperation.hpp"
#include "piper_teleop/infrastructure/dynamics/kdl_gravity_model.hpp"

namespace
{
std::atomic_bool g_stop_requested{false};

void signalHandler(int)
{
    g_stop_requested.store(true);
}

void printUsage(const char* program)
{
    std::cout
        << "Usage: " << program << " --check | --apply [options]\n\n"
        << "Teleoperation hierarchy:\n"
        << "  master CAN -> software master; slave CAN -> software slave\n\n"
        << "Required mode:\n"
        << "  --check                 Read firmware, state and positions only; no enable or torque\n"
        << "  --apply                 Enable both arms and run bilateral teleoperation\n\n"
        << "CAN and timing:\n"
        << "  --master-can NAME       Master SocketCAN interface (default: can0)\n"
        << "  --slave-can NAME        Slave SocketCAN interface (default: can1)\n"
        << "  --rate-hz VALUE         Control loop frequency (default: 200)\n"
        << "  --duration-s VALUE      Run time; 0 means until Ctrl-C (default: 0)\n"
        << "  --speed-pct VALUE       Firmware MoveM speed percentage (default: 50)\n"
        << "  --calibration-s VALUE   Static force-zero calibration time (default: 1.0)\n\n"
        << "MIT control gains:\n"
        << "  --master-kp VALUE       Hold master at its startup pose; 0 gives free torque control\n"
        << "  --master-kd LIST        Six master damping gains (default: all zero)\n"
        << "  --slave-kp VALUE        Slave position tracking gain (default: 20)\n"
        << "  --slave-kd LIST         Six slave damping gains (default: 1.2,...,0.8)\n"
        << "  --joint-max-torque LIST Six gravity feed-forward limits, N*m\n\n"
        << "Force feedback:\n"
        << "  --feedback-gain VALUE   Current-based external torque gain (default: 0.1)\n"
        << "  --tracking-force-gain V Position-error force gain (default: 0.5)\n"
        << "  --tracking-deadband-deg V Position tracking deadband (default: 0.23 deg)\n"
        << "  --tracking-velocity-deadband V Velocity tracking deadband (default: 0.05 rad/s)\n"
        << "  --tracking-force-filter-alpha V Tracking force filter [0,1] (default: 0.12)\n"
        << "  --feedback-max LIST     Six feedback torque limits, N*m\n"
        << "  --feedback-sign LIST    Six master/slave torque mapping signs\n"
        << "  --deadband LIST         Six external torque deadbands, N*m\n"
        << "  --feedback-filter-alpha Filter coefficient [0,1] (default: 0.08)\n"
        << "  --no-feedback           Disable force feedback while keeping position teleoperation\n\n"
        << "Gripper following:\n"
        << "  --gripper-effort VALUE  Base slave gripper force in N (default: 2.0)\n"
        << "  --gripper-boost-effort V Opening-direction assist force in N (default: 5.0)\n"
        << "  --gripper-rate-hz VALUE Gripper command rate (default: 50)\n"
        << "  --gripper-max-mm VALUE  Full gripper width range (default: 100 mm)\n"
        << "  --gripper-force-feedback-gain V Closing-force to master force gain (default: 2.5)\n"
        << "  --gripper-force-feedback-max V  Maximum closing resistance in N (default: 5.0)\n"
        << "  --gripper-force-deadband V     Contact-force deadband in N (default: 0.35)\n"
        << "  --gripper-force-filter-alpha V Contact-force filter [0,1] (default: 0.35)\n"
        << "  --no-gripper-force-feedback    Keep the master gripper freely backdrivable\n"
        << "  --gripper-sign VALUE    Master-to-slave gripper direction (default: 1.0)\n"
        << "  --gripper-offset-mm V   Slave gripper target offset (default: 0)\n"
        << "  --gripper-relative      Preserve startup opening difference\n"
        << "  --no-gripper-follow     Disable master-to-slave gripper following\n\n"
        << "Motion mapping and dynamics:\n"
        << "  --joint-mapping MODE    absolute or relative (default: absolute)\n"
        << "  --mapping-sign LIST     Six master-to-slave joint signs\n"
        << "  --alignment-tolerance-deg V  Maximum startup joint difference (default: 1.5)\n"
        << "  --align-slave-on-start  Move the slave to the master pose before teleoperation (default)\n"
        << "  --no-align-on-start     Require the operator to align both arms manually\n"
        << "  --align-timeout-s VALUE Maximum startup alignment time (default: 8)\n"
        << "  --max-initial-error-deg V  Refuse larger startup alignment moves (default: 15)\n"
        << "  --gravity X,Y,Z         Gravity vector in the URDF base frame\n"
        << "  --urdf PATH             Override the official Piper URDF\n"
        << "  --no-gripper            Exclude the official gripper from the dynamics model\n\n"
        << "Safety and logging:\n"
        << "  --hold-kp VALUE         Exit/startup MIT hold position gain (default: 10)\n"
        << "  --hold-kd VALUE         Exit/startup MIT hold damping gain (default: 1.0)\n"
        << "  --hold-ms VALUE         Hold duration in milliseconds (default: 500)\n"
        << "  --csv PATH              Write bilateral telemetry CSV\n"
        << "  --help                  Show this help\n";
}

double parseDouble(const std::string& text, const std::string& option)
{
    std::size_t consumed = 0;
    const double value = std::stod(text, &consumed);
    if (consumed != text.size() || !std::isfinite(value))
        throw std::invalid_argument(option + " expects a finite number");
    return value;
}

int parseInt(const std::string& text, const std::string& option)
{
    std::size_t consumed = 0;
    const int value = std::stoi(text, &consumed);
    if (consumed != text.size())
        throw std::invalid_argument(option + " expects an integer");
    return value;
}

std::vector<double> parseValues(
    const std::string& text, std::size_t count, const std::string& option
)
{
    std::vector<double> values;
    std::stringstream stream(text);
    std::string item;
    while (std::getline(stream, item, ','))
        values.push_back(parseDouble(item, option));
    if (values.size() != count)
    {
        throw std::invalid_argument(
            option + " expects exactly " + std::to_string(count) +
            " comma-separated values"
        );
    }
    return values;
}

} // namespace

int main(int argc, char** argv)
{
    bool check_only = false;
    bool apply = false;
    std::string urdf_path;
    piper_teleop::infrastructure::dynamics::GravityVector gravity;
    bool include_gripper = true;

    piper_teleop::application::BilateralTeleopConfig config;
    piper_teleop::algorithm::gravity_compensation::CompensationConfig gravity_config;
    gravity_config.max_abs_torque = {10.0, 10.0, 10.0, 6.0, 6.0, 4.0};
    config.force_feedback_config.gain.fill(0.1);

    try
    {
        for (int i = 1; i < argc; ++i)
        {
            const std::string option = argv[i];
            auto requireValue = [&](const std::string& name) -> std::string
            {
                if (i + 1 >= argc)
                    throw std::invalid_argument(name + " requires a value");
                return argv[++i];
            };

            if (option == "--help" || option == "-h")
            {
                printUsage(argv[0]);
                return 0;
            }
            else if (option == "--check")
                check_only = true;
            else if (option == "--apply")
                apply = true;
            else if (option == "--master-can")
                config.master_can_interface = requireValue(option);
            else if (option == "--slave-can")
                config.slave_can_interface = requireValue(option);
            else if (option == "--rate-hz")
                config.rate_hz = parseDouble(requireValue(option), option);
            else if (option == "--duration-s")
                config.duration_s = parseDouble(requireValue(option), option);
            else if (option == "--speed-pct")
                config.speed_pct = parseInt(requireValue(option), option);
            else if (option == "--calibration-s")
                config.calibration_duration_s = parseDouble(requireValue(option), option);
            else if (option == "--master-kp")
                config.master_kp = parseDouble(requireValue(option), option);
            else if (option == "--master-kd")
            {
                const auto values = parseValues(requireValue(option), 6, option);
                std::copy(values.begin(), values.end(), config.master_kd.begin());
            }
            else if (option == "--slave-kp")
                config.slave_kp = parseDouble(requireValue(option), option);
            else if (option == "--slave-kd")
            {
                const auto values = parseValues(requireValue(option), 6, option);
                std::copy(values.begin(), values.end(), config.slave_kd.begin());
            }
            else if (option == "--joint-max-torque")
            {
                const auto values = parseValues(requireValue(option), 6, option);
                std::copy(values.begin(), values.end(), gravity_config.max_abs_torque.begin());
            }
            else if (option == "--feedback-gain")
                config.force_feedback_config.gain.fill(
                    parseDouble(requireValue(option), option)
                );
            else if (option == "--tracking-force-gain")
                config.tracking_force_config.feedback_scale =
                    parseDouble(requireValue(option), option);
            else if (option == "--tracking-deadband-deg")
                config.tracking_force_config.position_deadband_rad =
                    parseDouble(requireValue(option), option) *
                    3.14159265358979323846 / 180.0;
            else if (option == "--tracking-velocity-deadband")
                config.tracking_force_config.velocity_deadband_rad_s =
                    parseDouble(requireValue(option), option);
            else if (option == "--tracking-force-filter-alpha")
                config.tracking_force_config.filter_alpha =
                    parseDouble(requireValue(option), option);
            else if (option == "--feedback-max")
            {
                const auto values = parseValues(requireValue(option), 6, option);
                std::copy(
                    values.begin(), values.end(),
                    config.force_feedback_config.max_abs_torque.begin()
                );
            }
            else if (option == "--feedback-sign")
            {
                const auto values = parseValues(requireValue(option), 6, option);
                std::copy(
                    values.begin(), values.end(),
                    config.force_feedback_config.sign.begin()
                );
            }
            else if (option == "--deadband")
            {
                const auto values = parseValues(requireValue(option), 6, option);
                std::copy(
                    values.begin(), values.end(),
                    config.force_feedback_config.deadband_nm.begin()
                );
            }
            else if (option == "--feedback-filter-alpha")
                config.force_feedback_config.filter_alpha =
                    parseDouble(requireValue(option), option);
            else if (option == "--no-feedback")
                config.force_feedback_enabled = false;
            else if (option == "--gripper-effort")
            {
                const double force_n = parseDouble(requireValue(option), option);
                if (force_n < 0.0 || force_n > 5.0)
                    throw std::invalid_argument("--gripper-effort must be in [0, 5] N");
                config.gripper_effort_millinewton =
                    static_cast<uint16_t>(std::lround(force_n * 1000.0));
            }
            else if (option == "--gripper-boost-effort")
            {
                const double force_n = parseDouble(requireValue(option), option);
                if (force_n < 0.0 || force_n > 5.0)
                    throw std::invalid_argument(
                        "--gripper-boost-effort must be in [0, 5] N"
                    );
                config.gripper_boost_effort_millinewton =
                    static_cast<uint16_t>(std::lround(force_n * 1000.0));
            }
            else if (option == "--gripper-rate-hz")
                config.gripper_command_rate_hz =
                    parseDouble(requireValue(option), option);
            else if (option == "--gripper-max-mm")
            {
                const double maximum_mm = parseDouble(requireValue(option), option);
                if (maximum_mm < 1.0 || maximum_mm > 100.0)
                    throw std::invalid_argument("--gripper-max-mm must be in [1, 100] mm");
                config.gripper_max_opening_m = maximum_mm * 1.0e-3;
            }
            else if (option == "--gripper-force-feedback-gain")
                config.gripper_haptic_config.force_gain =
                    parseDouble(requireValue(option), option);
            else if (option == "--gripper-force-feedback-max")
            {
                const double force_n = parseDouble(requireValue(option), option);
                if (force_n < 0.0 || force_n > 5.0)
                    throw std::invalid_argument(
                        "--gripper-force-feedback-max must be in [0, 5] N"
                    );
                config.gripper_haptic_config.maximum_force_n = force_n;
            }
            else if (option == "--gripper-force-deadband")
            {
                const double deadband_n = parseDouble(requireValue(option), option);
                if (deadband_n < 0.01 || deadband_n > 5.0)
                    throw std::invalid_argument(
                        "--gripper-force-deadband must be in [0.01, 5] N"
                    );
                config.gripper_haptic_config.contact_force_start_n = deadband_n;
                config.gripper_haptic_config.contact_force_release_n =
                    0.5 * deadband_n;
            }
            else if (option == "--gripper-force-filter-alpha")
                config.gripper_haptic_config.force_filter_alpha =
                    parseDouble(requireValue(option), option);
            else if (option == "--no-gripper-force-feedback")
                config.gripper_force_feedback_enabled = false;
            else if (option == "--gripper-sign")
                config.gripper_follow_sign = parseDouble(requireValue(option), option);
            else if (option == "--gripper-offset-mm")
                config.gripper_offset_m =
                    parseDouble(requireValue(option), option) * 1.0e-3;
            else if (option == "--gripper-relative")
                config.gripper_relative_mapping = true;
            else if (option == "--no-gripper-follow")
                config.gripper_follow_enabled = false;
            else if (option == "--joint-mapping")
            {
                const auto mode = requireValue(option);
                if (mode == "absolute")
                    config.mapper_config.mode =
                        piper_teleop::algorithm::motion_mapping::JointMappingMode::Absolute;
                else if (mode == "relative")
                    config.mapper_config.mode =
                        piper_teleop::algorithm::motion_mapping::JointMappingMode::Relative;
                else
                    throw std::invalid_argument("--joint-mapping expects absolute or relative");
            }
            else if (option == "--mapping-sign")
            {
                const auto values = parseValues(requireValue(option), 6, option);
                std::copy(values.begin(), values.end(), config.mapper_config.sign.begin());
            }
            else if (option == "--alignment-tolerance-deg")
                config.absolute_alignment_tolerance_deg =
                    parseDouble(requireValue(option), option);
            else if (option == "--align-slave-on-start")
                config.align_slave_on_start = true;
            else if (option == "--no-align-on-start")
                config.align_slave_on_start = false;
            else if (option == "--align-timeout-s")
                config.alignment_timeout_s = parseDouble(requireValue(option), option);
            else if (option == "--max-initial-error-deg")
                config.max_initial_alignment_error_deg =
                    parseDouble(requireValue(option), option);
            else if (option == "--gravity")
            {
                const auto values = parseValues(requireValue(option), 3, option);
                gravity = {values[0], values[1], values[2]};
            }
            else if (option == "--urdf")
                urdf_path = requireValue(option);
            else if (option == "--no-gripper")
                include_gripper = false;
            else if (option == "--hold-kp")
                config.hold_kp = parseDouble(requireValue(option), option);
            else if (option == "--hold-kd")
                config.hold_kd = parseDouble(requireValue(option), option);
            else if (option == "--hold-ms")
                config.hold_duration_ms = parseInt(requireValue(option), option);
            else if (option == "--csv")
                config.csv_log_path = requireValue(option);
            else
                throw std::invalid_argument("unknown option: " + option);
        }

        if (check_only == apply)
            throw std::invalid_argument("choose exactly one of --check or --apply");

        if (urdf_path.empty())
        {
            urdf_path =
                ament_index_cpp::get_package_share_directory("piper_description") +
                "/urdf/piper_description.urdf";
        }

        config.with_gripper = include_gripper;
        piper_teleop::application::BilateralArmTeleoperation app(config);
        if (check_only)
            return app.checkHardware(g_stop_requested);

        piper_teleop::infrastructure::dynamics::KdlGravityModel gravity_model(
            urdf_path, "base_link", "link6", gravity, include_gripper
        );
        piper_teleop::algorithm::gravity_compensation::GravityCompensator
            master_compensator(gravity_config);
        piper_teleop::algorithm::gravity_compensation::GravityCompensator
            slave_compensator(gravity_config);

        std::signal(SIGINT, signalHandler);
        std::signal(SIGTERM, signalHandler);
        return app.runHardware(
            master_compensator, slave_compensator, gravity_model, g_stop_requested
        );
    }
    catch (const std::exception& error)
    {
        std::cerr << "piper_bilateral_teleop: " << error.what() << "\n";
        return 1;
    }
}
