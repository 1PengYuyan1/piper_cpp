#include <ament_index_cpp/get_package_share_directory.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <exception>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "piper_teleop/algorithm/gravity_compensation/gravity_compensator.hpp"
#include "piper_teleop/application/single_arm_gravity_compensation.hpp"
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
        << "Usage: " << program << " [options]\n\n"
        << "Default mode is an offline gravity-torque calculation and does not open CAN.\n\n"
        << "Options:\n"
        << "  --urdf PATH            URDF path (default: official piper_description arm URDF)\n"
        << "  --joint-deg LIST       Six dry-run joint angles in degrees (default: 0,0,0,0,0,0)\n"
        << "  --scale VALUE          Global gravity-torque scale (default: 1.0)\n"
        << "  --joint-gain LIST      Six per-joint gains; overrides --scale\n"
        << "  --max-torque VALUE     Per-joint absolute torque limit, N*m (default: 5.0)\n"
        << "  --joint-max-torque LIST Six per-joint limits; overrides --max-torque\n"
        << "  --filter-alpha VALUE   Low-pass coefficient [0,1] (default: 0.2)\n"
        << "  --joint-sign LIST      Six per-joint torque signs (default: 1,1,1,1,1,1)\n"
        << "  --joint-offset LIST    Six per-joint offsets in N*m (default: all zero)\n"
        << "  --joint-friction LIST  Six directional friction compensation torques in N*m\n"
        << "  --friction-velocity-scale V  tanh velocity scale for friction, rad/s (default: 0.05)\n"
        << "  --gravity X,Y,Z        Base-frame gravity vector, m/s^2 (default: 0,0,-9.81)\n"
        << "  --no-gripper           Exclude the official parallel gripper from the model\n"
        << "  --gripper-opening-mm V Dry-run gripper opening in mm (default: 0)\n"
        << "  --apply                Enable hardware mode; default is dry run only\n"
        << "  --can NAME             SocketCAN interface (default: can0)\n"
        << "  --rate-hz VALUE        Hardware loop frequency (default: 200)\n"
        << "  --duration-s VALUE     Hardware run time; 0 means until Ctrl-C (default: 0)\n"
        << "  --speed-pct VALUE      Firmware MoveM speed percentage (default: 50)\n"
        << "  --csv PATH             Write per-cycle hardware telemetry to a CSV file\n"
        << "  --kp VALUE             MIT position gain (default: 0.0)\n"
        << "  --kd VALUE             MIT damping gain (default: 0.0, torque-only mode)\n"
        << "  --joint-kd LIST        Six per-joint damping gains; overrides --kd\n"
        << "  --help                 Show this help\n";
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

std::vector<double> parseSixValues(const std::string& text, const std::string& option)
{
    std::vector<double> values;
    std::stringstream stream(text);
    std::string item;
    while (std::getline(stream, item, ','))
        values.push_back(parseDouble(item, option));
    if (values.size() != 6)
        throw std::invalid_argument(option + " expects exactly six comma-separated values");
    return values;
}

std::vector<double> parseThreeValues(const std::string& text, const std::string& option)
{
    std::vector<double> values;
    std::stringstream stream(text);
    std::string item;
    while (std::getline(stream, item, ','))
        values.push_back(parseDouble(item, option));
    if (values.size() != 3)
        throw std::invalid_argument(option + " expects exactly three comma-separated values");
    return values;
}

void printVector(const std::string& label, const std::array<double, 6>& values)
{
    std::cout << label << "[";
    for (std::size_t i = 0; i < values.size(); ++i)
    {
        if (i != 0)
            std::cout << ", ";
        std::cout << std::fixed << std::setprecision(6) << values[i];
    }
    std::cout << "]\n";
}
} // namespace

int main(int argc, char** argv)
{
    std::string urdf_path;
    std::vector<double> dry_run_joint_deg(6, 0.0);
    bool apply_to_hardware = false;
    double global_scale = 1.0;
    std::vector<double> joint_gain;
    double max_torque = 5.0;
    std::vector<double> joint_max_torque;
    double filter_alpha = 0.2;
    std::vector<double> joint_kd;
    std::vector<double> joint_sign(6, 1.0);
    std::vector<double> joint_offset(6, 0.0);
    std::vector<double> joint_friction(6, 0.0);
    double friction_velocity_scale = 0.05;
    piper_teleop::infrastructure::dynamics::GravityVector gravity;
    bool include_official_gripper = true;
    double dry_run_gripper_opening_mm = 0.0;

    piper_teleop::application::SingleArmGravityCompensationConfig app_config;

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
            else if (option == "--urdf")
                urdf_path = requireValue(option);
            else if (option == "--joint-deg")
                dry_run_joint_deg = parseSixValues(requireValue(option), option);
            else if (option == "--scale")
                global_scale = parseDouble(requireValue(option), option);
            else if (option == "--joint-gain")
                joint_gain = parseSixValues(requireValue(option), option);
            else if (option == "--max-torque")
                max_torque = parseDouble(requireValue(option), option);
            else if (option == "--joint-max-torque")
                joint_max_torque = parseSixValues(requireValue(option), option);
            else if (option == "--filter-alpha")
                filter_alpha = parseDouble(requireValue(option), option);
            else if (option == "--joint-sign")
                joint_sign = parseSixValues(requireValue(option), option);
            else if (option == "--joint-offset")
                joint_offset = parseSixValues(requireValue(option), option);
            else if (option == "--joint-friction")
                joint_friction = parseSixValues(requireValue(option), option);
            else if (option == "--friction-velocity-scale")
                friction_velocity_scale = parseDouble(requireValue(option), option);
            else if (option == "--gravity")
            {
                const auto values = parseThreeValues(requireValue(option), option);
                gravity = {values[0], values[1], values[2]};
            }
            else if (option == "--no-gripper")
                include_official_gripper = false;
            else if (option == "--gripper-opening-mm")
                dry_run_gripper_opening_mm = parseDouble(requireValue(option), option);
            else if (option == "--apply")
                apply_to_hardware = true;
            else if (option == "--can")
                app_config.can_interface = requireValue(option);
            else if (option == "--rate-hz")
                app_config.rate_hz = parseDouble(requireValue(option), option);
            else if (option == "--duration-s")
                app_config.duration_s = parseDouble(requireValue(option), option);
            else if (option == "--speed-pct")
                app_config.speed_pct = parseInt(requireValue(option), option);
            else if (option == "--csv")
                app_config.csv_log_path = requireValue(option);
            else if (option == "--kp")
                app_config.kp = parseDouble(requireValue(option), option);
            else if (option == "--kd")
            {
                const double value = parseDouble(requireValue(option), option);
                app_config.kd.fill(value);
            }
            else if (option == "--joint-kd")
            {
                joint_kd = parseSixValues(requireValue(option), option);
                std::copy(joint_kd.begin(), joint_kd.end(), app_config.kd.begin());
            }
            else
                throw std::invalid_argument("unknown option: " + option);
        }

        if (urdf_path.empty())
        {
            urdf_path =
                ament_index_cpp::get_package_share_directory("piper_description") +
                "/urdf/piper_description.urdf";
        }

        piper_teleop::algorithm::gravity_compensation::CompensationConfig compensation_config;
        compensation_config.gain.fill(global_scale);
        if (!joint_gain.empty())
            std::copy(joint_gain.begin(), joint_gain.end(), compensation_config.gain.begin());
        compensation_config.max_abs_torque.fill(max_torque);
        if (!joint_max_torque.empty())
            std::copy(joint_max_torque.begin(), joint_max_torque.end(), compensation_config.max_abs_torque.begin());
        compensation_config.filter_alpha = filter_alpha;
        for (std::size_t i = 0; i < 6; ++i)
        {
            compensation_config.sign[i] = joint_sign[i];
            compensation_config.offset[i] = joint_offset[i];
            compensation_config.friction_torque[i] = joint_friction[i];
        }
        compensation_config.friction_velocity_scale = friction_velocity_scale;

        piper_teleop::infrastructure::dynamics::KdlGravityModel gravity_model(
            urdf_path, "base_link", "link6", gravity, include_official_gripper
        );
        piper_teleop::algorithm::gravity_compensation::GravityCompensator compensator(compensation_config);

        if (!apply_to_hardware)
        {
            piper_teleop::algorithm::gravity_compensation::JointVector q_rad{};
            for (std::size_t i = 0; i < q_rad.size(); ++i)
                q_rad[i] = dry_run_joint_deg[i] * 3.14159265358979323846 / 180.0;

            piper_teleop::algorithm::gravity_compensation::GravityModelInput model_input;
            model_input.joint_positions_rad = q_rad;
            model_input.gripper_opening_m = dry_run_gripper_opening_mm * 1.0e-3;
            const auto output = compensator.compute(gravity_model, model_input);
            std::cout << "mode: dry-run (CAN is not opened)\n";
            std::cout << "urdf: " << urdf_path << "\n";
            std::cout << "official gripper: " << (include_official_gripper ? "enabled" : "disabled")
                      << ", opening=" << dry_run_gripper_opening_mm << " mm";
            if (include_official_gripper)
                std::cout << ", mass=" << gravity_model.officialGripperMassKg() << " kg";
            std::cout << "\n";
            printVector("joint[deg]:        ", {
                dry_run_joint_deg[0], dry_run_joint_deg[1], dry_run_joint_deg[2],
                dry_run_joint_deg[3], dry_run_joint_deg[4], dry_run_joint_deg[5],
            });
            printVector("model torque[Nm]:  ", output.raw_model_torque);
            printVector("output torque[Nm]: ", output.applied_torque);
            return 0;
        }

        std::signal(SIGINT, signalHandler);
        std::signal(SIGTERM, signalHandler);
        app_config.with_gripper = include_official_gripper;
        piper_teleop::application::SingleArmGravityCompensation app(app_config);
        return app.runHardware(compensator, gravity_model, g_stop_requested);
    }
    catch (const std::exception& error)
    {
        std::cerr << "piper_gravity_compensation: " << error.what() << "\n";
        return 1;
    }
}
