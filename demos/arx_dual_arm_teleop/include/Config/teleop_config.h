#pragma once

#include <array>
#include <cstdint>
#include <string>

namespace teleop {

enum class ArmMode { Both, Right, Left };
enum class EeBackend { Dls, MoveP };

/// 单臂配置：通信端口、基座朝向对齐与夹爪行程映射范围
struct ArmConfig {
    std::string name;
    std::string can_port;
    int udp_port = 15001;

    /// 主臂基座相对从臂基座的对齐欧拉角 (roll, pitch, yaw, deg, sxyz)
    std::array<double, 3> base_align_rpy_deg = {0.0, 0.0, 0.0};

    double gripper_min = 0.0;
    double gripper_max = 3.2;
};

/// 全局末端位姿遥操配置
struct TeleopConfig {
    ArmMode mode = ArmMode::Both;
    EeBackend backend = EeBackend::Dls;

    // 主从同向摆放：视角右臂 can0 (15001)，视角左臂 can1 (15002)
    ArmConfig right{"RIGHT", "can0", 15001};
    ArmConfig left{"LEFT", "can1", 15002};

    int loop_hz = 200;
    int speed_pct = 100;
    double smooth_alpha = 0.90;
    double max_vel_deg_s = 360.0;
    double max_cart_vel_m_s = 0.80;
    double max_cart_rot_deg_s = 240.0;
    double ramp_sec = 0.50;

    double pos_scale = 1.0;
    bool pos_only = false;

    /// 启动/退出自动回归配置（启动微抬避奇异，退出回全收折零位）
    bool home_on_start = true;
    bool home_on_exit = true;
    int home_speed_pct = 25;
    double home_max_vel_deg_s = 60.0;
    double home_timeout_sec = 6.0;
    double settle_sec = 0.30;
    std::array<double, 6> start_pose_deg = {0.0, 45.0, -25.0, 0.0, 20.0, 0.0};
    std::array<double, 6> park_pose_deg = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

    /// PiPER 基坐标系笛卡尔安全工作空间盒 (m)
    std::array<double, 3> ws_min_m = {0.06, -0.55, 0.02};
    std::array<double, 3> ws_max_m = {0.60, 0.55, 0.65};

    int udp_timeout_ms = 200;
    int print_ms = 500;

    bool dry_run = false;
    bool with_gripper = true;
    int32_t gripper_max_um = 70000;
    uint16_t gripper_effort_mN = 1000;
};

/// 解析命令行参数；遇到 -h/--help 时置 show_help=true 并返回 true
bool parseArgs(int argc, char* argv[], TeleopConfig& cfg, bool& show_help);

/// 打印命令行使用帮助
void printUsage(const char* prog);

} // namespace teleop
