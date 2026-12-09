#include "Control/dual_arm_teleop.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <iostream>
#include <thread>

namespace teleop {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;

} // namespace

DualArmTeleop::DualArmTeleop(const TeleopConfig& cfg) : cfg_(cfg) {
    if (cfg_.mode == ArmMode::Both || cfg_.mode == ArmMode::Right) {
        arms_.push_back(std::make_unique<ArmChannel>(cfg_.right));
    }
    if (cfg_.mode == ArmMode::Both || cfg_.mode == ArmMode::Left) {
        arms_.push_back(std::make_unique<ArmChannel>(cfg_.left));
    }
}

DualArmTeleop::~DualArmTeleop() { shutdown(); }

bool DualArmTeleop::init(const std::atomic<int>& stop_count) {
    for (auto& arm : arms_) {
        if (!arm->init(cfg_, stop_count)) {
            shutdown();
            return false;
        }
    }
    return true;
}

bool DualArmTeleop::moveAllToPose(
    const std::array<double, 6>& target_deg,
    bool close_gripper,
    const std::atomic<int>& stop_count,
    int abort_threshold,
    const char* label
) {
    if (cfg_.dry_run) {
        std::cout << "[HOME] DRY-RUN skipping physical move to " << label << "\n";
        return true;
    }

    std::array<double, 6> target_rad{};
    for (int i = 0; i < 6; ++i) target_rad[i] = target_deg[i] * kDegToRad;

    for (auto& arm : arms_) {
        if (!arm->prepareJointMove(cfg_.home_speed_pct, stop_count, abort_threshold)) {
            return false;
        }
    }

    std::cout << "[HOME] Moving to " << label << " (speed=" << cfg_.home_speed_pct << "%)...\n";
    std::fflush(stdout);

    constexpr int kHomeHz = 100;
    const auto period = std::chrono::milliseconds(1000 / kHomeHz);
    const double max_step_rad = cfg_.home_max_vel_deg_s * kDegToRad / kHomeHz;
    const auto start = std::chrono::steady_clock::now();
    const auto deadline = start + std::chrono::milliseconds(static_cast<int>(cfg_.home_timeout_sec * 1000.0));
    auto next_tick = start;
    uint64_t tick = 0;

    while (stop_count.load() < abort_threshold) {
        const bool send_gripper = (++tick % 2 == 0); // 50 Hz
        bool all_arrived = true;
        for (auto& arm : arms_) {
            if (!arm->stepJointMoveToward(target_rad, max_step_rad, send_gripper, close_gripper, cfg_)) {
                all_arrived = false;
            }
        }
        if (all_arrived) {
            std::cout << "[HOME] Arrived at " << label << ".\n";
            return true;
        }
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            std::cout << "[HOME] Reached timeout for " << label << ".\n";
            return false;
        }
        next_tick += period;
        if (next_tick < now) next_tick = now;
        std::this_thread::sleep_until(next_tick);
    }

    std::cout << "[HOME] Interrupted during move to " << label << ".\n";
    return false;
}

bool DualArmTeleop::homeOnStart(const std::atomic<int>& stop_count) {
    if (!cfg_.home_on_start) return true;
    moveAllToPose(cfg_.start_pose_deg, false, stop_count, 1, "start ready pose");
    if (stop_count.load() > 0) return false;
    for (auto& arm : arms_) {
        arm->restoreControlMode(cfg_);
    }
    return true;
}

bool DualArmTeleop::homeOnExit(const std::atomic<int>& stop_count) {
    if (!cfg_.home_on_exit) return false;
    std::cout << "\n[EXIT] Returning PiPER to park zero pose (press Ctrl+C again to abort immediately)...\n";
    std::fflush(stdout);
    const bool arrived = moveAllToPose(cfg_.park_pose_deg, true, stop_count, 2, "park zero pose");
    if (arrived && !cfg_.dry_run) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        for (auto& arm : arms_) {
            arm->disableMotors();
        }
        return true;
    }
    return false;
}

void DualArmTeleop::update(uint64_t tick) {
    const auto now = std::chrono::steady_clock::now();
    const int grip_div = std::max(1, cfg_.loop_hz / 50);
    const bool send_gripper = (tick % static_cast<uint64_t>(grip_div) == 0);

    for (auto& arm : arms_) {
        arm->pollUdp(now, cfg_.udp_timeout_ms);
        arm->step(cfg_, now, send_gripper);
    }
}

void DualArmTeleop::printStatus() const {
    for (const auto& arm : arms_) {
        arm->printStatus(cfg_);
    }
    std::fflush(stdout);
}

void DualArmTeleop::shutdown() {
    for (auto& arm : arms_) {
        arm->shutdown();
    }
}

} // namespace teleop
