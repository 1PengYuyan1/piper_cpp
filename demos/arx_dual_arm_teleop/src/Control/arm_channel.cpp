#include "Control/arm_channel.h"
#include "piper_cpp/can_utils.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <thread>

namespace teleop {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

constexpr std::array<piper_cpp::PiperParamManager::Joint, 6> kJoints = {
    piper_cpp::PiperParamManager::Joint::J1, piper_cpp::PiperParamManager::Joint::J2,
    piper_cpp::PiperParamManager::Joint::J3, piper_cpp::PiperParamManager::Joint::J4,
    piper_cpp::PiperParamManager::Joint::J5, piper_cpp::PiperParamManager::Joint::J6,
};

std::array<double, 6> degToRad6(const std::array<double, 6>& deg) {
    std::array<double, 6> rad{};
    for (int i = 0; i < 6; ++i) rad[i] = deg[i] * kDegToRad;
    return rad;
}

} // namespace

ArmChannel::ArmChannel(const ArmConfig& cfg) : cfg_(cfg) {
    r_align_ = PiperIK::rpyToRot(
        cfg_.base_align_rpy_deg[0] * kDegToRad,
        cfg_.base_align_rpy_deg[1] * kDegToRad,
        cfg_.base_align_rpy_deg[2] * kDegToRad
    );
}

ArmChannel::~ArmChannel() { shutdown(); }

bool ArmChannel::init(const TeleopConfig& gcfg, const std::atomic<int>& stop_count) {
    using namespace piper_cpp;

    if (!udp_.open(cfg_.udp_port)) {
        std::cerr << "[" << cfg_.name << "] UDP bind failed on port " << cfg_.udp_port << "\n";
        return false;
    }

    if (gcfg.dry_run) {
        if (piper_cpp::interfaceIsUp(cfg_.can_port)) {
            piper_ = std::make_unique<PiperInterfaceV2>(cfg_.can_port, false, false);
            if (!piper_->connectPort(false, false, true)) piper_.reset();
        }
        std::cout << "[" << cfg_.name << "] DRY-RUN ready (UDP:" << cfg_.udp_port
                  << ", CAN:" << cfg_.can_port << (piper_ ? " ro" : " offline") << ")\n";
        return true;
    }

    piper_ = std::make_unique<PiperInterfaceV2>(cfg_.can_port);
    if (!piper_->connectPort(true, true, true)) {
        std::cerr << "[" << cfg_.name << "] CAN connect failed on " << cfg_.can_port << "\n";
        return false;
    }

    // 清一次可能残留的驱动器故障位，并在等待期间每 300 ms 重发使能帧（避免单帧丢包导致部分电机未使能）
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    piper_->clearJointError(MotorIndex::AllJoints);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    piper_->enableRobot();

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(8);
    auto next_retry = std::chrono::steady_clock::now() + std::chrono::milliseconds(300);
    while (!piper_->isEnabled()) {
        if (stop_count.load() > 0) return false;
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            std::cerr << "[" << cfg_.name << "] Enable timeout on " << cfg_.can_port;
            const auto fb = piper_->getArmLowSpeedFeedbacks();
            if (fb.is_valid) {
                std::cerr << " (foc_status:";
                for (int j = 0; j < 6; ++j) {
                    std::fprintf(stderr, " J%d=0x%02X", j + 1, fb.value.low_spd_feedbacks[j].foc_status_code);
                }
                std::cerr << ")";
            }
            std::cerr << "\n";
            return false;
        }
        if (now >= next_retry) {
            const auto fb = piper_->getArmLowSpeedFeedbacks();
            if (fb.is_valid) {
                for (int j = 0; j < 6; ++j) {
                    const auto& st = fb.value.low_spd_feedbacks[j].foc_status;
                    if (st.driver_error_status || st.collision_status) {
                        piper_->clearJointError(MotorIndex::AllJoints);
                        break;
                    }
                }
            }
            piper_->enableRobot();
            next_retry = now + std::chrono::milliseconds(300);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    restoreControlMode(gcfg);
    std::cout << "[" << cfg_.name << "] LIVE ready (UDP:" << cfg_.udp_port
              << ", CAN:" << cfg_.can_port
              << ", backend=" << (gcfg.backend == EeBackend::MoveP ? "movep" : "dls")
              << ", speed=" << gcfg.speed_pct << "%)\n";
    return true;
}

bool ArmChannel::prepareJointMove(int speed_pct, const std::atomic<int>& stop_count, int abort_threshold) {
    if (!piper_) return false;

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!readJointsRad(cmd_q_)) {
        if (stop_count.load() >= abort_threshold) return false;
        if (std::chrono::steady_clock::now() >= deadline) {
            std::cerr << "[" << cfg_.name << "] Timeout waiting for joint feedback before homing\n";
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    piper_->sendMotionCtrl2(
        piper_cpp::CtrlMode::CanCmd,
        piper_cpp::MoveMode::MoveJ,
        static_cast<uint8_t>(speed_pct),
        piper_cpp::MitMode::PositionVelocity
    );
    return true;
}

bool ArmChannel::stepJointMoveToward(
    const std::array<double, 6>& target_rad,
    double max_step_rad,
    bool send_gripper,
    bool close_gripper,
    const TeleopConfig& gcfg
) {
    if (!piper_) return true;

    auto& pm = piper_cpp::PiperParamManager::instance();
    std::array<int32_t, 6> cmd_mdeg{};
    double max_cmd_err = 0.0;

    for (int k = 0; k < 6; ++k) {
        const double dq = std::clamp(target_rad[k] - cmd_q_[k], -max_step_rad, max_step_rad);
        cmd_q_[k] = pm.clampJointRad(kJoints[k], cmd_q_[k] + dq);
        max_cmd_err = std::max(max_cmd_err, std::abs(target_rad[k] - cmd_q_[k]));
        cmd_mdeg[k] = static_cast<int32_t>(std::llround(cmd_q_[k] * kRadToDeg * 1000.0));
    }

    piper_->controlJoints(cmd_mdeg[0], cmd_mdeg[1], cmd_mdeg[2], cmd_mdeg[3], cmd_mdeg[4], cmd_mdeg[5]);
    if (close_gripper && gcfg.with_gripper && send_gripper) {
        piper_->controlGripper(0, gcfg.gripper_effort_mN, piper_cpp::GripperStatusCode::Enable);
    }

    std::array<double, 6> fb_q{};
    double max_fb_err = 0.0;
    if (readJointsRad(fb_q)) {
        for (int k = 0; k < 6; ++k) {
            max_fb_err = std::max(max_fb_err, std::abs(target_rad[k] - fb_q[k]));
        }
    }
    return (max_cmd_err < 0.2 * kDegToRad) && (max_fb_err < 2.5 * kDegToRad);
}

void ArmChannel::restoreControlMode(const TeleopConfig& gcfg) {
    if (!piper_) return;
    const auto move_mode = (gcfg.backend == EeBackend::MoveP)
                               ? piper_cpp::MoveMode::MoveP
                               : piper_cpp::MoveMode::MoveJ;
    piper_->sendMotionCtrl2(
        piper_cpp::CtrlMode::CanCmd,
        move_mode,
        static_cast<uint8_t>(gcfg.speed_pct),
        piper_cpp::MitMode::PositionVelocity
    );
}

void ArmChannel::disableMotors() {
    if (!piper_) return;
    piper_->disableRobot();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
    auto next_retry = std::chrono::steady_clock::now() + std::chrono::milliseconds(300);
    while (piper_->isEnabled()) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) break;
        if (now >= next_retry) {
            piper_->disableRobot();
            next_retry = now + std::chrono::milliseconds(300);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    std::cout << "[" << cfg_.name << "] Motors disabled after parking.\n";
}

void ArmChannel::shutdown() {
    if (piper_) {
        piper_->disconnectPort(std::chrono::milliseconds{200});
        piper_.reset();
    }
    udp_.close();
}

void ArmChannel::pollUdp(std::chrono::steady_clock::time_point now, int timeout_ms) {
    if (udp_.recvLatest(pkt_)) {
        has_udp_ = true;
        last_rx_ = now;
    }
    udp_fresh_ = has_udp_ && (now - last_rx_ <= std::chrono::milliseconds(timeout_ms));
}

bool ArmChannel::readJointsRad(std::array<double, 6>& out) const {
    if (!piper_) return false;
    const auto snap = piper_->getArmJointStates();
    if (!snap.is_valid) return false;

    constexpr double kMilliDegToRad = 1e-3 * kDegToRad;
    out = {
        snap.value.joint_1 * kMilliDegToRad, snap.value.joint_2 * kMilliDegToRad,
        snap.value.joint_3 * kMilliDegToRad, snap.value.joint_4 * kMilliDegToRad,
        snap.value.joint_5 * kMilliDegToRad, snap.value.joint_6 * kMilliDegToRad,
    };
    return true;
}

bool ArmChannel::readEndPose(Eigen::Vector3d& pos_m, Eigen::Matrix3d& rot) const {
    if (!piper_) return false;
    const auto snap = piper_->getArmEndPose();
    if (!snap.is_valid) return false;

    constexpr double kUmToM = 1e-6;
    constexpr double kMilliDegToRad = 1e-3 * kDegToRad;
    pos_m = Eigen::Vector3d(snap.value.X_axis * kUmToM,
                            snap.value.Y_axis * kUmToM,
                            snap.value.Z_axis * kUmToM);
    rot = PiperIK::rpyToRot(snap.value.RX_axis * kMilliDegToRad,
                            snap.value.RY_axis * kMilliDegToRad,
                            snap.value.RZ_axis * kMilliDegToRad);
    return true;
}

int32_t ArmChannel::mapGripperUm(double raw, const TeleopConfig& gcfg) const {
    const double ratio = std::clamp((raw - cfg_.gripper_min) / (cfg_.gripper_max - cfg_.gripper_min), 0.0, 1.0);
    const int um = static_cast<int>(std::llround(ratio * gcfg.gripper_max_um));
    return piper_cpp::PiperParamManager::instance().clampGripperMicrometers(um);
}

bool ArmChannel::isMasterSettled(const TeleopConfig& gcfg, std::chrono::steady_clock::time_point now) {
    if (gcfg.settle_sec <= 1e-6) return true;

    const Eigen::Vector3d p_m(pkt_.x, pkt_.y, pkt_.z);
    const Eigen::Matrix3d r_m = PiperIK::rpyToRot(pkt_.roll, pkt_.pitch, pkt_.yaw);

    if (!settle_tracking_) {
        settle_tracking_ = true;
        settle_first_time_ = now;
        settle_start_ = now;
        settle_pos_ = p_m;
        settle_rot_ = r_m;
        return false;
    }

    const double pos_diff = (p_m - settle_pos_).norm();
    const double rot_diff = Eigen::Quaterniond(r_m).angularDistance(Eigen::Quaterniond(settle_rot_));
    if (pos_diff > 0.005 || rot_diff > 2.0 * kDegToRad) {
        settle_pos_ = p_m;
        settle_rot_ = r_m;
        settle_start_ = now;
    }

    const double quiet_s = std::chrono::duration<double>(now - settle_start_).count();
    const double total_s = std::chrono::duration<double>(now - settle_first_time_).count();
    return (quiet_s >= gcfg.settle_sec) || (total_s >= 3.0);
}

bool ArmChannel::tryLatch(const TeleopConfig& gcfg, std::chrono::steady_clock::time_point now) {
    std::array<double, 6> cur_q{};
    const bool have_joints = readJointsRad(cur_q);
    const std::array<double, 6> fallback_q = degToRad6(gcfg.start_pose_deg);

    if (gcfg.backend == EeBackend::MoveP) {
        if (!readEndPose(p_s0_, r_s0_)) {
            if (!gcfg.dry_run) return false;
            cur_q = have_joints ? cur_q : fallback_q;
            ik_.forwardKinematics(cur_q, p_s0_, r_s0_);
        }
        cmd_pos_m_ = p_s0_;
        cmd_rot_ = r_s0_;
    } else {
        if (!have_joints) {
            if (!gcfg.dry_run) return false;
            cur_q = fallback_q;
        }
        ik_.forwardKinematics(cur_q, p_s0_, r_s0_);
        ik_q_ = cur_q;
        filt_q_ = cur_q;
        cmd_q_ = cur_q;
    }

    p_m0_ = Eigen::Vector3d(pkt_.x, pkt_.y, pkt_.z);
    r_m0_ = PiperIK::rpyToRot(pkt_.roll, pkt_.pitch, pkt_.yaw);
    target_pos_m_ = p_s0_;
    target_rot_ = r_s0_;
    latch_time_ = now;
    settle_tracking_ = false;
    state_ = ChannelState::Active;

    std::printf("[%s] Auto-latched reference -> ACTIVE (ramp=%.2fs, slave_xyz=(%+.3f,%+.3f,%+.3f)m)\n",
                cfg_.name.c_str(), gcfg.ramp_sec, p_s0_.x(), p_s0_.y(), p_s0_.z());
    return true;
}

void ArmChannel::step(const TeleopConfig& gcfg, std::chrono::steady_clock::time_point now, bool send_gripper) {
    if (!udp_fresh_) {
        settle_tracking_ = false;
        if (state_ == ChannelState::Active) {
            state_ = ChannelState::Paused;
            std::printf("[%s] UDP timeout -> PAUSED (holding pose)\n", cfg_.name.c_str());
        }
        return;
    }

    if (state_ != ChannelState::Active) {
        if (!isMasterSettled(gcfg, now) || !tryLatch(gcfg, now)) return;
    }

    const double elapsed_s = std::chrono::duration<double>(now - latch_time_).count();
    const double alpha_ramp = (gcfg.ramp_sec > 1e-6) ? std::clamp(elapsed_s / gcfg.ramp_sec, 0.0, 1.0) : 1.0;

    // 末端相对位姿映射：位置按基座对齐与比例缩放，姿态用基坐标系左乘相对旋转消除局部坐标系差异
    const Eigen::Vector3d p_m(pkt_.x, pkt_.y, pkt_.z);
    const Eigen::Matrix3d r_m = PiperIK::rpyToRot(pkt_.roll, pkt_.pitch, pkt_.yaw);
    const Eigen::Vector3d p_delta = gcfg.pos_scale * (r_align_ * (p_m - p_m0_));

    target_pos_m_ = p_s0_ + alpha_ramp * p_delta;
    for (int i = 0; i < 3; ++i) {
        target_pos_m_(i) = std::clamp(target_pos_m_(i), gcfg.ws_min_m[i], gcfg.ws_max_m[i]);
    }

    if (gcfg.pos_only) {
        target_rot_ = r_s0_;
    } else {
        const Eigen::Matrix3d dr_base = r_align_ * (r_m * r_m0_.transpose()) * r_align_.transpose();
        Eigen::Quaterniond q_delta(dr_base);
        if (q_delta.w() < 0.0) q_delta.coeffs() = -q_delta.coeffs();
        const Eigen::Quaterniond q_ramp = Eigen::Quaterniond::Identity().slerp(alpha_ramp, q_delta);
        target_rot_ = q_ramp.toRotationMatrix() * r_s0_;
    }

    if (gcfg.backend == EeBackend::MoveP) {
        stepMoveP(gcfg);
    } else {
        stepDls(gcfg);
    }

    last_grip_um_ = mapGripperUm(pkt_.gripper, gcfg);
    if (!gcfg.dry_run && piper_ && gcfg.with_gripper && send_gripper) {
        piper_->controlGripper(last_grip_um_, gcfg.gripper_effort_mN, piper_cpp::GripperStatusCode::Enable);
    }
}

void ArmChannel::stepDls(const TeleopConfig& gcfg) {
    const IkResult res = ik_.solveDls(ik_q_, target_pos_m_, target_rot_);
    ik_q_ = res.joints_rad;
    ik_pos_err_mm_ = res.pos_err_m * 1000.0;
    ik_rot_err_deg_ = res.rot_err_rad * kRadToDeg;

    auto& pm = piper_cpp::PiperParamManager::instance();
    const double max_step_rad = gcfg.max_vel_deg_s * kDegToRad / gcfg.loop_hz;
    std::array<int32_t, 6> cmd_mdeg{};

    for (int k = 0; k < 6; ++k) {
        filt_q_[k] += gcfg.smooth_alpha * (ik_q_[k] - filt_q_[k]);
        const double dq = std::clamp(filt_q_[k] - cmd_q_[k], -max_step_rad, max_step_rad);
        cmd_q_[k] = pm.clampJointRad(kJoints[k], cmd_q_[k] + dq);
        cmd_mdeg[k] = static_cast<int32_t>(std::llround(cmd_q_[k] * kRadToDeg * 1000.0));
    }

    if (!gcfg.dry_run && piper_) {
        piper_->controlJoints(cmd_mdeg[0], cmd_mdeg[1], cmd_mdeg[2], cmd_mdeg[3], cmd_mdeg[4], cmd_mdeg[5]);
    }
}

void ArmChannel::stepMoveP(const TeleopConfig& gcfg) {
    const double max_dp = gcfg.max_cart_vel_m_s / gcfg.loop_hz;
    Eigen::Vector3d filt_p = cmd_pos_m_ + gcfg.smooth_alpha * (target_pos_m_ - cmd_pos_m_);
    Eigen::Vector3d dp = filt_p - cmd_pos_m_;
    if (dp.norm() > max_dp && dp.norm() > 1e-12) {
        dp *= (max_dp / dp.norm());
    }
    cmd_pos_m_ += dp;

    const double max_dr = gcfg.max_cart_rot_deg_s * kDegToRad / gcfg.loop_hz;
    const Eigen::Quaterniond q_cur(cmd_rot_);
    Eigen::Quaterniond q_tgt(target_rot_);
    if (q_cur.dot(q_tgt) < 0.0) q_tgt.coeffs() = -q_tgt.coeffs();
    Eigen::Quaterniond q_filt = q_cur.slerp(gcfg.smooth_alpha, q_tgt);
    const double ang = q_cur.angularDistance(q_filt);
    if (ang > max_dr && ang > 1e-12) {
        q_filt = q_cur.slerp(max_dr / ang, q_filt);
    }
    cmd_rot_ = q_filt.toRotationMatrix();

    if (!gcfg.dry_run && piper_) {
        const Eigen::Vector3d rpy = PiperIK::rotToRpy(cmd_rot_);
        piper_->controlEndPose(
            static_cast<int32_t>(std::llround(cmd_pos_m_.x() * 1e6)),
            static_cast<int32_t>(std::llround(cmd_pos_m_.y() * 1e6)),
            static_cast<int32_t>(std::llround(cmd_pos_m_.z() * 1e6)),
            static_cast<int32_t>(std::llround(rpy.x() * kRadToDeg * 1000.0)),
            static_cast<int32_t>(std::llround(rpy.y() * kRadToDeg * 1000.0)),
            static_cast<int32_t>(std::llround(rpy.z() * kRadToDeg * 1000.0))
        );
    }
}

void ArmChannel::printStatus(const TeleopConfig& gcfg) const {
    const char* label = "WAIT";
    if (state_ == ChannelState::Paused) label = "PAU";
    else if (state_ == ChannelState::Active) label = gcfg.dry_run ? "DRY" : "ACT";

    std::printf("[%s:%s] ", cfg_.name.c_str(), label);
    if (!udp_fresh_) {
        std::printf("UDP:%d waiting...\n", cfg_.udp_port);
        return;
    }
    if (state_ != ChannelState::Active) {
        std::printf("UDP:%d waiting for master settle...\n", cfg_.udp_port);
        return;
    }

    const Eigen::Vector3d tgt_rpy = PiperIK::rotToRpy(target_rot_);
    std::printf("ARX=(%+.3f,%+.3f,%+.3f)m (%+5.1f,%+5.1f,%+5.1f)d -> TGT=(%+.3f,%+.3f,%+.3f)m (%+5.1f,%+5.1f,%+5.1f)d",
                pkt_.x, pkt_.y, pkt_.z,
                pkt_.roll * kRadToDeg, pkt_.pitch * kRadToDeg, pkt_.yaw * kRadToDeg,
                target_pos_m_.x(), target_pos_m_.y(), target_pos_m_.z(),
                tgt_rpy.x() * kRadToDeg, tgt_rpy.y() * kRadToDeg, tgt_rpy.z() * kRadToDeg);

    if (gcfg.backend == EeBackend::Dls) {
        std::printf(" | ik_err=(%.2fmm,%.2fd)", ik_pos_err_mm_, ik_rot_err_deg_);
    } else {
        std::printf(" | movep");
    }
    std::printf(" grip=%.1fmm\n", last_grip_um_ * 0.001);
}

} // namespace teleop
