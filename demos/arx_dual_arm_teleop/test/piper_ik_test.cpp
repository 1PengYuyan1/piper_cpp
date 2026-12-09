#include "Kinematics/piper_ik.h"
#include "piper_cpp/fk.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <random>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;

double angularDistanceRad(const Eigen::Matrix3d& a, const Eigen::Matrix3d& b) {
    return Eigen::Quaterniond(a).angularDistance(Eigen::Quaterniond(b));
}

} // namespace

TEST(PiperIkTest, FkMatchesOfficialPiperForwardKinematics) {
    teleop::PiperIK ik(true);
    piper_cpp::PiperForwardKinematics official_fk(0x01);

    // 零位姿核验
    {
        const std::array<double, 6> q0{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        Eigen::Vector3d pos_m;
        Eigen::Matrix3d rot;
        ik.forwardKinematics(q0, pos_m, rot);
        const Eigen::Vector3d rpy = teleop::PiperIK::rotToRpy(rot);
        const auto ref = official_fk.calcFK(q0).back();

        EXPECT_NEAR(pos_m.x() * 1000.0, ref[0], 1e-6);
        EXPECT_NEAR(pos_m.y() * 1000.0, ref[1], 1e-6);
        EXPECT_NEAR(pos_m.z() * 1000.0, ref[2], 1e-6);
        EXPECT_NEAR(rpy.x() * kRadToDeg, ref[3], 1e-4);
        EXPECT_NEAR(rpy.y() * kRadToDeg, ref[4], 1e-4);
        EXPECT_NEAR(rpy.z() * kRadToDeg, ref[5], 1e-4);
    }

    // 50 组随机关节角对比（避开 +-90 deg 欧拉万向锁奇异）
    std::mt19937 rng(42);
    const auto& qmin = ik.qMin();
    const auto& qmax = ik.qMax();
    for (int sample = 0; sample < 50; ++sample) {
        std::array<double, 6> q{};
        for (int j = 0; j < 6; ++j) {
            std::uniform_real_distribution<double> dist(qmin[j] * 0.9, qmax[j] * 0.9);
            q[j] = dist(rng);
        }

        Eigen::Vector3d pos_m;
        Eigen::Matrix3d rot;
        ik.forwardKinematics(q, pos_m, rot);
        const auto ref = official_fk.calcFK(q).back();

        EXPECT_NEAR(pos_m.x() * 1000.0, ref[0], 1e-6);
        EXPECT_NEAR(pos_m.y() * 1000.0, ref[1], 1e-6);
        EXPECT_NEAR(pos_m.z() * 1000.0, ref[2], 1e-6);

        const Eigen::Matrix3d ref_rot = teleop::PiperIK::rpyToRot(
            ref[3] / kRadToDeg, ref[4] / kRadToDeg, ref[5] / kRadToDeg
        );
        EXPECT_LT(angularDistanceRad(rot, ref_rot), 1e-6);
    }
}

TEST(PiperIkTest, JacobianMatchesFiniteDifference) {
    teleop::PiperIK ik(true);
    const std::array<double, 6> q{0.4, 0.9, -1.1, 0.35, -0.45, 0.6};

    Eigen::Vector3d p0;
    Eigen::Matrix3d r0;
    Eigen::Matrix<double, 6, 6> jac;
    ik.computeJacobian(q, p0, r0, jac);

    const double eps = 1e-7;
    for (int col = 0; col < 6; ++col) {
        auto qp = q;
        auto qm = q;
        qp[col] += eps;
        qm[col] -= eps;

        Eigen::Vector3d pp, pm;
        Eigen::Matrix3d rp, rm;
        ik.forwardKinematics(qp, pp, rp);
        ik.forwardKinematics(qm, pm, rm);

        const Eigen::Vector3d dp = (pp - pm) / (2.0 * eps);
        const Eigen::Matrix3d dR = rp * rm.transpose();
        const Eigen::AngleAxisd aa(dR);
        const Eigen::Vector3d dw = (aa.angle() / (2.0 * eps)) * aa.axis();

        EXPECT_NEAR((jac.block<3, 1>(0, col) - dp).norm(), 0.0, 1e-5);
        EXPECT_NEAR((jac.block<3, 1>(3, col) - dw).norm(), 0.0, 1e-5);
    }
}

TEST(PiperIkTest, IkRoundTripAccuracyAndJointLimits) {
    teleop::PiperIK ik(true);
    std::mt19937 rng(123);
    const auto& qmin = ik.qMin();
    const auto& qmax = ik.qMax();

    for (int i = 0; i < 30; ++i) {
        std::array<double, 6> q_true{};
        std::array<double, 6> q_seed{};
        for (int j = 0; j < 6; ++j) {
            std::uniform_real_distribution<double> dist(qmin[j] * 0.75, qmax[j] * 0.75);
            q_true[j] = dist(rng);
            std::uniform_real_distribution<double> noise(-0.20, 0.20);
            q_seed[j] = std::clamp(q_true[j] + noise(rng), qmin[j], qmax[j]);
        }
        // 避开 J5=0 腕部奇异点与 J3=0 伸直奇异点测试精确 6D 往返
        if (std::abs(q_true[4]) < 0.15) q_true[4] = 0.3;
        if (q_true[2] > -0.15) q_true[2] = -0.3;

        Eigen::Vector3d tgt_pos;
        Eigen::Matrix3d tgt_rot;
        ik.forwardKinematics(q_true, tgt_pos, tgt_rot);

        const auto res = ik.solveDls(q_seed, tgt_pos, tgt_rot);
        EXPECT_TRUE(res.converged);
        EXPECT_LT(res.pos_err_m, 1e-4);     // < 0.1 mm
        EXPECT_LT(res.rot_err_rad, 1.8e-3); // < 0.1 deg

        for (int j = 0; j < 6; ++j) {
            EXPECT_GE(res.joints_rad[j], qmin[j] - 1e-9);
            EXPECT_LE(res.joints_rad[j], qmax[j] + 1e-9);
        }
    }
}

TEST(PiperIkTest, Continuous200HzTrajectoryHasNoElbowFlipOrJump) {
    teleop::PiperIK ik(true);
    std::array<double, 6> q_seed{0.0, 0.85, -1.05, 0.0, 0.45, 0.0};

    Eigen::Vector3d p0;
    Eigen::Matrix3d r0;
    ik.forwardKinematics(q_seed, p0, r0);

    std::array<double, 6> prev_q = q_seed;
    double max_joint_jump_rad = 0.0;

    // 模拟 200 Hz 下持续 2 秒的三维画圆 + 姿态摆动轨迹
    for (int step = 0; step < 400; ++step) {
        const double t = step / 200.0;
        const Eigen::Vector3d offset(
            0.05 * std::sin(2.0 * kPi * 0.5 * t),
            0.07 * std::sin(2.0 * kPi * 0.5 * t),
            0.04 * (1.0 - std::cos(2.0 * kPi * 0.5 * t))
        );
        const Eigen::Matrix3d d_rot = teleop::PiperIK::rpyToRot(
            0.25 * std::sin(2.0 * kPi * 0.5 * t),
            0.20 * std::sin(2.0 * kPi * 0.25 * t),
            0.30 * std::sin(2.0 * kPi * 0.5 * t)
        );

        const auto res = ik.solveDls(prev_q, p0 + offset, d_rot * r0);
        EXPECT_LT(res.pos_err_m, 2e-4);
        EXPECT_LT(res.rot_err_rad, 3e-3);

        for (int j = 0; j < 6; ++j) {
            max_joint_jump_rad = std::max(max_joint_jump_rad, std::abs(res.joints_rad[j] - prev_q[j]));
        }
        prev_q = res.joints_rad;
    }

    EXPECT_LT(max_joint_jump_rad * kRadToDeg, 3.0);
}

TEST(PiperIkTest, OutOfReachAndWristSingularityRemainSmoothAndBounded) {
    teleop::PiperIK ik(true);
    const auto& qmin = ik.qMin();
    const auto& qmax = ik.qMax();

    // 1. 直接穿过 J5=0 腕部奇异点轨迹，验证无奇异跳变
    {
        std::array<double, 6> q{0.0, 0.9, -1.1, 0.0, -0.25, 0.0};
        Eigen::Vector3d p0;
        Eigen::Matrix3d r0;
        ik.forwardKinematics(q, p0, r0);

        for (int step = 1; step <= 100; ++step) {
            const double pitch_delta = 0.50 * (step / 100.0); // 穿过 q5=0 到达 +0.25
            const Eigen::Matrix3d tgt_r = teleop::PiperIK::rpyToRot(0.0, pitch_delta, 0.0) * r0;
            const auto res = ik.solveDls(q, p0, tgt_r);
            EXPECT_TRUE(res.converged);
            for (int j = 0; j < 6; ++j) {
                EXPECT_LT(std::abs(res.joints_rad[j] - q[j]) * kRadToDeg, 2.0);
            }
            q = res.joints_rad;
        }
    }

    // 2. 从 J5=0 起步向前伸出至工作空间之外（+0.45 m），再拉回原位，验证不翻肘且能精确恢复
    std::array<double, 6> q{0.0, 0.8, -0.8, 0.0, 0.0, 0.0};
    Eigen::Vector3d p0;
    Eigen::Matrix3d r0;
    ik.forwardKinematics(q, p0, r0);

    double final_pos_err_m = 0.0;
    for (int step = 0; step <= 400; ++step) {
        const double s = (step <= 200) ? (step / 200.0) : ((400 - step) / 200.0);
        const Eigen::Vector3d target_p = p0 + Eigen::Vector3d(0.45 * s, 0.0, 0.0);
        const auto res = ik.solveDls(q, target_p, r0);

        for (int j = 0; j < 6; ++j) {
            EXPECT_TRUE(std::isfinite(res.joints_rad[j]));
            EXPECT_GE(res.joints_rad[j], qmin[j] - 1e-9);
            EXPECT_LE(res.joints_rad[j], qmax[j] + 1e-9);
        }
        EXPECT_LE(res.joints_rad[2], 0.0); // 保持同一肘部构型，不翻肘
        q = res.joints_rad;
        final_pos_err_m = res.pos_err_m;
    }
    EXPECT_LT(final_pos_err_m, 2e-4);
}

TEST(PiperIkTest, BaseFrameRelativeRotationCancelsDifferentToolFrames) {
    // 验证：即使主从臂初始末端姿态 r_m0 != r_s0，基坐标系左乘也能保证旋转轴一致
    const Eigen::Matrix3d r_align = Eigen::Matrix3d::Identity();
    const Eigen::Matrix3d r_m0 = teleop::PiperIK::rpyToRot(kPi, 0.2, 0.0);
    const Eigen::Matrix3d r_s0 = teleop::PiperIK::rpyToRot(0.0, 85.0 / kRadToDeg, 0.0);

    // 主臂在基坐标系下绕世界 Z 轴旋转 +30 deg
    const Eigen::Matrix3d world_rot_z = teleop::PiperIK::rpyToRot(0.0, 0.0, 30.0 / kRadToDeg);
    const Eigen::Matrix3d r_m = world_rot_z * r_m0;

    const Eigen::Matrix3d dr_base = r_align * (r_m * r_m0.transpose()) * r_align.transpose();
    const Eigen::Matrix3d r_target = dr_base * r_s0;

    EXPECT_LT(angularDistanceRad(r_target, world_rot_z * r_s0), 1e-12);
}
