#include "Kinematics/piper_ik.h"
#include "piper_cpp/piper_params.h"

#include <algorithm>
#include <cmath>

namespace teleop {

namespace {

constexpr double kPi = 3.14159265358979323846;

Eigen::Matrix<double, 6, 1> solveSvdDls(
    const Eigen::Matrix<double, 6, 6>& jac_w,
    const Eigen::Matrix<double, 6, 1>& err_w,
    const DlsParams& params
) {
    Eigen::JacobiSVD<Eigen::Matrix<double, 6, 6>> svd(jac_w, Eigen::ComputeFullU | Eigen::ComputeFullV);
    const auto& s = svd.singularValues();
    const double sigma_min = s(5);

    double lambda = params.lambda_min;
    if (sigma_min < params.sigma_thresh) {
        const double ratio = sigma_min / params.sigma_thresh;
        const double lmin2 = params.lambda_min * params.lambda_min;
        const double lmax2 = params.lambda_max * params.lambda_max;
        lambda = std::sqrt(lmin2 + (lmax2 - lmin2) * (1.0 - ratio * ratio));
    }
    const double lambda2 = lambda * lambda;

    Eigen::Matrix<double, 6, 1> dq = Eigen::Matrix<double, 6, 1>::Zero();
    const auto& U = svd.matrixU();
    const auto& V = svd.matrixV();
    for (int i = 0; i < 6; ++i) {
        if (s(i) <= 1e-12) continue;
        const double gain = s(i) / (s(i) * s(i) + lambda2);
        dq += (gain * U.col(i).dot(err_w)) * V.col(i);
    }
    return dq;
}

} // namespace

PiperIK::PiperIK(bool dh_offset) {
    a_m_ = {0.0, 0.0, 0.28503, -0.02198, 0.0, 0.0};
    alpha_ = {0.0, -kPi / 2.0, 0.0, kPi / 2.0, -kPi / 2.0, kPi / 2.0};
    d_m_ = {0.123, 0.0, 0.0, 0.25075, 0.0, 0.091};
    if (dh_offset) {
        theta_offset_ = {0.0, -kPi * 172.22 / 180.0, -102.78 / 180.0 * kPi, 0.0, 0.0, 0.0};
    } else {
        theta_offset_ = {0.0, -kPi * 174.22 / 180.0, -100.78 / 180.0 * kPi, 0.0, 0.0, 0.0};
    }

    const auto limits = piper_cpp::PiperParamManager::instance().getPiperParams().joint_limits_rad;
    for (int i = 0; i < 6; ++i) {
        q_min_[i] = limits[i][0];
        q_max_[i] = limits[i][1];
    }
}

Eigen::Matrix4d PiperIK::linkTransform(double alpha, double a_m, double theta, double d_m) {
    const double ca = std::cos(alpha);
    const double sa = std::sin(alpha);
    const double ct = std::cos(theta);
    const double st = std::sin(theta);

    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T(0, 0) = ct;       T(0, 1) = -st;      T(0, 2) = 0.0; T(0, 3) = a_m;
    T(1, 0) = st * ca;  T(1, 1) = ct * ca;  T(1, 2) = -sa; T(1, 3) = -sa * d_m;
    T(2, 0) = st * sa;  T(2, 1) = ct * sa;  T(2, 2) = ca;  T(2, 3) = ca * d_m;
    return T;
}

Eigen::Matrix3d PiperIK::rpyToRot(double roll_rad, double pitch_rad, double yaw_rad) {
    return (Eigen::AngleAxisd(yaw_rad, Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(pitch_rad, Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(roll_rad, Eigen::Vector3d::UnitX()))
        .toRotationMatrix();
}

Eigen::Vector3d PiperIK::rotToRpy(const Eigen::Matrix3d& rot) {
    const double cy = std::hypot(rot(0, 0), rot(1, 0));
    if (cy > 1e-6) {
        return {
            std::atan2(rot(2, 1), rot(2, 2)),
            std::atan2(-rot(2, 0), cy),
            std::atan2(rot(1, 0), rot(0, 0)),
        };
    }
    const double pitch = (rot(2, 0) < 0.0) ? (kPi / 2.0) : (-kPi / 2.0);
    const double sign = (rot(2, 0) < 0.0) ? 1.0 : -1.0;
    return {sign * std::atan2(rot(0, 1), rot(1, 1)), pitch, 0.0};
}

Eigen::Vector3d PiperIK::orientationError(const Eigen::Matrix3d& target_rot, const Eigen::Matrix3d& cur_rot) {
    Eigen::Quaterniond qe(target_rot * cur_rot.transpose());
    if (qe.w() < 0.0) qe.coeffs() = -qe.coeffs();
    const double s = qe.vec().norm();
    if (s > 1e-12) {
        return (2.0 * std::atan2(s, qe.w()) / s) * qe.vec();
    }
    return 2.0 * qe.vec();
}

std::array<double, 6> PiperIK::clampJoints(const std::array<double, 6>& q_rad) const {
    std::array<double, 6> out{};
    for (int i = 0; i < 6; ++i) {
        out[i] = std::clamp(q_rad[i], q_min_[i], q_max_[i]);
    }
    return out;
}

void PiperIK::forwardKinematics(const std::array<double, 6>& q_rad, Eigen::Vector3d& pos_m, Eigen::Matrix3d& rot) const {
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    for (int i = 0; i < 6; ++i) {
        T *= linkTransform(alpha_[i], a_m_[i], q_rad[i] + theta_offset_[i], d_m_[i]);
    }
    pos_m = T.block<3, 1>(0, 3);
    rot = T.block<3, 3>(0, 0);
}

void PiperIK::computeJacobian(
    const std::array<double, 6>& q_rad,
    Eigen::Vector3d& pos_m,
    Eigen::Matrix3d& rot,
    Eigen::Matrix<double, 6, 6>& jac
) const {
    std::array<Eigen::Vector3d, 6> origins;
    std::array<Eigen::Vector3d, 6> z_axes;
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();

    for (int i = 0; i < 6; ++i) {
        T *= linkTransform(alpha_[i], a_m_[i], q_rad[i] + theta_offset_[i], d_m_[i]);
        origins[i] = T.block<3, 1>(0, 3);
        z_axes[i] = T.block<3, 1>(0, 2);
    }

    pos_m = origins[5];
    rot = T.block<3, 3>(0, 0);

    for (int i = 0; i < 6; ++i) {
        jac.block<3, 1>(0, i) = z_axes[i].cross(pos_m - origins[i]);
        jac.block<3, 1>(3, i) = z_axes[i];
    }
}

IkResult PiperIK::solveDls(
    const std::array<double, 6>& q_seed,
    const Eigen::Vector3d& target_pos_m,
    const Eigen::Matrix3d& target_rot,
    const DlsParams& params
) const {
    std::array<double, 6> q = clampJoints(q_seed);
    IkResult res{};

    Eigen::Vector3d cur_pos;
    Eigen::Matrix3d cur_rot;
    Eigen::Matrix<double, 6, 6> jac;
    Eigen::Matrix<double, 6, 6> jac_w;
    Eigen::Matrix<double, 6, 1> err_w;

    for (int iter = 0; iter < params.max_iters; ++iter) {
        computeJacobian(q, cur_pos, cur_rot, jac);

        const Eigen::Vector3d e_pos = target_pos_m - cur_pos;
        const Eigen::Vector3d e_rot = orientationError(target_rot, cur_rot);
        if (e_pos.norm() <= params.pos_tol_m && e_rot.norm() <= params.rot_tol_rad) {
            res.joints_rad = q;
            res.pos_err_m = e_pos.norm();
            res.rot_err_rad = e_rot.norm();
            res.iters = iter;
            res.converged = true;
            return res;
        }

        jac_w.topRows<3>() = jac.topRows<3>();
        jac_w.bottomRows<3>() = params.rot_weight * jac.bottomRows<3>();
        err_w.head<3>() = e_pos;
        err_w.tail<3>() = params.rot_weight * e_rot;

        Eigen::Matrix<double, 6, 1> dq = solveSvdDls(jac_w, err_w, params);

        // 主动集限位投影：若某关节已在边界且仍向超限方向移动，则冻结该列并重求一次
        bool masked = false;
        for (int j = 0; j < 6; ++j) {
            const bool hit_min = (q[j] <= q_min_[j] + 1e-6 && dq(j) < 0.0);
            const bool hit_max = (q[j] >= q_max_[j] - 1e-6 && dq(j) > 0.0);
            if (hit_min || hit_max) {
                jac_w.col(j).setZero();
                masked = true;
            }
        }
        if (masked) {
            dq = solveSvdDls(jac_w, err_w, params);
        }

        const double max_dq = dq.cwiseAbs().maxCoeff();
        if (max_dq > params.max_step_rad) {
            dq *= (params.max_step_rad / max_dq);
        }

        for (int j = 0; j < 6; ++j) {
            q[j] = std::clamp(q[j] + dq(j), q_min_[j], q_max_[j]);
        }
        res.iters = iter + 1;
    }

    forwardKinematics(q, cur_pos, cur_rot);
    res.joints_rad = q;
    res.pos_err_m = (target_pos_m - cur_pos).norm();
    res.rot_err_rad = orientationError(target_rot, cur_rot).norm();
    res.converged = (res.pos_err_m <= params.pos_tol_m && res.rot_err_rad <= params.rot_tol_rad);
    return res;
}

} // namespace teleop
