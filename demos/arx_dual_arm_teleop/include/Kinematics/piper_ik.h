#pragma once

#include <Eigen/Dense>

#include <array>

namespace teleop {

/// 阻尼最小二乘逆运动学 (DLS-IK) 求解参数
struct DlsParams {
    int max_iters = 32;
    double pos_tol_m = 1e-4;
    double rot_tol_rad = 1e-3;
    double rot_weight = 0.35;
    double lambda_min = 1e-3;
    double lambda_max = 0.08;
    double sigma_thresh = 0.012;
    double max_step_rad = 0.25;
};

/// 单次 IK 求解输出
struct IkResult {
    std::array<double, 6> joints_rad{};
    double pos_err_m = 0.0;
    double rot_err_rad = 0.0;
    int iters = 0;
    bool converged = false;
};

/// 与 piper_cpp/fk.h 同源 DH 参数的正/逆运动学求解器（位置单位 m，角度单位 rad）
class PiperIK {
public:
    explicit PiperIK(bool dh_offset = true);

    /// sxyz 外旋欧拉角 (roll, pitch, yaw, rad) -> 旋转矩阵
    static Eigen::Matrix3d rpyToRot(double roll_rad, double pitch_rad, double yaw_rad);

    /// 旋转矩阵 -> sxyz 外旋欧拉角 [roll, pitch, yaw] (rad)
    static Eigen::Vector3d rotToRpy(const Eigen::Matrix3d& rot);

    /// 正运动学：输入 6 关节角 (rad)，输出末端位置 (m) 与姿态旋转矩阵
    void forwardKinematics(const std::array<double, 6>& q_rad, Eigen::Vector3d& pos_m, Eigen::Matrix3d& rot) const;

    /// 同时计算正运动学与基坐标系下 6x6 几何雅可比矩阵 [Jv; Jw]
    void computeJacobian(
        const std::array<double, 6>& q_rad,
        Eigen::Vector3d& pos_m,
        Eigen::Matrix3d& rot,
        Eigen::Matrix<double, 6, 6>& jac
    ) const;

    /// 从热启动种子 q_seed 出发，执行带奇异点阻尼与主动集限位投影的 DLS-IK 求解
    IkResult solveDls(
        const std::array<double, 6>& q_seed,
        const Eigen::Vector3d& target_pos_m,
        const Eigen::Matrix3d& target_rot,
        const DlsParams& params = {}
    ) const;

    /// 将 6 关节角限幅到 PiPER SDK 默认安全范围
    std::array<double, 6> clampJoints(const std::array<double, 6>& q_rad) const;

    const std::array<double, 6>& qMin() const { return q_min_; }
    const std::array<double, 6>& qMax() const { return q_max_; }

private:
    static Eigen::Matrix4d linkTransform(double alpha, double a_m, double theta, double d_m);
    static Eigen::Vector3d orientationError(const Eigen::Matrix3d& target_rot, const Eigen::Matrix3d& cur_rot);

    std::array<double, 6> a_m_{};
    std::array<double, 6> alpha_{};
    std::array<double, 6> theta_offset_{};
    std::array<double, 6> d_m_{};
    std::array<double, 6> q_min_{};
    std::array<double, 6> q_max_{};
};

} // namespace teleop
