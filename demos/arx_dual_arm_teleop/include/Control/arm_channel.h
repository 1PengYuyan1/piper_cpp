#pragma once

#include "Comm/udp_receiver.h"
#include "Config/teleop_config.h"
#include "Kinematics/piper_ik.h"
#include "piper_cpp/interface/piper_interface_v2.h"

#include <Eigen/Dense>

#include <array>
#include <atomic>
#include <chrono>
#include <memory>

namespace teleop {

enum class ChannelState { Waiting, Active, Paused };

/// 单臂末端位姿遥操通道：管理 UDP 接收、CAN 控制、启动/退出回归、自动锁存、软斜坡与 IK
class ArmChannel {
public:
    explicit ArmChannel(const ArmConfig& cfg);
    ~ArmChannel();

    /// 初始化 UDP 监听与 PiPER CAN（真机模式自动使能并设置控制模式）
    bool init(const TeleopConfig& gcfg, const std::atomic<int>& stop_count);

    /// 准备执行 MoveJ 关节回归：切到低速 MoveJ 并同步当前关节角
    bool prepareJointMove(int speed_pct, const std::atomic<int>& stop_count, int abort_threshold);

    /// 单步平滑插补至目标关节角 (rad)，到位返回 true
    bool stepJointMoveToward(
        const std::array<double, 6>& target_rad,
        double max_step_rad,
        bool send_gripper,
        bool close_gripper,
        const TeleopConfig& gcfg
    );

    /// 回归结束后恢复正常遥操速度与运动模式 (MoveJ/MoveP)
    void restoreControlMode(const TeleopConfig& gcfg);

    /// 确认机械臂已回到折叠零位后失能电机（仅在退出归位成功时调用）
    void disableMotors();

    /// 安全关闭：断开 CAN 与 UDP（不主动调用 disableRobot()，防止悬空下坠）
    void shutdown();

    /// 排空 UDP 接收缓冲并更新连接新鲜度
    void pollUdp(std::chrono::steady_clock::time_point now, int timeout_ms);

    /// 单周期控制：看门狗 -> 等主臂静止自动锁存 -> 末端相对映射 -> 软斜坡 -> DLS/MoveP -> CAN
    void step(const TeleopConfig& gcfg, std::chrono::steady_clock::time_point now, bool send_gripper);

    /// 打印本臂实时状态（ARX 位姿、PiPER 目标位姿、IK 误差与夹爪行程）
    void printStatus(const TeleopConfig& gcfg) const;

    const ArmConfig& config() const { return cfg_; }

private:
    bool readJointsRad(std::array<double, 6>& out) const;
    bool readEndPose(Eigen::Vector3d& pos_m, Eigen::Matrix3d& rot) const;
    bool isMasterSettled(const TeleopConfig& gcfg, std::chrono::steady_clock::time_point now);
    bool tryLatch(const TeleopConfig& gcfg, std::chrono::steady_clock::time_point now);
    void stepDls(const TeleopConfig& gcfg);
    void stepMoveP(const TeleopConfig& gcfg);
    int32_t mapGripperUm(double raw, const TeleopConfig& gcfg) const;

    ArmConfig cfg_;
    PiperIK ik_;
    UdpReceiver udp_;
    std::unique_ptr<piper_cpp::PiperInterfaceV2> piper_;
    Eigen::Matrix3d r_align_ = Eigen::Matrix3d::Identity();

    ChannelState state_ = ChannelState::Waiting;
    bool has_udp_ = false;
    bool udp_fresh_ = false;
    MasterPosePacket pkt_{};
    std::chrono::steady_clock::time_point last_rx_{};
    std::chrono::steady_clock::time_point latch_time_{};

    // 主臂静止检测（等待主臂启动回归完成后再锁存零点）
    bool settle_tracking_ = false;
    std::chrono::steady_clock::time_point settle_first_time_{};
    std::chrono::steady_clock::time_point settle_start_{};
    Eigen::Vector3d settle_pos_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d settle_rot_ = Eigen::Matrix3d::Identity();

    Eigen::Vector3d p_m0_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d r_m0_ = Eigen::Matrix3d::Identity();
    Eigen::Vector3d p_s0_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d r_s0_ = Eigen::Matrix3d::Identity();

    Eigen::Vector3d target_pos_m_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d target_rot_ = Eigen::Matrix3d::Identity();
    Eigen::Vector3d cmd_pos_m_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d cmd_rot_ = Eigen::Matrix3d::Identity();

    std::array<double, 6> ik_q_{};
    std::array<double, 6> filt_q_{};
    std::array<double, 6> cmd_q_{};
    double ik_pos_err_mm_ = 0.0;
    double ik_rot_err_deg_ = 0.0;
    int32_t last_grip_um_ = 0;
};

} // namespace teleop
