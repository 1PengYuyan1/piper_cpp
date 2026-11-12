#pragma once

#include <array>
#include <cstddef>

namespace piper_teleop
{
namespace algorithm
{
namespace gravity_compensation
{

inline constexpr std::size_t kJointCount = 6;
using JointVector = std::array<double, kJointCount>;

struct GravityModelInput
{
    /// 六个机械臂关节角，单位弧度。
    JointVector joint_positions_rad{};

    /// 六个机械臂关节速度，单位弧度/秒。
    JointVector joint_velocities_rad{};

    /// 官方平行夹爪的单侧开度，单位米。0 表示闭合位置。
    double gripper_opening_m{0.0};
};

/// 物理动力学模型只提供与关节角相关的重力矩，不依赖具体的机器人 SDK。
class GravityTorqueModel
{
public:
    virtual ~GravityTorqueModel() = default;

    /// @return 保持当前姿态所需的重力补偿力矩，单位 N*m。
    virtual JointVector computeGravityTorques(const GravityModelInput& input) const = 0;
};

struct CompensationConfig
{
    JointVector gain{1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
    JointVector sign{1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
    JointVector offset{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    JointVector max_abs_torque{5.0, 5.0, 5.0, 5.0, 5.0, 5.0};

    /// 沿实际运动方向施加的摩擦补偿力矩上限，单位 N*m。
    JointVector friction_torque{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

    /// tanh 速度尺度，用于把低速摩擦补偿平滑过渡到零。
    double friction_velocity_scale{0.05};

    /// 0 表示完全保持旧值，1 表示不使用低通滤波。
    double filter_alpha{0.25};
};

struct CompensationOutput
{
    JointVector raw_model_torque{};
    JointVector limited_target_torque{};
    JointVector friction_compensation_torque{};
    JointVector applied_torque{};
    std::array<bool, kJointCount> saturated{};
};

/// 将模型重力矩转换为实际发送值。
///
/// 该算法层只处理通用数值策略，不知道 CAN、URI、KDL 或 Piper 固件的存在。
class GravityCompensator
{
public:
    explicit GravityCompensator(CompensationConfig config);

    CompensationOutput compute(const GravityTorqueModel& model, const GravityModelInput& input);

    void reset();

    const CompensationConfig& config() const { return config_; }

private:
    CompensationConfig config_;
    JointVector filtered_torque_{};
    bool initialized_{false};
};

} // namespace gravity_compensation
} // namespace algorithm
} // namespace piper_teleop
