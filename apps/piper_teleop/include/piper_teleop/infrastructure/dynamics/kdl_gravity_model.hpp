#pragma once

#include <array>
#include <memory>
#include <string>

#include <kdl/chain.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>

#include "piper_teleop/algorithm/gravity_compensation/gravity_compensator.hpp"

namespace piper_teleop
{
namespace infrastructure
{
namespace dynamics
{

struct GravityVector
{
    double x{0.0};
    double y{0.0};
    double z{-9.81};
};

/// 使用官方 piper_description URDF 和 Orocos KDL 计算重力矩。
class KdlGravityModel final : public algorithm::gravity_compensation::GravityTorqueModel
{
public:
    KdlGravityModel(
        const std::string& urdf_path, const std::string& base_link = "base_link",
        const std::string& tip_link = "link6", const GravityVector& gravity = GravityVector{},
        bool include_official_gripper = false
    );

    ~KdlGravityModel() override;

    algorithm::gravity_compensation::JointVector
        computeGravityTorques(const algorithm::gravity_compensation::GravityModelInput& input) const override;

    const std::string& urdfPath() const { return urdf_path_; }
    bool includesOfficialGripper() const { return include_official_gripper_; }
    double officialGripperMassKg() const { return official_gripper_mass_kg_; }

private:
    KDL::RigidBodyInertia payloadInertiaInLink6(
        const algorithm::gravity_compensation::GravityModelInput& input
    ) const;

    std::string urdf_path_;
    KDL::Chain chain_;
    std::array<double, algorithm::gravity_compensation::kJointCount> joint_offsets_rad_{};
    std::unique_ptr<KDL::ChainDynParam> dynamics_;
    std::unique_ptr<KDL::ChainFkSolverPos_recursive> arm_fk_;
    bool include_official_gripper_{false};

    KDL::Chain gripper_base_chain_;
    KDL::Chain link7_chain_;
    KDL::Chain link8_chain_;
    mutable KDL::Chain payload_chain_;
    std::unique_ptr<KDL::ChainFkSolverPos_recursive> gripper_base_fk_;
    std::unique_ptr<KDL::ChainFkSolverPos_recursive> link7_fk_;
    std::unique_ptr<KDL::ChainFkSolverPos_recursive> link8_fk_;
    mutable std::unique_ptr<KDL::ChainDynParam> payload_dynamics_;
    double official_gripper_mass_kg_{0.0};
};

} // namespace dynamics
} // namespace infrastructure
} // namespace piper_teleop
