#include "piper_teleop/infrastructure/dynamics/kdl_gravity_model.hpp"

#include <cmath>
#include <stdexcept>

#include <kdl/jntarray.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>

namespace piper_teleop
{
namespace infrastructure
{
namespace dynamics
{

KdlGravityModel::KdlGravityModel(
    const std::string& urdf_path, const std::string& base_link, const std::string& tip_link,
    const GravityVector& gravity, bool include_official_gripper
)
    : urdf_path_(urdf_path), include_official_gripper_(include_official_gripper)
{
    KDL::Tree tree;
    if (!kdl_parser::treeFromFile(urdf_path_, tree))
        throw std::runtime_error("failed to parse URDF into a KDL tree: " + urdf_path_);

    if (!tree.getChain(base_link, tip_link, chain_))
        throw std::runtime_error(
            "failed to extract chain '" + base_link + "' -> '" + tip_link + "' from URDF"
        );

    if (chain_.getNrOfJoints() != algorithm::gravity_compensation::kJointCount)
    {
        throw std::runtime_error(
            "gravity compensation expects exactly 6 actuated chain joints, got " +
            std::to_string(chain_.getNrOfJoints())
        );
    }

    const KDL::Vector gravity_vector(gravity.x, gravity.y, gravity.z);
    dynamics_ = std::make_unique<KDL::ChainDynParam>(chain_, gravity_vector);
    arm_fk_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);

    if (!include_official_gripper_)
        return;

    if (!tree.getChain(base_link, "gripper_base", gripper_base_chain_) ||
        !tree.getChain(base_link, "link7", link7_chain_) ||
        !tree.getChain(base_link, "link8", link8_chain_))
    {
        throw std::runtime_error(
            "official gripper was requested, but gripper_base/link7/link8 were not found in the URDF"
        );
    }

    if (gripper_base_chain_.getNrOfJoints() != algorithm::gravity_compensation::kJointCount ||
        link7_chain_.getNrOfJoints() != algorithm::gravity_compensation::kJointCount + 1 ||
        link8_chain_.getNrOfJoints() != algorithm::gravity_compensation::kJointCount + 1)
    {
        throw std::runtime_error("official gripper chain has an unexpected joint layout");
    }

    if (gripper_base_chain_.getSegment(gripper_base_chain_.getNrOfSegments() - 1).getInertia().getMass() <= 0.0 ||
        link7_chain_.getSegment(link7_chain_.getNrOfSegments() - 1).getInertia().getMass() <= 0.0 ||
        link8_chain_.getSegment(link8_chain_.getNrOfSegments() - 1).getInertia().getMass() <= 0.0)
    {
        throw std::runtime_error("official gripper links do not contain valid inertial parameters");
    }

    official_gripper_mass_kg_ =
        gripper_base_chain_.getSegment(gripper_base_chain_.getNrOfSegments() - 1).getInertia().getMass() +
        link7_chain_.getSegment(link7_chain_.getNrOfSegments() - 1).getInertia().getMass() +
        link8_chain_.getSegment(link8_chain_.getNrOfSegments() - 1).getInertia().getMass();

    gripper_base_fk_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(gripper_base_chain_);
    link7_fk_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(link7_chain_);
    link8_fk_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(link8_chain_);

    // 重力只取决于质量和质心。负载链保留原机械臂关节，只在 link6 上设置
    // 官方夹爪组合后的等效质量与质心，再与原有机械臂重力矩相加。
    payload_chain_ = chain_;
    for (unsigned int i = 0; i < payload_chain_.getNrOfSegments(); ++i)
        payload_chain_.getSegment(i).setInertia(KDL::RigidBodyInertia::Zero());
    payload_dynamics_ = std::make_unique<KDL::ChainDynParam>(payload_chain_, gravity_vector);
}

KdlGravityModel::~KdlGravityModel() = default;

algorithm::gravity_compensation::JointVector KdlGravityModel::computeGravityTorques(
    const algorithm::gravity_compensation::GravityModelInput& input
) const
{
    KDL::JntArray q(chain_.getNrOfJoints());
    KDL::JntArray gravity_torque(chain_.getNrOfJoints());

    for (std::size_t i = 0; i < input.joint_positions_rad.size(); ++i)
        q(i) = input.joint_positions_rad[i] + joint_offsets_rad_[i];

    if (dynamics_->JntToGravity(q, gravity_torque) < 0)
        throw std::runtime_error("KDL failed to calculate gravity torques");

    algorithm::gravity_compensation::JointVector result{};
    for (std::size_t i = 0; i < result.size(); ++i)
        result[i] = gravity_torque(i);

    if (include_official_gripper_)
    {
        const std::size_t last_segment = payload_chain_.getNrOfSegments() - 1;
        payload_chain_.getSegment(last_segment).setInertia(payloadInertiaInLink6(input));
        payload_dynamics_->updateInternalDataStructures();

        KDL::JntArray payload_torque(chain_.getNrOfJoints());
        if (payload_dynamics_->JntToGravity(q, payload_torque) < 0)
            throw std::runtime_error("KDL failed to calculate official-gripper gravity torques");

        for (std::size_t i = 0; i < result.size(); ++i)
            result[i] += payload_torque(i);
    }

    return result;
}

KDL::RigidBodyInertia KdlGravityModel::payloadInertiaInLink6(
    const algorithm::gravity_compensation::GravityModelInput& input
) const
{
    constexpr double kMaxOpeningM = 0.035;
    if (!std::isfinite(input.gripper_opening_m) || input.gripper_opening_m < 0.0 ||
        input.gripper_opening_m > kMaxOpeningM)
    {
        throw std::invalid_argument("official gripper opening must be finite and in [0, 0.035] meters");
    }

    KDL::JntArray q_arm(chain_.getNrOfJoints());
    KDL::JntArray q_link7(link7_chain_.getNrOfJoints());
    KDL::JntArray q_link8(link8_chain_.getNrOfJoints());
    for (std::size_t i = 0; i < input.joint_positions_rad.size(); ++i)
    {
        q_arm(i) = input.joint_positions_rad[i] + joint_offsets_rad_[i];
        q_link7(i) = q_arm(i);
        q_link8(i) = q_arm(i);
    }
    q_link7(algorithm::gravity_compensation::kJointCount) = input.gripper_opening_m;
    q_link8(algorithm::gravity_compensation::kJointCount) = -input.gripper_opening_m;

    KDL::Frame link6_frame;
    KDL::Frame gripper_base_frame;
    KDL::Frame link7_frame;
    KDL::Frame link8_frame;
    if (arm_fk_->JntToCart(q_arm, link6_frame) < 0 ||
        gripper_base_fk_->JntToCart(q_arm, gripper_base_frame) < 0 ||
        link7_fk_->JntToCart(q_link7, link7_frame) < 0 ||
        link8_fk_->JntToCart(q_link8, link8_frame) < 0)
    {
        throw std::runtime_error("KDL failed to calculate official-gripper forward kinematics");
    }

    const auto& base_inertia =
        gripper_base_chain_.getSegment(gripper_base_chain_.getNrOfSegments() - 1).getInertia();
    const auto& link7_inertia = link7_chain_.getSegment(link7_chain_.getNrOfSegments() - 1).getInertia();
    const auto& link8_inertia = link8_chain_.getSegment(link8_chain_.getNrOfSegments() - 1).getInertia();

    const double payload_mass =
        base_inertia.getMass() + link7_inertia.getMass() + link8_inertia.getMass();
    const KDL::Vector payload_com_in_base =
        (base_inertia.getMass() * (gripper_base_frame * base_inertia.getCOG()) +
         link7_inertia.getMass() * (link7_frame * link7_inertia.getCOG()) +
         link8_inertia.getMass() * (link8_frame * link8_inertia.getCOG())) /
        payload_mass;

    return KDL::RigidBodyInertia(payload_mass, link6_frame.Inverse(payload_com_in_base));
}

} // namespace dynamics
} // namespace infrastructure
} // namespace piper_teleop
