#include "piper_teleop/infrastructure/dynamics/kdl_gravity_model.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace
{
std::string armUrdfPath()
{
    return ament_index_cpp::get_package_share_directory("piper_description") +
           "/urdf/piper_no_gripper_description.urdf";
}

std::string armWithGripperUrdfPath()
{
    return ament_index_cpp::get_package_share_directory("piper_description") +
           "/urdf/piper_description.urdf";
}
} // namespace

TEST(KdlGravityModel, ZeroGravityProducesZeroJointTorque)
{
    piper_teleop::infrastructure::dynamics::KdlGravityModel model(
        armUrdfPath(), "base_link", "link6", {0.0, 0.0, 0.0}
    );
    const auto torque = model.computeGravityTorques({});
    for (const double value : torque)
        EXPECT_NEAR(value, 0.0, 1e-12);
}

TEST(KdlGravityModel, OfficialUrdfProducesFiniteNonzeroGravityTorque)
{
    piper_teleop::infrastructure::dynamics::KdlGravityModel model(armUrdfPath());
    const auto torque = model.computeGravityTorques({});
    double max_abs = 0.0;
    for (const double value : torque)
    {
        EXPECT_TRUE(std::isfinite(value));
        max_abs = std::max(max_abs, std::abs(value));
    }
    EXPECT_GT(max_abs, 0.1);
}

TEST(KdlGravityModel, OfficialGripperAddsItsUrdfMass)
{
    piper_teleop::infrastructure::dynamics::KdlGravityModel arm_only(armUrdfPath());
    piper_teleop::infrastructure::dynamics::KdlGravityModel with_gripper(
        armWithGripperUrdfPath(), "base_link", "link6", {}, true
    );

    EXPECT_DOUBLE_EQ(with_gripper.officialGripperMassKg(), 0.5);

    piper_teleop::algorithm::gravity_compensation::GravityModelInput input;
    input.joint_positions_rad = {0.0, 0.3, -0.4, 0.0, -0.2, 0.0};
    input.gripper_opening_m = 0.009;
    const auto arm_torque = arm_only.computeGravityTorques(input);
    const auto gripper_torque = with_gripper.computeGravityTorques(input);

    double max_difference = 0.0;
    for (std::size_t i = 0; i < arm_torque.size(); ++i)
        max_difference = std::max(max_difference, std::abs(gripper_torque[i] - arm_torque[i]));
    EXPECT_GT(max_difference, 0.01);
}

TEST(KdlGravityModel, RejectsInvalidGripperOpening)
{
    piper_teleop::infrastructure::dynamics::KdlGravityModel with_gripper(
        armWithGripperUrdfPath(), "base_link", "link6", {}, true
    );
    piper_teleop::algorithm::gravity_compensation::GravityModelInput input;
    input.gripper_opening_m = 0.04;
    EXPECT_THROW(with_gripper.computeGravityTorques(input), std::invalid_argument);
}

TEST(KdlGravityModel, RejectsMissingUrdf)
{
    EXPECT_THROW(
        piper_teleop::infrastructure::dynamics::KdlGravityModel("/definitely/missing.urdf"),
        std::runtime_error
    );
}
