#include "piper_teleop/algorithm/gravity_compensation/gravity_compensator.hpp"

#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

namespace
{
using namespace piper_teleop::algorithm::gravity_compensation;

class ConstantModel final : public GravityTorqueModel
{
public:
    explicit ConstantModel(JointVector value) : value_(value) {}

    JointVector computeGravityTorques(const GravityModelInput&) const override { return value_; }

private:
    JointVector value_;
};
} // namespace

TEST(GravityCompensator, AppliesGainSignOffsetAndLimit)
{
    CompensationConfig config;
    config.gain.fill(0.5);
    config.sign = {1.0, -1.0, 1.0, -1.0, 1.0, -1.0};
    config.offset = {0.1, 0.1, 0.1, 0.1, 0.1, 0.1};
    config.max_abs_torque.fill(2.0);
    config.filter_alpha = 1.0;

    GravityCompensator compensator(config);
    const ConstantModel model({1.0, 2.0, 4.0, -4.0, -2.0, -1.0});
    const auto output = compensator.compute(model, {});

    EXPECT_DOUBLE_EQ(output.raw_model_torque[0], 1.0);
    EXPECT_DOUBLE_EQ(output.applied_torque[0], 0.6);
    EXPECT_DOUBLE_EQ(output.applied_torque[1], -0.9);
    EXPECT_DOUBLE_EQ(output.applied_torque[2], 2.0);
    EXPECT_DOUBLE_EQ(output.applied_torque[3], 2.0);
    EXPECT_TRUE(output.saturated[2]);
    EXPECT_TRUE(output.saturated[3]);
    EXPECT_FALSE(output.saturated[0]);
}

TEST(GravityCompensator, FirstSampleStartsAtModelValueAndNextSampleIsFiltered)
{
    CompensationConfig config;
    config.filter_alpha = 0.5;
    config.max_abs_torque.fill(10.0);
    GravityCompensator compensator(config);

    const auto first = compensator.compute(ConstantModel({2.0, 2.0, 2.0, 2.0, 2.0, 2.0}), {});
    EXPECT_DOUBLE_EQ(first.applied_torque[0], 2.0);

    const auto second = compensator.compute(ConstantModel({4.0, 4.0, 4.0, 4.0, 4.0, 4.0}), {});
    EXPECT_DOUBLE_EQ(second.applied_torque[0], 3.0);

    compensator.reset();
    const auto after_reset = compensator.compute(ConstantModel({1.0, 1.0, 1.0, 1.0, 1.0, 1.0}), {});
    EXPECT_DOUBLE_EQ(after_reset.applied_torque[0], 1.0);
}

TEST(GravityCompensator, RejectsInvalidConfiguration)
{
    CompensationConfig config;
    config.filter_alpha = 1.1;
    EXPECT_THROW(GravityCompensator{config}, std::invalid_argument);

    config.filter_alpha = 1.0;
    config.max_abs_torque[2] = -1.0;
    EXPECT_THROW(GravityCompensator{config}, std::invalid_argument);
}

TEST(GravityCompensator, RejectsNonFiniteModelOutput)
{
    CompensationConfig config;
    GravityCompensator compensator(config);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const ConstantModel model({nan, 0.0, 0.0, 0.0, 0.0, 0.0});
    EXPECT_THROW(compensator.compute(model, {}), std::runtime_error);
}

TEST(GravityCompensator, FrictionCompensationFollowsMotionDirection)
{
    CompensationConfig config;
    config.friction_torque = {0.2, 0.2, 0.2, 0.2, 0.2, 0.2};
    config.friction_velocity_scale = 0.05;
    GravityCompensator compensator(config);

    GravityModelInput input;
    input.joint_velocities_rad = {0.05, -0.05, 0.0, 0.0, 0.0, 0.0};
    const auto output = compensator.compute(ConstantModel({}), input);
    EXPECT_GT(output.friction_compensation_torque[0], 0.0);
    EXPECT_LT(output.friction_compensation_torque[1], 0.0);
    EXPECT_NEAR(output.friction_compensation_torque[2], 0.0, 1e-12);
}
