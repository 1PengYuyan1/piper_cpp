#include "piper_teleop/algorithm/gripper_control/gripper_haptic_feedback.hpp"

#include <gtest/gtest.h>

namespace
{
using piper_teleop::algorithm::gripper_control::GripperHapticFeedback;
using piper_teleop::algorithm::gripper_control::GripperHapticFeedbackConfig;
}

TEST(GripperHapticFeedback, StaysTransparentWithoutSlaveContact)
{
    GripperHapticFeedback feedback(GripperHapticFeedbackConfig{});
    feedback.reset(0.02);

    const auto output = feedback.update(0.04, 0.05, 0.02);
    EXPECT_FALSE(output.active);
    EXPECT_EQ(output.target_um, 40000);
    EXPECT_EQ(output.force_millinewton, 0);
}

TEST(GripperHapticFeedback, ResistClosingButReleaseOpeningDirection)
{
    GripperHapticFeedbackConfig config;
    config.force_filter_alpha = 0.5;
    config.compliance_speed_m_s = 0.0;
    GripperHapticFeedback feedback(config);
    feedback.reset(0.040);

    auto output = feedback.update(0.040, -1.0, 0.02);
    EXPECT_TRUE(output.active);
    EXPECT_TRUE(output.resistance_enabled);
    EXPECT_EQ(output.target_um, 40000);
    EXPECT_NEAR(output.force_millinewton, 2025, 1);

    // 操作者开始打开主臂时，不再施加任何开向阻力。
    output = feedback.update(0.050, -1.0, 0.02);
    EXPECT_TRUE(output.active);
    EXPECT_FALSE(output.resistance_enabled);
    EXPECT_EQ(output.target_um, 50000);
    EXPECT_EQ(output.force_millinewton, 0);

    // 再次试图闭合时恢复单向阻力。
    output = feedback.update(0.049, -1.0, 0.02);
    EXPECT_TRUE(output.resistance_enabled);
    EXPECT_EQ(output.target_um, 49000);
}

TEST(GripperHapticFeedback, StrongSlaveForceProducesStrongResistance)
{
    GripperHapticFeedbackConfig config;
    config.force_filter_alpha = 1.0;
    GripperHapticFeedback feedback(config);
    feedback.reset(0.040);

    const auto output = feedback.update(0.040, -2.1, 0.02);
    EXPECT_TRUE(output.active);
    EXPECT_TRUE(output.resistance_enabled);
    EXPECT_NEAR(output.force_millinewton, 4775, 1);
}

TEST(GripperHapticFeedback, ReleasesAndBecomesTransparentAgain)
{
    GripperHapticFeedbackConfig config;
    config.force_filter_alpha = 1.0;
    config.compliance_speed_m_s = 0.0;
    GripperHapticFeedback feedback(config);
    feedback.reset(0.040);

    EXPECT_TRUE(feedback.update(0.040, -1.0, 0.02).active);
    const auto released = feedback.update(0.055, 0.0, 0.02);
    EXPECT_FALSE(released.active);
    EXPECT_EQ(released.target_um, 55000);
    EXPECT_EQ(released.force_millinewton, 0);
}
