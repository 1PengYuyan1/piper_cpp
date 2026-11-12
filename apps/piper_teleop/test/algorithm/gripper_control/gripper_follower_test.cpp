#include "piper_teleop/algorithm/gripper_control/gripper_follower.hpp"

#include <gtest/gtest.h>

namespace
{
using piper_teleop::algorithm::gripper_control::GripperFollower;
using piper_teleop::algorithm::gripper_control::GripperFollowerConfig;
}

TEST(GripperFollower, AbsoluteMappingTracksMasterWidthAndClampsToConfiguredRange)
{
    GripperFollowerConfig config;
    config.target_quantization_m = 0.0;
    GripperFollower follower(config);
    follower.setReferences(0.0, 0.0);

    auto output = follower.update(0.020, 0.020, 0.02, 1.0, 0.0, false);
    EXPECT_EQ(output.target_um, 20000);

    output = follower.update(0.120, 0.020, 0.02, 1.0, 0.0, false);
    EXPECT_EQ(output.target_um, 100000);
}

TEST(GripperFollower, RelativeMappingPreservesStartupDifference)
{
    GripperFollowerConfig config;
    config.target_quantization_m = 0.0;
    GripperFollower follower(config);
    follower.setReferences(0.010, 0.020);

    const auto output =
        follower.update(0.030, 0.020, 0.02, 1.0, 0.002, true);
    EXPECT_EQ(output.target_um, 42000);
}

TEST(GripperFollower, BoostsForceOnlyWhileOpeningLags)
{
    GripperFollowerConfig config;
    config.base_force_n = 2.0;
    config.opening_boost_force_n = 5.0;
    config.force_ramp_n_per_s = 100.0;
    GripperFollower follower(config);
    follower.setReferences(0.0, 0.0);

    auto output = follower.update(0.035, 0.005, 0.02, 1.0, 0.0, false);
    EXPECT_TRUE(output.opening_boost_active);
    EXPECT_EQ(output.force_millinewton, 4000);

    output = follower.update(0.035, 0.005, 0.02, 1.0, 0.0, false);
    EXPECT_EQ(output.force_millinewton, 5000);

    // 当目标改为关闭且实际仍未闭合时，立即取消开向助力并只使用基础力。
    output = follower.update(0.000, 0.030, 0.02, 1.0, 0.0, false);
    EXPECT_FALSE(output.opening_boost_active);
    EXPECT_EQ(output.force_millinewton, 3000);
}

TEST(GripperFollower, DefaultThresholdCorrectsAOneMillimetreStaticError)
{
    GripperFollower follower(GripperFollowerConfig{});
    follower.setReferences(0.0, 0.0);

    const auto output = follower.update(0.015, 0.014, 0.02, 1.0, 0.0, false);
    EXPECT_TRUE(output.opening_boost_active);
}

TEST(GripperFollower, ReportsOnlyMeaningfulTargetChanges)
{
    GripperFollowerConfig config;
    config.target_quantization_m = 0.00002;
    GripperFollower follower(config);
    follower.setReferences(0.0, 0.0);

    EXPECT_TRUE(follower.update(0.010004, 0.010, 0.02, 1.0, 0.0, false).target_changed);
    EXPECT_FALSE(follower.update(0.010006, 0.010, 0.02, 1.0, 0.0, false).target_changed);
}
