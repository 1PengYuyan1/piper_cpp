#include "piper_teleop/algorithm/force_feedback/tracking_force_feedback.hpp"

#include <gtest/gtest.h>

namespace
{
using piper_teleop::algorithm::force_feedback::TrackingForceFeedback;
using piper_teleop::algorithm::force_feedback::TrackingForceFeedbackConfig;
using piper_teleop::algorithm::gravity_compensation::JointVector;
}

TEST(TrackingForceFeedback, ProducesOpposingTorqueFromPositionLag)
{
    TrackingForceFeedbackConfig config;
    config.feedback_scale = 0.5;
    config.position_deadband_rad = 0.0;
    config.velocity_deadband_rad_s = 0.0;
    config.filter_alpha = 1.0;
    TrackingForceFeedback estimator(config);

    JointVector target{0.2, 0.2, 0.2, 0.2, 0.2, 0.2};
    JointVector actual{0.1, 0.1, 0.1, 0.1, 0.1, 0.1};
    JointVector target_velocity{};
    JointVector actual_velocity{};
    std::array<double, 6> damping{};
    const auto feedback = estimator.compute(
        target, actual, target_velocity, actual_velocity, 10.0, damping
    );
    for (double value : feedback)
        EXPECT_NEAR(value, -0.5, 1e-12);
}

TEST(TrackingForceFeedback, PositionDeadbandSuppressesNormalTrackingLag)
{
    TrackingForceFeedbackConfig config;
    config.feedback_scale = 1.0;
    config.position_deadband_rad = 0.01;
    config.velocity_deadband_rad_s = 0.0;
    config.filter_alpha = 1.0;
    TrackingForceFeedback estimator(config);

    JointVector target{};
    JointVector actual{};
    actual.fill(-0.009);
    JointVector target_velocity{};
    JointVector actual_velocity{};
    std::array<double, 6> damping{};
    for (double value : estimator.compute(
             target, actual, target_velocity, actual_velocity, 10.0, damping
         ))
    {
        EXPECT_DOUBLE_EQ(value, 0.0);
    }
}

TEST(TrackingForceFeedback, FilterRampsInInsteadOfApplyingFirstCycleStep)
{
    TrackingForceFeedbackConfig config;
    config.feedback_scale = 1.0;
    config.position_deadband_rad = 0.0;
    config.velocity_deadband_rad_s = 0.0;
    config.filter_alpha = 0.25;
    TrackingForceFeedback estimator(config);

    JointVector target{};
    target.fill(0.1);
    JointVector actual{};
    JointVector target_velocity{};
    JointVector actual_velocity{};
    std::array<double, 6> damping{};

    const auto first = estimator.compute(
        target, actual, target_velocity, actual_velocity, 10.0, damping
    );
    for (double value : first)
        EXPECT_NEAR(value, -0.25, 1e-12);

    const auto second = estimator.compute(
        target, actual, target_velocity, actual_velocity, 10.0, damping
    );
    for (double value : second)
        EXPECT_NEAR(value, -0.4375, 1e-12);
}
