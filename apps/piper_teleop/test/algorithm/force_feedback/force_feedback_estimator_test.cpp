#include "piper_teleop/algorithm/force_feedback/force_feedback_estimator.hpp"

#include <gtest/gtest.h>

namespace
{
using piper_teleop::algorithm::force_feedback::ForceFeedbackConfig;
using piper_teleop::algorithm::force_feedback::ForceFeedbackEstimator;
using Vector = piper_teleop::algorithm::gravity_compensation::JointVector;
}

TEST(ForceFeedbackEstimator, CalibratesStaticResidualBeforeProducingForce)
{
    ForceFeedbackConfig config;
    config.calibration_samples = 2;
    config.filter_alpha = 1.0;
    config.deadband_nm.fill(0.0);
    config.gain.fill(1.0);
    config.max_abs_torque.fill(10.0);
    ForceFeedbackEstimator estimator(config);

    Vector model{1.0, 2.0, 3.0, 4.0, 5.0, 6.0};
    Vector measured{1.2, 2.2, 3.2, 4.2, 5.2, 6.2};

    EXPECT_FALSE(estimator.compute(model, measured).calibrated);
    const auto calibrated = estimator.compute(model, measured);
    ASSERT_TRUE(calibrated.calibrated);
    for (double value : calibrated.feedback_torque)
        EXPECT_DOUBLE_EQ(value, 0.0);

    const auto external = estimator.compute(model, measured);
    for (double value : external.raw_external_torque)
        EXPECT_NEAR(value, 0.0, 1e-12);
}

TEST(ForceFeedbackEstimator, AppliesExternalTorqueDirectionDeadbandAndLimit)
{
    ForceFeedbackConfig config;
    config.calibration_samples = 1;
    config.filter_alpha = 1.0;
    config.deadband_nm.fill(0.1);
    config.gain.fill(0.5);
    config.max_abs_torque.fill(1.0);
    ForceFeedbackEstimator estimator(config);

    Vector model{10.0, 10.0, 10.0, 10.0, 10.0, 10.0};
    Vector no_load = model;
    estimator.compute(model, no_load);

    Vector measured{8.0, 9.95, 12.0, 10.0, 10.0, 10.0};
    const auto output = estimator.compute(model, measured);
    EXPECT_NEAR(output.raw_external_torque[0], 2.0, 1e-12);
    EXPECT_NEAR(output.feedback_torque[0], 0.95, 1e-12);
    EXPECT_NEAR(output.feedback_torque[1], 0.0, 1e-12);
    EXPECT_NEAR(output.feedback_torque[2], -0.95, 1e-12);
    EXPECT_DOUBLE_EQ(output.feedback_torque[3], 0.0);
}

TEST(ForceFeedbackEstimator, SupportsMappedAxisSign)
{
    ForceFeedbackConfig config;
    config.calibration_samples = 1;
    config.filter_alpha = 1.0;
    config.deadband_nm.fill(0.0);
    config.gain.fill(1.0);
    config.sign.fill(-1.0);
    config.max_abs_torque.fill(10.0);
    ForceFeedbackEstimator estimator(config);

    Vector model{2.0, 2.0, 2.0, 2.0, 2.0, 2.0};
    estimator.compute(model, model);
    Vector measured{1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
    const auto output = estimator.compute(model, measured);
    for (double value : output.feedback_torque)
        EXPECT_DOUBLE_EQ(value, -1.0);
}

TEST(ForceFeedbackEstimator, ZeroCalibrationSamplesDisablesStartupCalibration)
{
    ForceFeedbackConfig config;
    config.calibration_samples = 0;
    config.filter_alpha = 1.0;
    config.deadband_nm.fill(0.0);
    config.gain.fill(1.0);
    config.max_abs_torque.fill(10.0);
    ForceFeedbackEstimator estimator(config);

    const Vector model{2.0, 2.0, 2.0, 2.0, 2.0, 2.0};
    const Vector measured{1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
    const auto output = estimator.compute(model, measured);
    EXPECT_TRUE(output.calibrated);
    for (double value : output.feedback_torque)
        EXPECT_DOUBLE_EQ(value, 1.0);
}
