#include "piper_teleop/algorithm/motion_mapping/joint_motion_mapper.hpp"

#include <gtest/gtest.h>

namespace
{
using piper_teleop::algorithm::gravity_compensation::JointVector;
using piper_teleop::algorithm::motion_mapping::JointMappingMode;
using piper_teleop::algorithm::motion_mapping::JointMotionMapper;
using piper_teleop::algorithm::motion_mapping::JointMotionMapperConfig;
}

TEST(JointMotionMapper, RelativeModePreservesStartupOffsetAndMovesByMasterDelta)
{
    JointMotionMapperConfig config;
    config.mode = JointMappingMode::Relative;
    JointMotionMapper mapper(config);
    const JointVector master_start{0.1, 0.2, 0.3, 0.4, 0.5, 0.6};
    const JointVector slave_start{1.1, 1.2, 1.3, 1.4, 1.5, 1.6};
    mapper.setReferences(master_start, slave_start);

    const JointVector master_moved{0.2, 0.4, 0.6, 0.8, 1.0, 1.2};
    const auto output = mapper.map(master_moved, 0.01);
    for (std::size_t i = 0; i < master_start.size(); ++i)
        EXPECT_NEAR(output.target_positions_rad[i], slave_start[i] + 0.1 * (i + 1), 1e-12);
}

TEST(JointMotionMapper, AbsoluteModeUsesCurrentMasterPosition)
{
    JointMotionMapper mapper(JointMotionMapperConfig{});
    JointVector master_start{};
    JointVector slave_start{};
    mapper.setReferences(master_start, slave_start);

    JointVector master_moved{};
    master_moved.fill(0.2);
    const auto output = mapper.map(master_moved, 0.01);
    for (double target : output.target_positions_rad)
        EXPECT_DOUBLE_EQ(target, 0.2);
}

TEST(JointMotionMapper, AppliesAxisSignAndVelocityLimit)
{
    JointMotionMapperConfig config;
    config.mode = JointMappingMode::Relative;
    config.sign.fill(-1.0);
    config.velocity_filter_alpha = 1.0;
    config.max_velocity_rad_s = 0.5;
    JointMotionMapper mapper(config);

    JointVector master_start{};
    JointVector slave_start{};
    mapper.setReferences(master_start, slave_start);
    JointVector master_moved{};
    master_moved.fill(0.1);
    const auto output = mapper.map(master_moved, 0.01);
    for (double target : output.target_positions_rad)
        EXPECT_DOUBLE_EQ(target, -0.1);
    for (double velocity : output.target_velocities_rad_s)
        EXPECT_DOUBLE_EQ(velocity, -0.5);
}
