#pragma once

#include "piper_teleop/algorithm/gravity_compensation/gravity_compensator.hpp"

namespace piper_teleop
{
namespace algorithm
{
namespace motion_mapping
{

enum class JointMappingMode
{
    Absolute, ///< 从臂关节目标与主臂当前关节目标一致（考虑方向符号和偏置）。
    Relative  ///< 保持启动姿态差，只映射主臂相对于启动姿态的位移。
};

struct JointMotionMapperConfig
{
    JointMappingMode mode{JointMappingMode::Absolute};

    /// 从臂关节方向到主臂关节方向的映射符号。
    gravity_compensation::JointVector sign{1.0, 1.0, 1.0, 1.0, 1.0, 1.0};

    /// 固定关节角偏置，单位弧度。
    gravity_compensation::JointVector offset_rad{};

    double velocity_filter_alpha{0.25};
    double max_velocity_rad_s{2.0};
};

struct JointMappingOutput
{
    gravity_compensation::JointVector target_positions_rad{};
    gravity_compensation::JointVector target_velocities_rad_s{};
};

/// 将主臂关节位置映射到从臂。
///
/// Absolute 模式要求两臂启动姿态接近；Relative 模式保留启动姿态差。
class JointMotionMapper
{
public:
    explicit JointMotionMapper(JointMotionMapperConfig config);

    void setReferences(
        const gravity_compensation::JointVector& master_positions_rad,
        const gravity_compensation::JointVector& slave_positions_rad
    );

    JointMappingOutput map(
        const gravity_compensation::JointVector& master_positions_rad,
        double delta_time_s
    );

    void reset();
    bool initialized() const { return initialized_; }
    bool usesAbsoluteMapping() const { return config_.mode == JointMappingMode::Absolute; }

private:
    JointMotionMapperConfig config_;
    gravity_compensation::JointVector master_reference_rad_{};
    gravity_compensation::JointVector slave_reference_rad_{};
    gravity_compensation::JointVector previous_master_positions_rad_{};
    gravity_compensation::JointVector filtered_master_velocity_rad_s_{};
    bool initialized_{false};
    bool has_previous_position_{false};
};

} // namespace motion_mapping
} // namespace algorithm
} // namespace piper_teleop
