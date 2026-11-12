#pragma once

#include <cstdint>

namespace piper_teleop
{
namespace algorithm
{
namespace gripper_control
{

struct GripperFollowerConfig
{
    /// URDF 和 S-V1.9-1 小夹爪的有效宽度范围。
    double minimum_opening_m{0.0};
    double maximum_opening_m{0.100};

    /// 正常位置跟随时的最大力，以及只在“打开方向落后”时启用的辅助力。
    double base_force_n{2.0};
    double opening_boost_force_n{5.0};

    /// 打开方向误差超过 start 时启动助力，回落到 release 以下时退出。
    double opening_boost_start_error_m{0.0008};
    double opening_boost_release_error_m{0.0003};
    double force_ramp_n_per_s{12.0};

    /// 限制目标的最小量化步长，避免反馈末位抖动不断改变命令。
    double target_quantization_m{0.00002};
};

struct GripperFollowerOutput
{
    int32_t target_um{0};
    uint16_t force_millinewton{0};
    bool target_changed{false};
    bool opening_boost_active{false};
};

/// 把主臂宽度映射为从臂宽度，并针对打开方向静摩擦不足进行有限助力。
///
/// 本类不依赖 CAN、ROS 或固件。关闭方向始终使用 base_force_n，避免对夹持物体
/// 自动增加夹紧力；只有目标宽度大于实际宽度时才会升到 opening_boost_force_n。
class GripperFollower
{
public:
    explicit GripperFollower(GripperFollowerConfig config);

    void setReferences(double master_opening_m, double slave_opening_m);

    GripperFollowerOutput update(
        double master_opening_m,
        double slave_opening_m,
        double delta_time_s,
        double relative_sign,
        double offset_m,
        bool relative_mapping
    );

    void reset();

private:
    GripperFollowerConfig config_;
    double master_reference_m_{0.0};
    double slave_reference_m_{0.0};
    double current_force_n_{0.0};
    int32_t previous_target_um_{0};
    bool opening_boost_active_{false};
    bool initialized_{false};
};

} // namespace gripper_control
} // namespace algorithm
} // namespace piper_teleop
