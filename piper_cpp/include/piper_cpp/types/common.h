#pragma once

#include <cstdint>
#include <sstream>
#include <string>

namespace piper_cpp
{

/// 六元素关节角度向量。既用于实测关节反馈（线上 ID 0x2A4-0x2A6），也用于关节目标值
/// （0x155-0x157）。数值单位为 0.001 度。
struct ArmMsgJointValues
{
    int32_t joint_1{0}; ///< 关节 1 角度，单位 0.001 度。
    int32_t joint_2{0}; ///< 关节 2 角度，单位 0.001 度。
    int32_t joint_3{0}; ///< 关节 3 角度，单位 0.001 度。
    int32_t joint_4{0}; ///< 关节 4 角度，单位 0.001 度。
    int32_t joint_5{0}; ///< 关节 5 角度，单位 0.001 度。
    int32_t joint_6{0}; ///< 关节 6 角度，单位 0.001 度。

    /// 将所有六个关节值格式化为字符串，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "ArmMsgJointValues:\n"
            << "  Joint 1: " << joint_1 << "\n"
            << "  Joint 2: " << joint_2 << "\n"
            << "  Joint 3: " << joint_3 << "\n"
            << "  Joint 4: " << joint_4 << "\n"
            << "  Joint 5: " << joint_5 << "\n"
            << "  Joint 6: " << joint_6 << "\n";
        return oss.str();
    }
};

/// 机械臂各关节的碰撞保护等级。每个字段为 0-8 级，0 表示关闭该关节的碰撞检测，
/// 数值越大越敏感。
struct ArmMsgCrashProtectionRatingConfig
{
    uint8_t joint_1_protection_level{0}; ///< 关节 1 碰撞保护等级（0-8）。
    uint8_t joint_2_protection_level{0}; ///< 关节 2 碰撞保护等级（0-8）。
    uint8_t joint_3_protection_level{0}; ///< 关节 3 碰撞保护等级（0-8）。
    uint8_t joint_4_protection_level{0}; ///< 关节 4 碰撞保护等级（0-8）。
    uint8_t joint_5_protection_level{0}; ///< 关节 5 碰撞保护等级（0-8）。
    uint8_t joint_6_protection_level{0}; ///< 关节 6 碰撞保护等级（0-8）。
    // 线上帧的第 6-7 个字节为保留字节。

    /// 将六个碰撞保护等级格式化为字符串，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "ArmMsgCrashProtectionRatingConfig(\n"
            << "  joint_1_protection_level: " << int(joint_1_protection_level) << "\n"
            << "  joint_2_protection_level: " << int(joint_2_protection_level) << "\n"
            << "  joint_3_protection_level: " << int(joint_3_protection_level) << "\n"
            << "  joint_4_protection_level: " << int(joint_4_protection_level) << "\n"
            << "  joint_5_protection_level: " << int(joint_5_protection_level) << "\n"
            << "  joint_6_protection_level: " << int(joint_6_protection_level) << "\n"
            << ")";
        return oss.str();
    }
};

/// 末端速度/加速度限制。既可作为反馈（机械臂当前生效的值），也可作为设置新限制的命令载荷。
struct ArmMsgCurrentEndVelAccParam
{
    int16_t end_max_linear_vel{0};  ///< 最大线速度，单位 0.001 m/s。
    int16_t end_max_angular_vel{0}; ///< 最大角速度，单位 0.001 rad/s。
    int16_t end_max_linear_acc{0};  ///< 最大线加速度，单位 0.001 m/s^2。
    int16_t end_max_angular_acc{0}; ///< 最大角加速度，单位 0.001 rad/s^2。

    /// 将末端速度/加速度限制格式化为字符串，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "ArmMsgCurrentEndVelAccParam(\n"
            << "  end_max_linear_vel: " << end_max_linear_vel << "\n"
            << "  end_max_angular_vel: " << end_max_angular_vel << "\n"
            << "  end_max_linear_acc: " << end_max_linear_acc << "\n"
            << "  end_max_angular_acc: " << end_max_angular_acc << "\n"
            << ")";
        return oss.str();
    }
};

/// 可选的示教器夹爪附件参数。需要固件 V1.5-2 或更高版本。
struct ArmMsgGripperTeachingPendantParam
{
    uint8_t teaching_range_per{0}; ///< 行程范围系数，范围 [100, 200]%，默认 100。
    uint8_t max_range_config{0};   ///< 最大控制行程限制，单位 mm；文档列出的取值为 0、70、100。
    uint8_t teaching_friction{0};  ///< 拖动示教摩擦系数，范围 [1, 10]。
    // 线上帧的第 3-7 个字节为保留字节。

    /// 将示教器夹爪参数格式化为字符串，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "ArmMsgGripperTeachingPendantParam(\n"
            << "  teaching_range_per: " << int(teaching_range_per) << "\n"
            << "  max_range_config: " << int(max_range_config) << "\n"
            << "  teaching_friction: " << int(teaching_friction) << "\n"
            << ")";
        return oss.str();
    }
};

/// 单电机角度限制与最大速度配置。既可作为反馈（当前值），也可作为电机角度限制/最大速度
/// 设置函数的命令载荷。
struct ArmMsgCurrentMotorAngleLimitMaxSpd
{
    uint8_t motor_num{0};       ///< 电机索引 1-6。
    int16_t max_angle_limit{0}; ///< 最大角度限制，单位 0.1 度；0x7FFF 表示保持不变（固件 V1.5-2+）。
    int16_t min_angle_limit{0}; ///< 最小角度限制，单位 0.1 度；0x7FFF 表示保持不变。
    int16_t max_joint_spd{0};   ///< 最大关节速度，单位 0.001 rad/s，范围 0-3000；0x7FFF 表示保持不变。

    /// 将单个电机的角度/速度限制格式化为字符串，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "ArmMsgCurrentMotorAngleLimitMaxSpd(\n"
            << "  motor_num: " << int(motor_num) << "\n"
            << "  max_angle_limit: " << max_angle_limit << "\n"
            << "  min_angle_limit: " << min_angle_limit << "\n"
            << "  max_joint_spd: " << max_joint_spd << "\n"
            << ")";
        return oss.str();
    }
};

/// 六个电机的角度/速度反馈汇总，关节 1-6 分别对应 `motor[0]..motor[5]`。
/// 随着单电机查询响应陆续到达而填充。
struct ArmMsgAllCurrentMotorAngleLimitMaxSpd
{
    ArmMsgCurrentMotorAngleLimitMaxSpd motor[6];

    /// 将各电机反馈条目清零。
    ArmMsgAllCurrentMotorAngleLimitMaxSpd()
    {
        for (int i = 0; i < 6; ++i)
            motor[i] = ArmMsgCurrentMotorAngleLimitMaxSpd{};
    }

    /// 将六个电机的角度/速度限制格式化为字符串，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        for (int i = 0; i <= 5; ++i)
            oss << motor[i].toString() << "\n";
        return oss.str();
    }
};

/// 笛卡尔空间末端位姿。既可作为实测反馈（机械臂当前位姿），也可作为命令载荷（笛卡尔目标）。
struct ArmMsgEndPose
{
    int32_t X_axis{0};  ///< X 坐标，单位 0.001 mm。
    int32_t Y_axis{0};  ///< Y 坐标，单位 0.001 mm。
    int32_t Z_axis{0};  ///< Z 坐标，单位 0.001 mm。
    int32_t RX_axis{0}; ///< 绕 X 轴的欧拉旋转角，单位 0.001 度。
    int32_t RY_axis{0}; ///< 绕 Y 轴的欧拉旋转角，单位 0.001 度。
    int32_t RZ_axis{0}; ///< 绕 Z 轴的欧拉旋转角，单位 0.001 度。

    /// 将笛卡尔位姿格式化为字符串，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "ArmMsgEndPose:\n"
            << " X_axis: " << X_axis << "\n"
            << " Y_axis: " << Y_axis << "\n"
            << " Z_axis: " << Z_axis << "\n"
            << " RX_axis: " << RX_axis << "\n"
            << " RY_axis: " << RY_axis << "\n"
            << " RZ_axis: " << RZ_axis;
        return oss.str();
    }
};

} // piper_cpp 命名空间
