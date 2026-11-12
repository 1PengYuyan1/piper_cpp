#pragma once

#include "piper_cpp/version.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace piper_cpp
{

enum class PiperFirmwareProtocol : uint8_t
{
    Default, ///< S-V1.8-2 及更早：8 位力矩 + CRC
    V183,    ///< S-V1.8-3 到 S-V1.8-7：8 位力矩 + CRC，力矩系数由主控处理
    V188     ///< S-V1.8-8 及更新：12 位力矩，无 CRC
};

/// 进程级的 SDK 关节与夹爪限制参数注册表。
///
/// 当接口构造参数 `sdk_joint_limit` / `sdk_gripper_limit` 启用时，会使用这里的限制值。
/// 访问过程线程安全；调用方获得的是值拷贝，
/// 因此后续参数更新不会影响正在进行的读取。
class PiperParamManager
{
public:
    /// 返回单例对象，首次调用时创建。
    static PiperParamManager& instance()
    {
        static PiperParamManager inst;
        return inst;
    }

    // ----- 类型 -----
    /// 限制辅助函数使用的关节编号，从 0 开始。
    enum class Joint : uint8_t
    {
        J1 = 0,
        J2,
        J3,
        J4,
        J5,
        J6
    };
    using Range = std::array<double, 2>; ///< {最小值, 最大值}。
    using JointLimits = std::array<Range, 6>;
    using JointTorqueCoefficients = std::array<double, 6>;

    /// 所有可配置 SDK 参数及 SDK 版本的完整快照。
    struct PiperParams
    {
        JointLimits joint_limits_rad;
        Range gripper_range_m;
        const std::string sdk_version;
    };

    // ----- 重置 / 快照 -----
    /// 恢复厂商默认的关节和夹爪限制。
    void resetDefaults()
    {
        std::unique_lock lock(mutex_);
        joint_limits_rad_ = kDefaultsJointRad;
        gripper_range_m_ = kDefaultGripperRangeM;
    }

    /// 返回所有可配置参数的一致拷贝。
    PiperParams getPiperParams() const
    {
        std::shared_lock lock(mutex_);
        return PiperParams{joint_limits_rad_, gripper_range_m_, sdk_version_};
    }

    // ----- 版本 -----
    /// 返回构建当前库时使用的 SDK 版本字符串。
    std::string getSDKVersion() const
    {
        std::shared_lock lock(mutex_);
        return sdk_version_;
    }

    // ----- MIT 力矩换算 -----
    /// Piper 固件 S-V1.8-2 及更早版本的 MIT 力矩主控端系数。
    ///
    /// 官方新版 SDK 的物理力矩编码路径为 `t_ff / (b * c)`，再映射到
    /// `[-8, +8]` 的 8 位线上值。命令上限因此是 `8 * b * c` N*m。
    static constexpr const JointTorqueCoefficients& mitTorqueB()
    {
        return kPiperMitTorqueB;
    }

    /// Piper 固件 S-V1.8-2 及更早版本的 MIT 力矩 SDK 端系数。
    static constexpr const JointTorqueCoefficients& mitTorqueC()
    {
        return kPiperMitTorqueC;
    }

    /// 返回指定关节的 MIT 前馈力矩物理上限，单位 N*m。
    static double mitTorqueLimit(
        size_t joint_index, PiperFirmwareProtocol protocol = PiperFirmwareProtocol::Default
    )
    {
        if (joint_index >= kPiperMitTorqueB.size())
            throw std::out_of_range("joint_index must be in [0, 5]");
        if (protocol == PiperFirmwareProtocol::Default)
            return 8.0 * kPiperMitTorqueB[joint_index] * kPiperMitTorqueC[joint_index];
        if (protocol == PiperFirmwareProtocol::V183)
            return 8.0 * kPiperMitTorqueC[joint_index];
        return 16.0 * kPiperMitTorqueC[joint_index];
    }

    /// 高速反馈 `current`（单位 0.001 A）到力矩（单位 0.001 N*m）的换算系数。
    static double feedbackTorqueScale(size_t joint_index)
    {
        if (joint_index >= kPiperFeedbackTorqueK.size())
            throw std::out_of_range("joint_index must be in [0, 5]");
        return kPiperFeedbackTorqueK[joint_index] *
               kPiperMitTorqueB[joint_index] *
               kPiperMitTorqueC[joint_index];
    }

    /// 从固件标签（例如 S-V1.9-1）解析 MIT 线协议档位。
    static std::optional<PiperFirmwareProtocol> firmwareProtocolFromVersion(
        const std::string& firmware
    )
    {
        int major = 0;
        int minor = 0;
        int patch = 0;
        if (std::sscanf(firmware.c_str(), "S-V%d.%d-%d", &major, &minor, &patch) != 3)
            return std::nullopt;
        if (major > 1 || (major == 1 && minor > 8) ||
            (major == 1 && minor == 8 && patch >= 8))
        {
            return PiperFirmwareProtocol::V188;
        }
        if (major == 1 && minor == 8 && patch >= 3)
            return PiperFirmwareProtocol::V183;
        return PiperFirmwareProtocol::Default;
    }

    // ----- 关节限制（弧度） -----
    /// 返回指定关节的 `{最小值, 最大值}` 限制，单位 rad。
    Range getJointLimitRad(Joint j) const
    {
        std::shared_lock lock(mutex_);
        return joint_limits_rad_[static_cast<size_t>(j)];
    }
    /// `getJointLimitRad(Joint)` 的关节名称重载。
    Range getJointLimitRad(const std::string& name) const { return getJointLimitRad(toJoint(name)); }

    /// 替换指定关节的 `{最小值, 最大值}` 限制，单位 rad。
    /// @throws std::invalid_argument 当 `max_rad < min_rad` 时抛出。
    void setJointLimitRad(Joint j, double min_rad, double max_rad)
    {
        if (max_rad < min_rad)
            throw std::invalid_argument("max_val must be >= min_val");
        std::unique_lock lock(mutex_);
        joint_limits_rad_[static_cast<size_t>(j)] = {min_rad, max_rad};
    }
    /// `setJointLimitRad(Joint, double, double)` 的关节名称重载。
    void setJointLimitRad(const std::string& name, double min_rad, double max_rad)
    {
        setJointLimitRad(toJoint(name), min_rad, max_rad);
    }

    // ----- 夹爪范围（米） -----
    /// 返回已配置的夹爪开口 `{最小值, 最大值}`，单位 m。
    Range getGripperRangeM() const
    {
        std::shared_lock lock(mutex_);
        return gripper_range_m_;
    }

    /// 替换夹爪开口范围，单位 m。
    /// @throws std::invalid_argument 当 `max_m < min_m` 时抛出。
    void setGripperRangeM(double min_m, double max_m)
    {
        if (max_m < min_m)
            throw std::invalid_argument("max_val must be >= min_val");
        std::unique_lock lock(mutex_);
        gripper_range_m_ = {min_m, max_m};
    }

    // ----- 辅助函数 -----
    /// 将关节名称字符串（"j1".."j6"，不区分大小写）转换为 `Joint` 枚举值。
    /// @throws std::invalid_argument 名称不匹配时抛出。
    static Joint toJoint(const std::string& name)
    {
        if (name.size() != 2 || (name[0] != 'j' && name[0] != 'J'))
            throw std::invalid_argument("joint_name must be j1..j6");

        const char idx = name[1];
        if (idx < '1' || idx > '6')
            throw std::invalid_argument("joint_name must be j1..j6");

        return static_cast<Joint>(idx - '1');
    }
    /// 将指定关节的角度（单位：毫度，即 0.001°）限制到配置范围内。
    /// 传入 `enabled = false` 可跳过限幅并原样返回输入值。
    /// @return 限幅后的值，单位：毫度。
    int clampJointMilliDeg(Joint j, int value_mdeg, bool enabled = true) const
    {
        if (!enabled)
            return value_mdeg;
        auto [mn_rad, mx_rad] = getJointLimitRad(j);
        const double rad2deg = 180.0 / std::acos(-1.0);
        const long jmin_mdeg = std::lround(mn_rad * rad2deg * 1000.0);
        const long jmax_mdeg = std::lround(mx_rad * rad2deg * 1000.0);
        return static_cast<int>(std::clamp<long>(value_mdeg, jmin_mdeg, jmax_mdeg));
    }

    /// 将指定关节的角度（SDK 原生单位 rad）限制到配置范围内。
    /// 传入 `enabled = false` 可跳过限幅。
    /// @return 限幅后的值，单位 rad。
    double clampJointRad(Joint j, double value_rad, bool enabled = true) const
    {
        if (!enabled)
            return value_rad;
        auto [mn_rad, mx_rad] = getJointLimitRad(j);
        return std::clamp(value_rad, mn_rad, mx_rad);
    }

    /// 将夹爪开口（单位：微米，即 0.001 mm）限制到配置范围内。
    /// 传入 `enabled = false` 可跳过限幅。
    /// @return 限幅后的值，单位：微米。
    int clampGripperMicrometers(int value_um, bool enabled = true) const
    {
        if (!enabled)
            return value_um;
        auto [mn_m, mx_m] = getGripperRangeM();
        const long gmin_um = std::lround(mn_m * 1'000'000.0); // 米 -> 微米
        const long gmax_um = std::lround(mx_m * 1'000'000.0);
        return static_cast<int>(std::clamp<long>(value_um, gmin_um, gmax_um));
    }

    /// 将夹爪开口（原生单位 m）限制到配置范围内。
    /// 传入 `enabled = false` 可跳过限幅。
    /// @return 限幅后的值，单位 m。
    double clampGripperMeters(double value_m, bool enabled = true) const
    {
        if (!enabled)
            return value_m;
        auto [mn_m, mx_m] = getGripperRangeM();
        return std::clamp(value_m, mn_m, mx_m);
    }

private:
    /// 构造单例并使用内置默认值初始化。
    PiperParamManager() { resetDefaults(); }
    // 默认值（弧度 / 米）
    static constexpr JointLimits kDefaultsJointRad{
        {
         Range{-2.6179, 2.6179},  // 关节 1 [-150°, +150°]
            Range{0.0, 3.14},        // 关节 2 [0°, 180°]
            Range{-2.967, 0.0},      // 关节 3 [-170°, 0°]
            Range{-1.745, 1.745},    // 关节 4 [-100°, +100°]
            Range{-1.22, 1.22},      // 关节 5 [-70°, +70°]
            Range{-2.09439, 2.09439} // 关节 6 [-120°, +120°]
        }
    };
    static constexpr Range kDefaultGripperRangeM{0.0, 0.07}; // 0-70 mm
    static constexpr JointTorqueCoefficients kPiperMitTorqueB{
        4.0, 4.0, 4.0, 1.0, 1.0, 1.0
    };
    static constexpr JointTorqueCoefficients kPiperMitTorqueC{
        1.0, 1.0, 1.0, 0.813252, 0.813252, 0.813252
    };
    static constexpr JointTorqueCoefficients kPiperFeedbackTorqueK{
        1.18125, 1.18125, 1.18125, 0.9576, 0.9576, 0.9576
    };

    // 内部存储
    mutable std::shared_mutex mutex_;
    JointLimits joint_limits_rad_{};
    Range gripper_range_m_{};
    const std::string sdk_version_ = PIPER_CPP_CURRENT_VERSION;
};

} // piper_cpp 命名空间
