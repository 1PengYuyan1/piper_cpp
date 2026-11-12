#pragma once

#include <cmath>
#include <cstdint>
#include <optional>

namespace piper_cpp_ros
{

constexpr double kRadToMd = 1000.0 * 180.0 / M_PI;
constexpr double kMdToRad = 1.0 / kRadToMd;

// piper_cpp 的高速反馈中，motor_speed 单位为 0.001 rad/s，effort 单位为 0.001 N*m。
constexpr double kMilliToUnit = 1.0e-3;

// 夹爪反馈/命令中的夹爪行程单位为 0.001 mm，即微米（1 um = 1e-6 m）。
constexpr double kUmToM = 1.0e-6;
constexpr double kMToUm = 1.0e6;

/// 将机械臂协议中的关节位置（单位 0.001°）转换为弧度。
/// @param md 以毫度为单位的位置。
/// @return 对应的弧度值。
inline double mdToRad(int32_t md) { return static_cast<double>(md) * kMdToRad; }

/// 将以弧度表示的关节位置命令转换为机械臂使用的 0.001 度单位；数值非有限值或超出一整圈时
/// 返回 nullopt。真实关节限制由控制器负责，这里只拒绝无法合理表示的线上数值。
inline std::optional<int32_t> jointCommandToMillideg(double rad)
{
    if (!std::isfinite(rad) || std::fabs(rad) > 2.0 * M_PI)
        return std::nullopt;
    return static_cast<int32_t>(std::lround(rad * kRadToMd));
}

/// 将以米表示的夹爪行程命令转换为微米，采用相同的有效性规则；一米远超任何夹爪的行程。
inline std::optional<int32_t> gripperCommandToMicrometres(double m)
{
    if (!std::isfinite(m) || std::fabs(m) > 1.0)
        return std::nullopt;
    return static_cast<int32_t>(std::lround(m * kMToUm));
}

} // piper_cpp_ros 命名空间
