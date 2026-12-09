#pragma once

#include "Config/teleop_config.h"
#include "Control/arm_channel.h"

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <vector>

namespace teleop {

/// 双臂遥操协调器：管理左/右臂通道初始化、同步启动/退出回归与 200 Hz 步进调度
class DualArmTeleop {
public:
    explicit DualArmTeleop(const TeleopConfig& cfg);
    ~DualArmTeleop();

    bool init(const std::atomic<int>& stop_count);

    /// 启动回归：双臂同步平滑移动至微抬紧凑工作起点，随后恢复遥操速度与模式
    bool homeOnStart(const std::atomic<int>& stop_count);

    /// 退出回归：双臂同步平滑回收到全收折零位，到位后自动失能（第二次 Ctrl+C 立即中止且保持使能防下坠）
    bool homeOnExit(const std::atomic<int>& stop_count);

    void update(uint64_t tick);
    void printStatus() const;
    void shutdown();

private:
    bool moveAllToPose(
        const std::array<double, 6>& target_deg,
        bool close_gripper,
        const std::atomic<int>& stop_count,
        int abort_threshold,
        const char* label
    );

    TeleopConfig cfg_;
    std::vector<std::unique_ptr<ArmChannel>> arms_;
};

} // namespace teleop
