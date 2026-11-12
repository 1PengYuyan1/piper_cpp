#pragma once

#include <cstdint>
#include <iomanip>
#include <sstream>
#include <string>

namespace piper_cpp
{

namespace ArmMsgFeedbackStatusEnum
{

enum class CtrlMode : uint8_t
{
    STANDBY = 0x00,                   ///< 待机状态，忽略运动命令。
    CAN_CTRL = 0x01,                  ///< 直接通过 CAN 总线控制。
    TEACHING_MODE = 0x02,             ///< 示教器/示教模式。
    ETHERNET_CONTROL_MODE = 0x03,     ///< 以太网控制模式。
    WIFI_CONTROL_MODE = 0x04,         ///< Wi-Fi 控制模式。
    REMOTE_CONTROL_MODE = 0x05,       ///< 遥控输入模式。
    LINKAGE_TEACHING_INPUT_MODE = 0x06, ///< 联动/遥操作中的主臂输入模式。
    OFFLINE_TRAJECTORY_MODE = 0x07    ///< 离线轨迹回放模式。
};

/// 返回控制模式的符号名称和总线取值。
inline std::string toString(CtrlMode mode)
{
    switch (mode)
    {
    case CtrlMode::STANDBY:
        return "STANDBY(0x00)";
    case CtrlMode::CAN_CTRL:
        return "CAN_CTRL(0x01)";
    case CtrlMode::TEACHING_MODE:
        return "TEACHING_MODE(0x02)";
    case CtrlMode::ETHERNET_CONTROL_MODE:
        return "ETHERNET_CONTROL_MODE(0x03)";
    case CtrlMode::WIFI_CONTROL_MODE:
        return "WIFI_CONTROL_MODE(0x04)";
    case CtrlMode::REMOTE_CONTROL_MODE:
        return "REMOTE_CONTROL_MODE(0x05)";
    case CtrlMode::LINKAGE_TEACHING_INPUT_MODE:
        return "LINKAGE_TEACHING_INPUT_MODE(0x06)";
    case CtrlMode::OFFLINE_TRAJECTORY_MODE:
        return "OFFLINE_TRAJECTORY_MODE(0x07)";
    default:
        return "UNKNOWN";
    }
}

enum class ArmStatus : uint8_t
{
    NORMAL = 0x00,                              ///< 无故障。
    EMERGENCY_STOP = 0x01,                      ///< 急停已触发。
    NO_SOLUTION = 0x02,                         ///< 无逆运动学解。
    SINGULARITY_POINT = 0x03,                   ///< 机械臂处于或接近奇异点。
    TARGET_POS_EXCEEDS_LIMIT = 0x04,            ///< 目标位置超出允许工作空间。
    JOINT_COMMUNICATION_ERR = 0x05,             ///< 关节通信故障。
    JOINT_BRAKE_NOT_RELEASED = 0x06,            ///< 关节抱闸未释放。
    COLLISION_OCCURRED = 0x07,                  ///< 碰撞保护触发。
    OVERSPEED_DURING_TEACHING_DRAG = 0x08,      ///< 拖动示教期间超过速度限制。
    JOINT_STATUS_ERR = 0x09,                    ///< 关节报告错误状态。
    OTHER_ERR = 0x0A,                           ///< 未分类错误。
    TEACHING_RECORD = 0x0B,                     ///< 正在录制示教轨迹。
    TEACHING_EXECUTION = 0x0C,                  ///< 正在执行示教轨迹。
    TEACHING_PAUSE = 0x0D,                      ///< 示教轨迹执行已暂停。
    MAIN_CONTROLLER_NTC_OVER_TEMPERATURE = 0x0E, ///< 主控制器过热。
    RELEASE_RESISTOR_NTC_OVER_TEMPERATURE = 0x0F ///< 泄放电阻过热。
};

/// 返回机械臂状态的符号名称和总线取值。
inline std::string toString(ArmStatus s)
{
    switch (s)
    {
    case ArmStatus::NORMAL:
        return "NORMAL(0x00)";
    case ArmStatus::EMERGENCY_STOP:
        return "EMERGENCY_STOP(0x01)";
    case ArmStatus::NO_SOLUTION:
        return "NO_SOLUTION(0x02)";
    case ArmStatus::SINGULARITY_POINT:
        return "SINGULARITY_POINT(0x03)";
    case ArmStatus::TARGET_POS_EXCEEDS_LIMIT:
        return "TARGET_POS_EXCEEDS_LIMIT(0x04)";
    case ArmStatus::JOINT_COMMUNICATION_ERR:
        return "JOINT_COMMUNICATION_ERR(0x05)";
    case ArmStatus::JOINT_BRAKE_NOT_RELEASED:
        return "JOINT_BRAKE_NOT_RELEASED(0x06)";
    case ArmStatus::COLLISION_OCCURRED:
        return "COLLISION_OCCURRED(0x07)";
    case ArmStatus::OVERSPEED_DURING_TEACHING_DRAG:
        return "OVERSPEED_DURING_TEACHING_DRAG(0x08)";
    case ArmStatus::JOINT_STATUS_ERR:
        return "JOINT_STATUS_ERR(0x09)";
    case ArmStatus::OTHER_ERR:
        return "OTHER_ERR(0x0A)";
    case ArmStatus::TEACHING_RECORD:
        return "TEACHING_RECORD(0x0B)";
    case ArmStatus::TEACHING_EXECUTION:
        return "TEACHING_EXECUTION(0x0C)";
    case ArmStatus::TEACHING_PAUSE:
        return "TEACHING_PAUSE(0x0D)";
    case ArmStatus::MAIN_CONTROLLER_NTC_OVER_TEMPERATURE:
        return "MAIN_CONTROLLER_NTC_OVER_TEMPERATURE(0x0E)";
    case ArmStatus::RELEASE_RESISTOR_NTC_OVER_TEMPERATURE:
        return "RELEASE_RESISTOR_NTC_OVER_TEMPERATURE(0x0F)";
    default:
        return "UNKNOWN";
    }
}

enum class ModeFeed : uint8_t
{
    MOVE_P = 0x00,   ///< 笛卡尔空间点到点运动。
    MOVE_J = 0x01,   ///< 关节空间插补运动。
    MOVE_L = 0x02,   ///< 笛卡尔空间直线运动。
    MOVE_C = 0x03,   ///< 笛卡尔空间圆弧运动。
    MOVE_M = 0x04,   ///< MIT 力矩/位置混合模式。
    MOVE_CPV = 0x05  ///< 连续位置+速度模式。
};

/// 返回运动模式的符号名称和总线取值。
inline std::string toString(ModeFeed m)
{
    switch (m)
    {
    case ModeFeed::MOVE_P:
        return "MOVE_P(0x00)";
    case ModeFeed::MOVE_J:
        return "MOVE_J(0x01)";
    case ModeFeed::MOVE_L:
        return "MOVE_L(0x02)";
    case ModeFeed::MOVE_C:
        return "MOVE_C(0x03)";
    case ModeFeed::MOVE_M:
        return "MOVE_M(0x04)";
    case ModeFeed::MOVE_CPV:
        return "MOVE_CPV(0x05)";
    default:
        return "UNKNOWN";
    }
}

enum class TeachingState : uint8_t
{
    DISABLED = 0x00,          ///< 示教/轨迹回放未启用。
    START_RECORDING = 0x01,   ///< 开始录制示教轨迹。
    STOP_RECORDING = 0x02,    ///< 停止录制。
    EXECUTE_TRAJECTORY = 0x03, ///< 执行已录制的轨迹。
    PAUSE_EXECUTION = 0x04,   ///< 暂停回放。
    RESUME_EXECUTION = 0x05,  ///< 恢复回放。
    TERMINATE_EXECUTION = 0x06, ///< 终止回放。
    MOVE_TO_START = 0x07      ///< 移动到轨迹起点。
};

/// 返回示教状态的符号名称和总线取值。
inline std::string toString(TeachingState t)
{
    switch (t)
    {
    case TeachingState::DISABLED:
        return "DISABLED(0x00)";
    case TeachingState::START_RECORDING:
        return "START_RECORDING(0x01)";
    case TeachingState::STOP_RECORDING:
        return "STOP_RECORDING(0x02)";
    case TeachingState::EXECUTE_TRAJECTORY:
        return "EXECUTE_TRAJECTORY(0x03)";
    case TeachingState::PAUSE_EXECUTION:
        return "PAUSE_EXECUTION(0x04)";
    case TeachingState::RESUME_EXECUTION:
        return "RESUME_EXECUTION(0x05)";
    case TeachingState::TERMINATE_EXECUTION:
        return "TERMINATE_EXECUTION(0x06)";
    case TeachingState::MOVE_TO_START:
        return "MOVE_TO_START(0x07)";
    default:
        return "UNKNOWN";
    }
}

enum class MotionStatus : uint8_t
{
    REACH_TARGET_POS_SUCCESSFULLY = 0x00, ///< 最近一次运动成功到达目标。
    REACH_TARGET_POS_FAILED = 0x01        ///< 最近一次运动未到达目标。
};

/// 返回运动状态的符号名称和总线取值。
inline std::string toString(MotionStatus m)
{
    switch (m)
    {
    case MotionStatus::REACH_TARGET_POS_SUCCESSFULLY:
        return "REACH_TARGET_POS_SUCCESSFULLY(0x00)";
    case MotionStatus::REACH_TARGET_POS_FAILED:
        return "REACH_TARGET_POS_FAILED(0x01)";
    default:
        return "UNKNOWN";
    }
}

} // ArmMsgFeedbackStatusEnum 命名空间

/// 机械臂状态反馈（0x2A7）中携带的各关节错误状态位域。对应故障当前在该关节上激活时，
/// 相应标志会置位。
struct ArmErrStatus
{
    bool joint_1_angle_limit = false;              ///< 关节 1 超出角度限制。
    bool joint_2_angle_limit = false;              ///< 关节 2 超出角度限制。
    bool joint_3_angle_limit = false;              ///< 关节 3 超出角度限制。
    bool joint_4_angle_limit = false;              ///< 关节 4 超出角度限制。
    bool joint_5_angle_limit = false;              ///< 关节 5 超出角度限制。
    bool joint_6_angle_limit = false;              ///< 关节 6 超出角度限制。
    bool communication_status_joint_1 = false;     ///< 关节 1 通信故障。
    bool communication_status_joint_2 = false;     ///< 关节 2 通信故障。
    bool communication_status_joint_3 = false;     ///< 关节 3 通信故障。
    bool communication_status_joint_4 = false;     ///< 关节 4 通信故障。
    bool communication_status_joint_5 = false;     ///< 关节 5 通信故障。
    bool communication_status_joint_6 = false;     ///< 关节 6 通信故障。

    /// 将打包的 16 位机械臂错误字解码为各独立标志位。
    void parseFrom(uint16_t err_code)
    {
        communication_status_joint_1 = (err_code & (1 << 0));
        communication_status_joint_2 = (err_code & (1 << 1));
        communication_status_joint_3 = (err_code & (1 << 2));
        communication_status_joint_4 = (err_code & (1 << 3));
        communication_status_joint_5 = (err_code & (1 << 4));
        communication_status_joint_6 = (err_code & (1 << 5));
        joint_1_angle_limit = (err_code & (1 << 8));
        joint_2_angle_limit = (err_code & (1 << 9));
        joint_3_angle_limit = (err_code & (1 << 10));
        joint_4_angle_limit = (err_code & (1 << 11));
        joint_5_angle_limit = (err_code & (1 << 12));
        joint_6_angle_limit = (err_code & (1 << 13));
    }
    /// 输出所有已解码的机械臂/关节错误标志，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << " Joint 1 Angle Limit Status: " << joint_1_angle_limit << "\n"
            << " Joint 2 Angle Limit Status: " << joint_2_angle_limit << "\n"
            << " Joint 3 Angle Limit Status: " << joint_3_angle_limit << "\n"
            << " Joint 4 Angle Limit Status: " << joint_4_angle_limit << "\n"
            << " Joint 5 Angle Limit Status: " << joint_5_angle_limit << "\n"
            << " Joint 6 Angle Limit Status: " << joint_6_angle_limit << "\n"
            << " Joint 1 Communication Status: " << communication_status_joint_1 << "\n"
            << " Joint 2 Communication Status: " << communication_status_joint_2 << "\n"
            << " Joint 3 Communication Status: " << communication_status_joint_3 << "\n"
            << " Joint 4 Communication Status: " << communication_status_joint_4 << "\n"
            << " Joint 5 Communication Status: " << communication_status_joint_5 << "\n"
            << " Joint 6 Communication Status: " << communication_status_joint_6 << "\n";
        return oss.str();
    }
};

struct ArmMsgFeedbackStatus
{
    ArmMsgFeedbackStatusEnum::CtrlMode ctrl_mode{};              ///< 当前顶层控制模式。
    ArmMsgFeedbackStatusEnum::ArmStatus arm_status{};            ///< 机械臂综合状态/故障。
    ArmMsgFeedbackStatusEnum::ModeFeed mode_feed{};              ///< 当前运动/插补模式。
    ArmMsgFeedbackStatusEnum::TeachingState teach_status{};      ///< 示教/轨迹回放状态。
    ArmMsgFeedbackStatusEnum::MotionStatus motion_status{};      ///< 最近一次运动结果。
    uint8_t trajectory_num = 0;                                  ///< 当前离线轨迹索引。
    uint16_t err_code = 0;                                       ///< 打包的机械臂错误字。
    ArmErrStatus err_status{};                                   ///< 解码后的逐关节错误标志。

    /// 保存打包错误字并刷新解码后的逐关节错误标志。
    void setErrCode(uint16_t value)
    {
        err_code = value;
        err_status.parseFrom(value);
    }

    /// 输出完整的机械臂状态反馈，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "Control Mode: " << ArmMsgFeedbackStatusEnum::toString(ctrl_mode) << "\n"
            << "Arm Status: " << ArmMsgFeedbackStatusEnum::toString(arm_status) << "\n"
            << "Mode Feed: " << ArmMsgFeedbackStatusEnum::toString(mode_feed) << "\n"
            << "Teach Status: " << ArmMsgFeedbackStatusEnum::toString(teach_status) << "\n"
            << "Motion Status: " << ArmMsgFeedbackStatusEnum::toString(motion_status) << "\n"
            << "Trajectory Num: " << (int)trajectory_num << "\n"
            << "Error Code: " << std::hex << std::showbase << err_code << "\n"
            << "Error Status: \n"
            << err_status.toString();
        return oss.str();
    }
};

} // piper_cpp 命名空间
