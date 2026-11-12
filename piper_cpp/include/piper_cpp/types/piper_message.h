#pragma once

#include "piper_cpp/types/common.h"
#include "piper_cpp/types/core.h"
#include "piper_cpp/types/feedback/arm_status.h"
#include "piper_cpp/types/feedback/gripper.h"
#include "piper_cpp/types/feedback/joints.h"
#include "piper_cpp/types/feedback/motors.h"

#include <array>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace piper_cpp
{

struct PiperMessage
{
    static constexpr size_t raw_data_len = 8;
    static constexpr size_t num_joints = 6;

    uint16_t can_id = 0;                    ///< 与该消息关联的线上 CAN ID。
    uint8_t raw_data[raw_data_len] = {0};   ///< 源 CAN 帧的原始载荷字节。
    ArmMsgType type = ArmMsgType::Unknown;  ///< 逻辑消息类型，用于确定当前有效的载荷成员。
    double timestamp = 0.0;                 ///< 接收时间戳（Unix 纪元时间，单位秒）。

    // ---- 反馈载荷槽位（每个 `type` 对应其中一个有效成员） ----
    ArmMsgFeedbackStatus arm_status_msgs;
    ArmMsgEndPose arm_end_pose;
    ArmMsgJointValues arm_joint_feedback;
    ArmMsgFeedbackAllJointVelAcc all_joint_vel_acc;
    ArmMsgFeedbackGripper gripper_feedback;
    ArmMsgGripperTeachingPendantParam arm_gripper_teaching_param_feedback;
    ArmMsgCurrentEndVelAccParam arm_feedback_current_end_vel_acc_param;
    ArmMsgCurrentMotorAngleLimitMaxSpd arm_feedback_current_motor_angle_limit_max_spd;
    ArmMsgAllCurrentMotorAngleLimitMaxSpd all_motor_angle_limit_max_spd;
    ArmMsgFeedbackCurrentMotorMaxAccLimit arm_feedback_current_motor_max_acc_limit;
    ArmMsgFeedbackAllCurrentMotorMaxAccLimit all_motor_max_acc_limit;
    ArmMsgCrashProtectionRatingConfig arm_crash_protection_rating_feedback;

    /// 六个关节各自的高速反馈，索引 0..5。
    std::array<ArmMsgFeedbackHighSpd, num_joints> high_spd_feedbacks;
    /// 六个关节各自的低速反馈，索引 0..5。
    std::array<ArmMsgFeedbackLowSpd, num_joints> low_spd_feedbacks;
    /// 各关节速度/加速度反馈（对应 joint_vel_acc 消息类型），索引 0..5。
    std::array<ArmMsgFeedbackJointVelAcc, num_joints> joint_vel_accs;

    // ---- 发送载荷槽位（`type` 为发送类型时，其中一个成员会被填充） ----
    ArmMsgMotionCtrl_1 arm_motion_ctrl_1;
    ArmMsgMotionCtrl_2 arm_motion_ctrl_2;
    ArmMsgEndPose arm_motion_ctrl_cartesian;
    ArmMsgJointValues arm_joint_ctrl;
    ArmMsgCircularPatternCoordNumUpdateCtrl arm_circular_ctrl;
    ArmMsgGripperCtrl gripper_ctrl;
    ArmMsgAllJointMitCtrl arm_joint_mit_ctrl;
    ArmMsgMasterSlaveModeConfig arm_ms_config;
    ArmMsgMotorEnableDisableConfig arm_motor_enable;
    ArmMsgSearchMotorMaxAngleSpdAccLimit arm_search_motor_max_angle_spd_acc_limit;
    ArmMsgCurrentMotorAngleLimitMaxSpd arm_motor_angle_limit_max_spd_set;
    ArmMsgJointConfig arm_joint_config;
    ArmMsgInstructionResponseConfig arm_set_instruction_response;
    ArmMsgParamEnquiryAndConfig arm_param_enquiry_and_config;
    ArmMsgCurrentEndVelAccParam arm_end_vel_acc_param_config;
    ArmMsgCrashProtectionRatingConfig arm_crash_protection_rating_config;
    ArmMsgGripperTeachingPendantParam arm_gripper_teaching_param_config;

    std::vector<uint8_t> firmware_data; // 固件二进制数据。

    /// 输出由 `type` 指定的当前有效载荷，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "Type: " << static_cast<int>(type) << "\n"; // 无法转换为字符串时，回退为枚举数值。

        // 反馈消息（取决于 type）
        switch (type)
        {
        case ArmMsgType::StatusFeedback:
            oss << "Arm Status: " << arm_status_msgs.toString() << "\n";
            break;
        case ArmMsgType::JointFeedback12:
        case ArmMsgType::JointFeedback34:
        case ArmMsgType::JointFeedback56:
            oss << "Joint Feed: " << arm_joint_feedback.toString() << "\n";
            break;
        case ArmMsgType::GripperFeedback:
            oss << "Gripper Feed: " << gripper_feedback.toString() << "\n";
            break;
        case ArmMsgType::EndPoseFeedback1:
        case ArmMsgType::EndPoseFeedback2:
        case ArmMsgType::EndPoseFeedback3:
            oss << "End Pose Feed: " << arm_end_pose.toString() << "\n";
            break;

        // 各关节高速反馈
        case ArmMsgType::HighSpdFeed1:
        case ArmMsgType::HighSpdFeed2:
        case ArmMsgType::HighSpdFeed3:
        case ArmMsgType::HighSpdFeed4:
        case ArmMsgType::HighSpdFeed5:
        case ArmMsgType::HighSpdFeed6:
        {
            size_t idx = static_cast<size_t>(type) - static_cast<size_t>(ArmMsgType::HighSpdFeed1);
            oss << "High Spd Feedback [" << idx + 1 << "]: " << high_spd_feedbacks[idx].toString() << "\n";
            break;
        }
        // 各关节低速反馈
        case ArmMsgType::LowSpdFeed1:
        case ArmMsgType::LowSpdFeed2:
        case ArmMsgType::LowSpdFeed3:
        case ArmMsgType::LowSpdFeed4:
        case ArmMsgType::LowSpdFeed5:
        case ArmMsgType::LowSpdFeed6:
        {
            size_t idx = static_cast<size_t>(type) - static_cast<size_t>(ArmMsgType::LowSpdFeed1);
            oss << "Low Spd Feedback [" << idx + 1 << "]: " << low_spd_feedbacks[idx].toString() << "\n";
            break;
        }
        default:
            oss << "(Other type or not yet supported toString)\n";
            break;
        }
        return oss.str();
    }
};

/// 根据最近收到的反馈帧汇总得到的健康状态信息。
struct PiperHealth
{
    ArmMsgType last_msg_type = ArmMsgType::Unknown; ///< 最近一次成功解码的消息类型。
    ArmMsgFeedbackStatus arm_status;                ///< 最近一次机械臂状态反馈数据。
};

} // piper_cpp 命名空间
