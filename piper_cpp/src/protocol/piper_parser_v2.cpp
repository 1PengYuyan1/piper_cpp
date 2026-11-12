#include "piper_cpp/protocol/piper_parser_v2.h"
#include <algorithm>
#include <cstring>

namespace piper_cpp
{

/// 解码有符号 32 位大端整数。
static int32_t bytesToInt32(const uint8_t *data)
{
    uint32_t val = (uint32_t(data[0]) << 24) | (uint32_t(data[1]) << 16) | (uint32_t(data[2]) << 8) | uint32_t(data[3]);
    return static_cast<int32_t>(val); // 最高位为 1 时，该转换会进行符号扩展。
}

/// 解码有符号 16 位大端整数。
static int16_t bytesToInt16(const uint8_t *data)
{
    uint16_t val = (uint16_t(data[0]) << 8) | uint16_t(data[1]);
    return static_cast<int16_t>(val); // 最高位为 1 时，该转换会进行符号扩展。
}

/// 解码无符号 16 位大端整数。
static uint16_t bytesToUint16(const uint8_t *data) { return (uint16_t(data[0]) << 8) | uint16_t(data[1]); }

/// 解码有符号 8 位整数。
static int8_t bytesToInt8(const uint8_t *data) { return static_cast<int8_t>(data[0]); }

/// 解码无符号 8 位整数。
static uint8_t bytesToUint8(const uint8_t *data) { return data[0]; }

/// 返回解码指定消息 ID 所需的最小 DLC。
/// 否则较短帧可能从总线中从未实际收到的字节读取数据。
static uint8_t requiredDlc(CanIDPiper id)
{
    switch (id)
    {
    case CanIDPiper::ARM_GRIPPER_FEEDBACK:
    case CanIDPiper::ARM_FEEDBACK_CURRENT_MOTOR_ANGLE_LIMIT_MAX_SPD:
        return 7;
    case CanIDPiper::ARM_CRASH_PROTECTION_RATING_FEEDBACK:
    case CanIDPiper::ARM_MOTION_CTRL_2:
        return 6;
    case CanIDPiper::ARM_GRIPPER_TEACHING_PENDANT_PARAM_FEEDBACK:
    case CanIDPiper::ARM_FEEDBACK_CURRENT_MOTOR_MAX_ACC_LIMIT:
        return 3;
    case CanIDPiper::ARM_INSTRUCTION_RESPONSE_CONFIG:
        return 2;
    case CanIDPiper::ARM_FIRMWARE_READ:
        return 0; // 可变长度文本块，由 DLC 指示实际拷贝的字节数。
    default:
        return 8;
    }
}

/// 将 16 位值编码为两个大端字节。
inline void int16_to_bytes(uint16_t val, uint8_t *out)
{
    out[0] = (val >> 8) & 0xFF;
    out[1] = (val) & 0xFF;
}

/// 将无符号 16 位值编码为两个大端字节。
inline void uint16_to_bytes(uint16_t value, uint8_t *out)
{
    out[0] = (value >> 8) & 0xFF;
    out[1] = value & 0xFF;
}

/// 将有符号 32 位值编码为四个大端字节。
inline void int32_to_bytes(int32_t val, uint8_t *out)
{
    out[0] = (val >> 24) & 0xFF;
    out[1] = (val >> 16) & 0xFF;
    out[2] = (val >> 8) & 0xFF;
    out[3] = (val) & 0xFF;
}
/// 将无符号 32 位值编码为四个大端字节。
inline void uint32_to_bytes(uint32_t val, uint8_t *out)
{
    out[0] = (val >> 24) & 0xFF;
    out[1] = (val >> 16) & 0xFF;
    out[2] = (val >> 8) & 0xFF;
    out[3] = (val) & 0xFF;
}
/// 将 8 位值编码为一个字节。
inline void int8_to_bytes(uint8_t val, uint8_t *out) { out[0] = val & 0xFF; }

/// 将 v2 反馈/回显帧解码为 `PiperMessage`。
///
/// 在填充对应载荷字段前，会校验标准帧 ID、DLC 和消息类型。
/// 帧被拒绝时，`msg.type` 保持为 `Unknown`，且不发布任何载荷。
bool PiperParserV2::decodeMessage(const struct can_frame &rx_frame, double timestamp, PiperMessage &msg)
{
    // Piper 协议只使用标准 11 位数据帧。高于这些位的标志表示远程请求、错误或扩展帧，
    // 也可能是有效帧不会设置的保留位。
    if ((rx_frame.can_id & ~CAN_SFF_MASK) || rx_frame.can_dlc > CAN_MAX_DLEN)
    {
        msg.type = ArmMsgType::Unknown;
        return false;
    }
    uint32_t can_id = rx_frame.can_id;
    const uint8_t *data = rx_frame.data;
    auto can_enum_id = static_cast<CanIDPiper>(can_id);
    msg.can_id = can_id;
    try
    {
        msg.type = canIdToMsgType(can_enum_id);
    }
    catch (...)
    {
        msg.type = ArmMsgType::Unknown;
        return false;
    }
    if (rx_frame.can_dlc < requiredDlc(can_enum_id))
    {
        msg.type = ArmMsgType::Unknown;
        return false;
    }
    // 只有实际收到的字节有效，缓冲区其余部分取决于该帧携带的内容。
    std::copy(data, data + rx_frame.can_dlc, std::begin(msg.raw_data));
    std::fill(std::begin(msg.raw_data) + rx_frame.can_dlc, std::end(msg.raw_data), 0);
    msg.timestamp = timestamp;

    // ----------------- 主分发逻辑 -----------------
    switch (can_enum_id)
    {
    // ----- 基础反馈 -----
    case CanIDPiper::ARM_STATUS_FEEDBACK:
    {
        msg.type = ArmMsgType::StatusFeedback;
        ArmMsgFeedbackStatus status;
        status.ctrl_mode = static_cast<ArmMsgFeedbackStatusEnum::CtrlMode>(data[0]);
        status.arm_status = static_cast<ArmMsgFeedbackStatusEnum::ArmStatus>(data[1]);
        const uint8_t wire_mode = data[2];
        if (firmwareProtocol() == PiperFirmwareProtocol::V188 && wire_mode == 0x06)
            status.mode_feed = ArmMsgFeedbackStatusEnum::ModeFeed::MOVE_M;
        else
            status.mode_feed = static_cast<ArmMsgFeedbackStatusEnum::ModeFeed>(wire_mode);
        status.teach_status = static_cast<ArmMsgFeedbackStatusEnum::TeachingState>(data[3]);
        status.motion_status = static_cast<ArmMsgFeedbackStatusEnum::MotionStatus>(data[4]);
        status.trajectory_num = data[5];
        uint16_t err_code = (data[6] << 8) | data[7];
        status.setErrCode(err_code);
        msg.arm_status_msgs = status;
        break;
    }
    case CanIDPiper::ARM_END_POSE_FEEDBACK_1:
        msg.type = ArmMsgType::EndPoseFeedback1;
        msg.arm_end_pose.X_axis = bytesToInt32(&data[0]);
        msg.arm_end_pose.Y_axis = bytesToInt32(&data[4]);
        break;
    case CanIDPiper::ARM_END_POSE_FEEDBACK_2:
        msg.type = ArmMsgType::EndPoseFeedback2;
        msg.arm_end_pose.Z_axis = bytesToInt32(&data[0]);
        msg.arm_end_pose.RX_axis = bytesToInt32(&data[4]);
        break;
    case CanIDPiper::ARM_END_POSE_FEEDBACK_3:
        msg.type = ArmMsgType::EndPoseFeedback3;
        msg.arm_end_pose.RY_axis = bytesToInt32(&data[0]);
        msg.arm_end_pose.RZ_axis = bytesToInt32(&data[4]);
        break;

    // ----- 关节角度反馈 -----
    case CanIDPiper::ARM_JOINT_FEEDBACK_12:
        msg.type = ArmMsgType::JointFeedback12;
        msg.arm_joint_feedback.joint_1 = bytesToInt32(&data[0]);
        msg.arm_joint_feedback.joint_2 = bytesToInt32(&data[4]);
        break;
    case CanIDPiper::ARM_JOINT_FEEDBACK_34:
        msg.type = ArmMsgType::JointFeedback34;
        msg.arm_joint_feedback.joint_3 = bytesToInt32(&data[0]);
        msg.arm_joint_feedback.joint_4 = bytesToInt32(&data[4]);
        break;
    case CanIDPiper::ARM_JOINT_FEEDBACK_56:
        msg.type = ArmMsgType::JointFeedback56;
        msg.arm_joint_feedback.joint_5 = bytesToInt32(&data[0]);
        msg.arm_joint_feedback.joint_6 = bytesToInt32(&data[4]);
        break;

    // ----- 夹爪反馈 -----
    case CanIDPiper::ARM_GRIPPER_FEEDBACK:
        msg.type = ArmMsgType::GripperFeedback;
        msg.gripper_feedback.grippers_angle = bytesToInt32(&data[0]);
        msg.gripper_feedback.grippers_effort = bytesToInt16(&data[4]);
        msg.gripper_feedback.status_code = bytesToUint8(&data[6]);
        // V1.9-1 在 byte 7 给出 0=width、1=angle。旧固件通常只发送 7 字节，
        // 此时保持默认 width 模式，不提高最小 DLC，避免破坏兼容性。
        msg.gripper_feedback.mode =
            rx_frame.can_dlc >= 8 ? bytesToUint8(&data[7]) : 0;
        msg.gripper_feedback.updateFocStatus();
        break;

    // ----- 驱动器高速反馈（各关节，1~6） -----
    case CanIDPiper::ARM_INFO_HIGH_SPD_FEEDBACK_1:
    case CanIDPiper::ARM_INFO_HIGH_SPD_FEEDBACK_2:
    case CanIDPiper::ARM_INFO_HIGH_SPD_FEEDBACK_3:
    case CanIDPiper::ARM_INFO_HIGH_SPD_FEEDBACK_4:
    case CanIDPiper::ARM_INFO_HIGH_SPD_FEEDBACK_5:
    case CanIDPiper::ARM_INFO_HIGH_SPD_FEEDBACK_6:
    {
        size_t idx = static_cast<size_t>(can_enum_id) - static_cast<size_t>(CanIDPiper::ARM_INFO_HIGH_SPD_FEEDBACK_1);
        if (idx < msg.high_spd_feedbacks.size())
        {
            msg.type = static_cast<ArmMsgType>(static_cast<int>(ArmMsgType::HighSpdFeed1) + idx);
            auto &high = msg.high_spd_feedbacks[idx];
            high.can_id = can_id;
            high.motor_speed = bytesToInt16(&data[0]);
            high.current = bytesToInt16(&data[2]);
            high.pos = bytesToInt32(&data[4]);
            high.calcEffort(); // 如需要，计算力矩。
        }
        break;
    }

    // ----- 驱动器低速反馈（各关节，1~6） -----
    case CanIDPiper::ARM_INFO_LOW_SPD_FEEDBACK_1:
    case CanIDPiper::ARM_INFO_LOW_SPD_FEEDBACK_2:
    case CanIDPiper::ARM_INFO_LOW_SPD_FEEDBACK_3:
    case CanIDPiper::ARM_INFO_LOW_SPD_FEEDBACK_4:
    case CanIDPiper::ARM_INFO_LOW_SPD_FEEDBACK_5:
    case CanIDPiper::ARM_INFO_LOW_SPD_FEEDBACK_6:
    {
        size_t idx = static_cast<size_t>(can_enum_id) - static_cast<size_t>(CanIDPiper::ARM_INFO_LOW_SPD_FEEDBACK_1);
        if (idx < msg.low_spd_feedbacks.size())
        {
            msg.type = static_cast<ArmMsgType>(static_cast<int>(ArmMsgType::LowSpdFeed1) + idx);
            auto &low = msg.low_spd_feedbacks[idx];
            low.can_id = can_id;
            low.vol = bytesToUint16(&data[0]);
            low.foc_temp = bytesToInt16(&data[2]);
            low.motor_temp = bytesToInt8(&data[4]);
            low.foc_status_code = bytesToUint8(&data[5]);
            low.updateStatusFromCode();
            low.bus_current = bytesToUint16(&data[6]);
        }
        break;
    }

    // ----- 末端速度/加速度反馈 -----
    case CanIDPiper::ARM_FEEDBACK_CURRENT_END_VEL_ACC_PARAM:
        msg.type = ArmMsgType::FeedbackCurrentEndVelAccParam;
        msg.arm_feedback_current_end_vel_acc_param.end_max_linear_vel = bytesToUint16(&data[0]);
        msg.arm_feedback_current_end_vel_acc_param.end_max_angular_vel = bytesToUint16(&data[2]);
        msg.arm_feedback_current_end_vel_acc_param.end_max_linear_acc = bytesToUint16(&data[4]);
        msg.arm_feedback_current_end_vel_acc_param.end_max_angular_acc = bytesToUint16(&data[6]);
        break;

    // ----- 碰撞保护等级 -----
    case CanIDPiper::ARM_CRASH_PROTECTION_RATING_FEEDBACK:
        msg.type = ArmMsgType::CrashProtectionRatingFeedback;
        msg.arm_crash_protection_rating_feedback.joint_1_protection_level = data[0];
        msg.arm_crash_protection_rating_feedback.joint_2_protection_level = data[1];
        msg.arm_crash_protection_rating_feedback.joint_3_protection_level = data[2];
        msg.arm_crash_protection_rating_feedback.joint_4_protection_level = data[3];
        msg.arm_crash_protection_rating_feedback.joint_5_protection_level = data[4];
        msg.arm_crash_protection_rating_feedback.joint_6_protection_level = data[5];
        break;

    // ----- 夹爪/示教器参数反馈 -----
    case CanIDPiper::ARM_GRIPPER_TEACHING_PENDANT_PARAM_FEEDBACK:
        msg.type = ArmMsgType::GripperTeachingPendantParamFeedback;
        msg.arm_gripper_teaching_param_feedback.teaching_range_per = data[0];
        msg.arm_gripper_teaching_param_feedback.max_range_config = data[1];
        msg.arm_gripper_teaching_param_feedback.teaching_friction = data[2];
        break;

    // ----- 电机角度/速度/加速度限制反馈 -----
    case CanIDPiper::ARM_FEEDBACK_CURRENT_MOTOR_ANGLE_LIMIT_MAX_SPD:
        msg.type = ArmMsgType::FeedbackCurrentMotorAngleLimitMaxSpd;
        msg.arm_feedback_current_motor_angle_limit_max_spd.motor_num = data[0];
        msg.arm_feedback_current_motor_angle_limit_max_spd.max_angle_limit = bytesToInt16(&data[1]);
        msg.arm_feedback_current_motor_angle_limit_max_spd.min_angle_limit = bytesToInt16(&data[3]);
        msg.arm_feedback_current_motor_angle_limit_max_spd.max_joint_spd = bytesToInt16(&data[5]);
        break;
    case CanIDPiper::ARM_FEEDBACK_CURRENT_MOTOR_MAX_ACC_LIMIT:
        msg.type = ArmMsgType::FeedbackCurrentMotorMaxAccLimit;
        msg.arm_feedback_current_motor_max_acc_limit.joint_motor_num = data[0];
        msg.arm_feedback_current_motor_max_acc_limit.max_joint_acc = bytesToInt16(&data[1]);
        break;
    // ----- 运动控制 2 -----
    case CanIDPiper::ARM_MOTION_CTRL_2:
    {
        msg.type = ArmMsgType::MotionCtrl2;
        // 示例结构；请根据实际 C++ 结构体更新。
        msg.arm_motion_ctrl_2.ctrl_mode = data[0];
        msg.arm_motion_ctrl_2.move_mode =
            firmwareProtocol() == PiperFirmwareProtocol::V188 && data[1] == 0x06
                ? static_cast<uint8_t>(MoveMode::MoveM)
                : data[1];
        msg.arm_motion_ctrl_2.move_spd_rate_ctrl = data[2];
        msg.arm_motion_ctrl_2.mit_mode = data[3];
        msg.arm_motion_ctrl_2.residence_time = data[4];
        msg.arm_motion_ctrl_2.installation_pos = data[5];
        break;
    }

    // ----- 关节控制 12 -----
    case CanIDPiper::ARM_JOINT_CTRL_12:
    {
        msg.type = ArmMsgType::JointCtrl12;
        msg.arm_joint_ctrl.joint_1 = bytesToInt32(&data[0]);
        msg.arm_joint_ctrl.joint_2 = bytesToInt32(&data[4]);
        break;
    }

    // ----- 关节控制 34 -----
    case CanIDPiper::ARM_JOINT_CTRL_34:
    {
        msg.type = ArmMsgType::JointCtrl34;
        msg.arm_joint_ctrl.joint_3 = bytesToInt32(&data[0]);
        msg.arm_joint_ctrl.joint_4 = bytesToInt32(&data[4]);
        break;
    }

    // ----- 关节控制 56 -----
    case CanIDPiper::ARM_JOINT_CTRL_56:
    {
        msg.type = ArmMsgType::JointCtrl56;
        msg.arm_joint_ctrl.joint_5 = bytesToInt32(&data[0]);
        msg.arm_joint_ctrl.joint_6 = bytesToInt32(&data[4]);
        break;
    }

    // ----- 夹爪控制 -----
    case CanIDPiper::ARM_GRIPPER_CTRL:
    {
        msg.type = ArmMsgType::GripperCtrl;
        msg.gripper_ctrl.grippers_angle = bytesToInt32(&data[0]);
        msg.gripper_ctrl.grippers_effort = bytesToInt16(&data[4]);
        msg.gripper_ctrl.status_code = bytesToUint8(&data[6]);
        msg.gripper_ctrl.set_zero = bytesToUint8(&data[7]);
        break;
    }

    // ----- 固件读取 -----
    case CanIDPiper::ARM_FIRMWARE_READ:
    {
        msg.type = ArmMsgType::FirmwareRead;
        // 固件数据是原始字节，存入 vector 以便使用。
        msg.firmware_data.assign(data, data + rx_frame.can_dlc);
        break;
    }

    // ----- 指令响应（0x476） -----
    case CanIDPiper::ARM_INSTRUCTION_RESPONSE_CONFIG:
    {
        msg.type = ArmMsgType::InstructionResponseConfig;
        msg.arm_set_instruction_response.instruction_index = data[0];
        msg.arm_set_instruction_response.zero_config_success_flag = data[1];
        break;
    }

    default:
        return false;
    }
    return true;
}

/// 将一条逻辑 v2 命令编码为 8 字节标准 CAN 帧。
///
/// 调用方只需提供载荷字段；本方法根据 `msg.type` 推导 CAN ID，将未使用字节清零，
/// 并在成功时把 `can_dlc` 设为 8。
bool PiperParserV2::encodeMessage(const PiperMessage &msg, struct can_frame &tx_frame)
{
    using namespace std;
    bool ret = true;
    memset(tx_frame.data, 0, 8);

    switch (msg.type)
    {
    // --- 运动控制 1 ---
    case ArmMsgType::MotionCtrl1:
        tx_frame.data[0] = msg.arm_motion_ctrl_1.emergency_stop;
        tx_frame.data[1] = msg.arm_motion_ctrl_1.track_ctrl;
        tx_frame.data[2] = msg.arm_motion_ctrl_1.grag_teach_ctrl;
        // [3..7] 置零
        break;

    // --- 运动控制 2 ---
    case ArmMsgType::MotionCtrl2:
        tx_frame.data[0] = msg.arm_motion_ctrl_2.ctrl_mode;
        tx_frame.data[1] =
            firmwareProtocol() == PiperFirmwareProtocol::V188 &&
                    msg.arm_motion_ctrl_2.move_mode == static_cast<uint8_t>(MoveMode::MoveM)
                ? 0x06
                : msg.arm_motion_ctrl_2.move_mode;
        tx_frame.data[2] = msg.arm_motion_ctrl_2.move_spd_rate_ctrl;
        tx_frame.data[3] = msg.arm_motion_ctrl_2.mit_mode;
        tx_frame.data[4] = msg.arm_motion_ctrl_2.residence_time;
        tx_frame.data[5] = msg.arm_motion_ctrl_2.installation_pos;
        // [6..7] 置零
        break;

    // --- 笛卡尔控制（1/2/3） ---
    case ArmMsgType::MotionCtrlCartesian1:
        int32_to_bytes(msg.arm_motion_ctrl_cartesian.X_axis, &tx_frame.data[0]);
        int32_to_bytes(msg.arm_motion_ctrl_cartesian.Y_axis, &tx_frame.data[4]);
        break;
    case ArmMsgType::MotionCtrlCartesian2:
        int32_to_bytes(msg.arm_motion_ctrl_cartesian.Z_axis, &tx_frame.data[0]);
        int32_to_bytes(msg.arm_motion_ctrl_cartesian.RX_axis, &tx_frame.data[4]);
        break;
    case ArmMsgType::MotionCtrlCartesian3:
        int32_to_bytes(msg.arm_motion_ctrl_cartesian.RY_axis, &tx_frame.data[0]);
        int32_to_bytes(msg.arm_motion_ctrl_cartesian.RZ_axis, &tx_frame.data[4]);
        break;

    // --- 关节控制 12/34/56 ---
    case ArmMsgType::JointCtrl12:
        int32_to_bytes(msg.arm_joint_ctrl.joint_1, &tx_frame.data[0]);
        int32_to_bytes(msg.arm_joint_ctrl.joint_2, &tx_frame.data[4]);
        break;
    case ArmMsgType::JointCtrl34:
        int32_to_bytes(msg.arm_joint_ctrl.joint_3, &tx_frame.data[0]);
        int32_to_bytes(msg.arm_joint_ctrl.joint_4, &tx_frame.data[4]);
        break;
    case ArmMsgType::JointCtrl56:
        int32_to_bytes(msg.arm_joint_ctrl.joint_5, &tx_frame.data[0]);
        int32_to_bytes(msg.arm_joint_ctrl.joint_6, &tx_frame.data[4]);
        break;

    // --- 圆弧轨迹坐标点更新控制 ---
    case ArmMsgType::CircularPatternCoordNumUpdateCtrl:
        tx_frame.data[0] = msg.arm_circular_ctrl.instruction_num;
        // [1..7] 置零
        break;

    // --- 夹爪控制 ---
    case ArmMsgType::GripperCtrl:
        int32_to_bytes(msg.gripper_ctrl.grippers_angle, &tx_frame.data[0]);
        uint16_to_bytes(msg.gripper_ctrl.grippers_effort, &tx_frame.data[4]);
        tx_frame.data[6] = msg.gripper_ctrl.status_code;
        tx_frame.data[7] = msg.gripper_ctrl.set_zero;
        break;

    // --- 主从模式配置 ---
    case ArmMsgType::MasterSlaveModeConfig:
        tx_frame.data[0] = msg.arm_ms_config.linkage_config;
        tx_frame.data[1] = msg.arm_ms_config.feedback_offset;
        tx_frame.data[2] = msg.arm_ms_config.ctrl_offset;
        tx_frame.data[3] = msg.arm_ms_config.linkage_offset;
        // [4..7] 置零
        break;

    // --- 电机使能/失能配置 ---
    case ArmMsgType::MotorEnableDisableConfig:
        tx_frame.data[0] = msg.arm_motor_enable.motor_num;
        tx_frame.data[1] = msg.arm_motor_enable.enable_flag;
        // [2..7] 置零
        break;

    // --- 查询电机最大角度/速度/加速度限制 ---
    case ArmMsgType::SearchMotorMaxAngleSpdAccLimit:
        tx_frame.data[0] = msg.arm_search_motor_max_angle_spd_acc_limit.motor_num;
        tx_frame.data[1] = msg.arm_search_motor_max_angle_spd_acc_limit.search_content;
        // [2..7] 置零
        break;

    // --- 电机角度限制/最大速度设置 ---
    case ArmMsgType::MotorAngleLimitMaxSpdSet:
        tx_frame.data[0] = msg.arm_motor_angle_limit_max_spd_set.motor_num;
        int16_to_bytes(msg.arm_motor_angle_limit_max_spd_set.max_angle_limit, &tx_frame.data[1]);
        int16_to_bytes(msg.arm_motor_angle_limit_max_spd_set.min_angle_limit, &tx_frame.data[3]);
        uint16_to_bytes(msg.arm_motor_angle_limit_max_spd_set.max_joint_spd, &tx_frame.data[5]);
        // [7] 置零
        break;

    // --- 关节配置 ---
    case ArmMsgType::JointConfig:
        tx_frame.data[0] = msg.arm_joint_config.joint_motor_num;
        tx_frame.data[1] = msg.arm_joint_config.set_motor_current_pos_as_zero;
        tx_frame.data[2] = msg.arm_joint_config.acc_param_config_is_effective_or_not;
        uint16_to_bytes(msg.arm_joint_config.max_joint_acc, &tx_frame.data[3]);
        tx_frame.data[5] = msg.arm_joint_config.clear_joint_err;
        // [6..7] 置零
        break;

    // --- 指令响应配置 ---
    case ArmMsgType::InstructionResponseConfig:
        tx_frame.data[0] = msg.arm_set_instruction_response.instruction_index;
        tx_frame.data[1] = msg.arm_set_instruction_response.zero_config_success_flag;
        // [2..7] 置零
        break;

    // --- 参数查询与配置 ---
    case ArmMsgType::ParamEnquiryAndConfig:
        tx_frame.data[0] = msg.arm_param_enquiry_and_config.param_enquiry;
        tx_frame.data[1] = msg.arm_param_enquiry_and_config.param_setting;
        tx_frame.data[2] = msg.arm_param_enquiry_and_config.data_feedback_0x48x;
        tx_frame.data[3] = msg.arm_param_enquiry_and_config.end_load_param_setting_effective;
        tx_frame.data[4] = msg.arm_param_enquiry_and_config.set_end_load;
        // [5..7] 置零
        break;

    // --- 末端速度/加速度参数配置 ---
    case ArmMsgType::EndVelAccParamConfig:
        uint16_to_bytes(msg.arm_end_vel_acc_param_config.end_max_linear_vel, &tx_frame.data[0]);
        uint16_to_bytes(msg.arm_end_vel_acc_param_config.end_max_angular_vel, &tx_frame.data[2]);
        uint16_to_bytes(msg.arm_end_vel_acc_param_config.end_max_linear_acc, &tx_frame.data[4]);
        uint16_to_bytes(msg.arm_end_vel_acc_param_config.end_max_angular_acc, &tx_frame.data[6]);
        break;

    // --- 碰撞保护等级配置 ---
    case ArmMsgType::CrashProtectionRatingConfig:
        tx_frame.data[0] = msg.arm_crash_protection_rating_config.joint_1_protection_level;
        tx_frame.data[1] = msg.arm_crash_protection_rating_config.joint_2_protection_level;
        tx_frame.data[2] = msg.arm_crash_protection_rating_config.joint_3_protection_level;
        tx_frame.data[3] = msg.arm_crash_protection_rating_config.joint_4_protection_level;
        tx_frame.data[4] = msg.arm_crash_protection_rating_config.joint_5_protection_level;
        tx_frame.data[5] = msg.arm_crash_protection_rating_config.joint_6_protection_level;
        // [6..7] 置零
        break;

    // --- 夹爪示教器参数配置 ---
    case ArmMsgType::GripperTeachingPendantParamConfig:
        tx_frame.data[0] = msg.arm_gripper_teaching_param_config.teaching_range_per;
        tx_frame.data[1] = msg.arm_gripper_teaching_param_config.max_range_config;
        tx_frame.data[2] = msg.arm_gripper_teaching_param_config.teaching_friction;
        // [3..7] 置零
        break;

    // --- MIT 单关节控制（1~6） ---
    case ArmMsgType::JointMitCtrl1:
    case ArmMsgType::JointMitCtrl2:
    case ArmMsgType::JointMitCtrl3:
    case ArmMsgType::JointMitCtrl4:
    case ArmMsgType::JointMitCtrl5:
    case ArmMsgType::JointMitCtrl6:
    {
        size_t joint_idx = static_cast<size_t>(msg.type) - static_cast<size_t>(ArmMsgType::JointMitCtrl1);
        const ArmMsgJointMitCtrl &mit = msg.arm_joint_mit_ctrl.motors[joint_idx];

        tx_frame.data[0] = (mit.pos_ref >> 8) & 0xFF;
        tx_frame.data[1] = mit.pos_ref & 0xFF;
        tx_frame.data[2] = (mit.vel_ref >> 4) & 0xFF;
        tx_frame.data[3] = ((mit.vel_ref & 0xF) << 4) | ((mit.kp >> 8) & 0x0F);
        tx_frame.data[4] = mit.kp & 0xFF;
        tx_frame.data[5] = (mit.kd >> 4) & 0xFF;
        if (firmwareProtocol() == PiperFirmwareProtocol::V188)
        {
            // S-V1.8-8 及更新：12 位 t_ff，无 CRC。
            tx_frame.data[6] = ((mit.kd & 0xF) << 4) | ((mit.t_ref >> 8) & 0x0F);
            tx_frame.data[7] = mit.t_ref & 0xFF;
        }
        else
        {
            tx_frame.data[6] = ((mit.kd & 0xF) << 4) | ((mit.t_ref >> 4) & 0x0F);
            uint8_t crc =
                (tx_frame.data[0] ^ tx_frame.data[1] ^ tx_frame.data[2] ^ tx_frame.data[3] ^
                 tx_frame.data[4] ^ tx_frame.data[5] ^ tx_frame.data[6]) &
                0x0F;
            tx_frame.data[7] = ((mit.t_ref & 0x0F) << 4) | (crc & 0x0F);
        }
        break;
    }

    // --- 固件读取 ---
    case ArmMsgType::FirmwareRead:
        for (size_t i = 0; i < std::min(msg.firmware_data.size(), size_t(8)); ++i)
            tx_frame.data[i] = msg.firmware_data[i];
        for (size_t i = msg.firmware_data.size(); i < 8; ++i)
            tx_frame.data[i] = 0;
        break;

    // --- 未知/不支持 ---
    default:
        ret = false;
        break;
    }

    if (ret)
    {
        // 每条 Piper 命令都是 8 字节标准帧，其 ID 由消息类型决定，因此调用方只需填写载荷字段。
        tx_frame.can_id = static_cast<canid_t>(msgTypeToCanId(msg.type));
        tx_frame.can_dlc = 8;
    }
    return ret;
}

} // piper_cpp 命名空间
