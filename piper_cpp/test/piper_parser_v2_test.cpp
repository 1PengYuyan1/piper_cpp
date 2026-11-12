// V2 线上协议的基准帧测试：验证解码器接受哪些帧、如何解释有符号字段，以及编码器能否独立生成完整帧。

#include "piper_cpp/protocol/piper_parser_v2.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <initializer_list>
#include <linux/can.h>

using piper_cpp::ArmMsgType;
using piper_cpp::CtrlMode;
using piper_cpp::MitMode;
using piper_cpp::MoveMode;
using piper_cpp::PiperFirmwareProtocol;
using piper_cpp::PiperParamManager;
using piper_cpp::PiperMessage;
using piper_cpp::PiperParserV2;

namespace
{

/// 使用给定 ID 和数据字节构造一个 CAN 帧。
can_frame frame(uint32_t id, std::initializer_list<uint8_t> bytes)
{
    can_frame f{};
    f.can_id = id;
    f.can_dlc = static_cast<uint8_t>(bytes.size());
    std::copy(bytes.begin(), bytes.end(), f.data);
    return f;
}

} // 匿名命名空间

// 验证标志位、扩展帧 ID 和保留 ID 位都会被拒绝。
TEST(PiperParserV2, RejectsFramesThatAreNotStandardData)
{
    PiperParserV2 parser;
    PiperMessage msg;
    const auto joints = frame(0x2A5, {0, 0, 0, 1, 0, 0, 0, 2});
    ASSERT_TRUE(parser.decodeMessage(joints, 0.0, msg));

    // 标志位，以及 11 位 ID 与标志位之间的保留位；仅靠掩码会隐藏该位的问题。
    for (canid_t bit : {CAN_RTR_FLAG, CAN_EFF_FLAG, CAN_ERR_FLAG, canid_t{0x800}})
    {
        can_frame f = joints;
        f.can_id |= bit;
        EXPECT_FALSE(parser.decodeMessage(f, 0.0, msg)) << "bit 0x" << std::hex << bit;
        EXPECT_EQ(msg.type, ArmMsgType::Unknown);
    }
}

// 验证 DLC 大于经典 CAN 帧长度时不会越界读取数据。
TEST(PiperParserV2, RejectsDlcAboveClassicFrameSize)
{
    PiperParserV2 parser;
    PiperMessage msg;
    // 固件数据块按 DLC 拷贝，因此 DLC 过大时会越过缓冲区读取。
    auto f = frame(0x4AF, {'S', '-', 'V', '1', '.', '5', '-', '2'});
    f.can_dlc = 9;
    EXPECT_FALSE(parser.decodeMessage(f, 0.0, msg));
}

// 验证逐消息的最小长度检查，以及未使用原始字节的零填充。
TEST(PiperParserV2, RejectsPayloadShorterThanTheFieldsRead)
{
    PiperParserV2 parser;
    PiperMessage msg;

    // 关节反馈会读取全部八个字节。
    EXPECT_FALSE(parser.decodeMessage(frame(0x2A5, {}), 0.0, msg));
    EXPECT_FALSE(parser.decodeMessage(frame(0x2A5, {0, 0, 0, 1, 0, 0, 0}), 0.0, msg));
    EXPECT_TRUE(parser.decodeMessage(frame(0x2A5, {0, 0, 0, 1, 0, 0, 0, 2}), 0.0, msg));

    // 夹爪反馈读取七个字节，因此七字节帧是完整的，六字节帧则不完整。
    EXPECT_FALSE(parser.decodeMessage(frame(0x2A8, {0, 0, 0, 1, 0, 0}), 0.0, msg));
    EXPECT_TRUE(parser.decodeMessage(frame(0x2A8, {0, 0, 0, 1, 0, 0, 0}), 0.0, msg));
    EXPECT_EQ(msg.gripper_feedback.mode, 0);
    EXPECT_TRUE(parser.decodeMessage(
        frame(0x2A8, {0, 0, 0, 1, 0, 0, 0x40, 0x01}), 0.0, msg
    ));
    EXPECT_EQ(msg.gripper_feedback.mode, 1);

    // 固件文本以任意长度的数据块到达；只保留总线上的实际字节，类型字段和原始副本中都如此。
    msg.raw_data[3] = 0xAA; // 同一消息对象上一次解码遗留的旧字节。
    ASSERT_TRUE(parser.decodeMessage(frame(0x4AF, {'S', '-', 'V'}), 0.0, msg));
    EXPECT_EQ(msg.firmware_data, (std::vector<uint8_t>{'S', '-', 'V'}));
    EXPECT_EQ(msg.raw_data[2], 'V');
    EXPECT_EQ(msg.raw_data[3], 0);
}

// 验证电机电流的符号扩展，以及由此计算出的力矩值。
TEST(PiperParserV2, MotorCurrentIsSigned)
{
    PiperParserV2 parser;
    PiperMessage msg;
    // 关节 1 高速反馈：速度 0、电流 -100 mA（0xFF9C）、位置 0。
    ASSERT_TRUE(parser.decodeMessage(frame(0x251, {0, 0, 0xFF, 0x9C, 0, 0, 0, 0}), 0.0, msg));
    EXPECT_EQ(msg.high_spd_feedbacks[0].current, -100);
    EXPECT_FLOAT_EQ(msg.high_spd_feedbacks[0].effort, -472.5f)
        << "effort must include the Piper k*b*c scale and keep the current sign";
}

// 验证编码器会自行推导总线 ID/DLC，并生成大端数据区。
TEST(PiperParserV2, EncoderDerivesIdAndDlcFromType)
{
    PiperParserV2 parser;
    PiperMessage msg;
    msg.type = ArmMsgType::JointCtrl12;
    msg.arm_joint_ctrl.joint_1 = 1000;

    can_frame tx{};
    ASSERT_TRUE(parser.encodeMessage(msg, tx));
    EXPECT_EQ(tx.can_id, 0x155u);
    EXPECT_EQ(tx.can_dlc, 8);
    EXPECT_EQ(tx.data[0], 0x00); // 1000 = 0x000003E8，大端序。
    EXPECT_EQ(tx.data[1], 0x00);
    EXPECT_EQ(tx.data[2], 0x03);
    EXPECT_EQ(tx.data[3], 0xE8);
}

// 验证 MotionCtrl_2 安装姿态字段的编码/解码往返一致性。
TEST(PiperParserV2, MotionCtrl2RoundTripsInstallationPos)
{
    PiperParserV2 parser;
    PiperMessage msg;
    msg.type = ArmMsgType::MotionCtrl2;
    msg.arm_motion_ctrl_2.move_spd_rate_ctrl = 30;
    msg.arm_motion_ctrl_2.installation_pos = 3;

    can_frame tx{};
    ASSERT_TRUE(parser.encodeMessage(msg, tx));
    EXPECT_EQ(tx.can_id, 0x151u);

    PiperMessage back;
    ASSERT_TRUE(parser.decodeMessage(tx, 0.0, back));
    EXPECT_EQ(back.arm_motion_ctrl_2.move_spd_rate_ctrl, 30);
    EXPECT_EQ(back.arm_motion_ctrl_2.installation_pos, 3);
}

TEST(PiperParserV2, V188UsesTwelveBitMitTorqueWithoutCrc)
{
    PiperParserV2 parser;
    parser.setFirmwareProtocol(PiperFirmwareProtocol::V188);

    PiperMessage msg;
    msg.type = ArmMsgType::JointMitCtrl1;
    msg.arm_joint_mit_ctrl.motors[0] = ArmMsgJointMitCtrl{
        0x1234, 0x0ABC, 0x0DEF, 0x0456, 0x0789, 0
    };

    can_frame tx{};
    ASSERT_TRUE(parser.encodeMessage(msg, tx));
    const std::vector<uint8_t> expected{0x12, 0x34, 0xAB, 0xCD, 0xEF, 0x45, 0x67, 0x89};
    EXPECT_TRUE(std::equal(expected.begin(), expected.end(), std::begin(tx.data)));
}

TEST(PiperParserV2, V188MapsLogicalMitModeToWireCodeZeroSix)
{
    PiperParserV2 parser;
    parser.setFirmwareProtocol(PiperFirmwareProtocol::V188);

    PiperMessage msg;
    msg.type = ArmMsgType::MotionCtrl2;
    msg.arm_motion_ctrl_2 = ArmMsgMotionCtrl_2{
        static_cast<uint8_t>(CtrlMode::CanCmd), static_cast<uint8_t>(MoveMode::MoveM),
        50, static_cast<uint8_t>(MitMode::MIT), 0, 0
    };

    can_frame tx{};
    ASSERT_TRUE(parser.encodeMessage(msg, tx));
    EXPECT_EQ(tx.data[1], 0x06);
    EXPECT_EQ(tx.data[3], 0xAD);

    PiperMessage decoded;
    ASSERT_TRUE(parser.decodeMessage(tx, 0.0, decoded));
    EXPECT_EQ(decoded.arm_motion_ctrl_2.move_mode, static_cast<uint8_t>(MoveMode::MoveM));
}

TEST(PiperParserV2, V188MapsModesFeedbackSixToLogicalMoveM)
{
    PiperParserV2 parser;
    parser.setFirmwareProtocol(PiperFirmwareProtocol::V188);
    PiperMessage msg;
    ASSERT_TRUE(parser.decodeMessage(
        frame(0x2A1, {0x01, 0x00, 0x06, 0, 0, 0, 0, 0}), 0.0, msg
    ));
    EXPECT_EQ(
        msg.arm_status_msgs.mode_feed,
        piper_cpp::ArmMsgFeedbackStatusEnum::ModeFeed::MOVE_M
    );
}

TEST(PiperParserV2, FirmwareVersionSelectsMitProtocolProfile)
{
    EXPECT_EQ(
        PiperParamManager::firmwareProtocolFromVersion("S-V1.8-2"),
        PiperFirmwareProtocol::Default
    );
    EXPECT_EQ(
        PiperParamManager::firmwareProtocolFromVersion("S-V1.8-7"),
        PiperFirmwareProtocol::V183
    );
    EXPECT_EQ(
        PiperParamManager::firmwareProtocolFromVersion("S-V1.8-8"),
        PiperFirmwareProtocol::V188
    );
    EXPECT_EQ(
        PiperParamManager::firmwareProtocolFromVersion("S-V1.9-1"),
        PiperFirmwareProtocol::V188
    );
    EXPECT_FALSE(PiperParamManager::firmwareProtocolFromVersion("invalid"));
}
