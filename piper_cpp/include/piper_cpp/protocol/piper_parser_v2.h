#pragma once
#include <atomic>

#include "piper_cpp/protocol/piper_parser_base.h"

namespace piper_cpp
{

/// AgileX Piper v2 协议编解码器。
///
/// 可解码反馈/状态帧，并编码 SDK 支持的运动、参数、夹爪和 MIT 控制命令。
class PiperParserV2 : public PiperParserBase
{
public:
    /// 返回协议版本 2。
    uint8_t getProtocolVersion() const override { return 2; }

    /// 解码一个 v2 CAN 帧。ID 不受支持、帧过长或数据被截断时返回 false。
    bool decodeMessage(const struct can_frame& rx_frame, double timestamp, PiperMessage& msg) override;

    /// 编码一条 v2 命令。不支持的消息类型会被拒绝。
    bool encodeMessage(const PiperMessage& msg, struct can_frame& tx_frame) override;

    void setFirmwareProtocol(PiperFirmwareProtocol protocol) override
    {
        firmware_protocol_.store(protocol, std::memory_order_relaxed);
    }

    PiperFirmwareProtocol firmwareProtocol() const
    {
        return firmware_protocol_.load(std::memory_order_relaxed);
    }

private:
    std::atomic<PiperFirmwareProtocol> firmware_protocol_{PiperFirmwareProtocol::Default};
};

} // piper_cpp 命名空间
