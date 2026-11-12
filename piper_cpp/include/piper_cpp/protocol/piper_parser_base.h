#pragma once
#include "piper_cpp/piper_params.h"
#include "piper_cpp/types/types.h"
#include <linux/can.h> // can_frame 结构体定义
#include <memory>

namespace piper_cpp
{

/// `PiperInterfaceV2` 使用的抽象总线协议编解码接口。
///
/// 具体解析器负责在 Linux `can_frame` 与 SDK 内部使用的逻辑消息 `PiperMessage` 之间转换。
class PiperParserBase
{
public:
    /// 允许通过基类指针安全删除派生对象。
    virtual ~PiperParserBase() = default;

    /// 将一个 CAN 帧解码到 `msg`。
    /// @param rx_frame 从总线接收到的帧。
    /// @param timestamp 接收时间戳，单位：Unix 纪元秒。
    /// @param msg 输出消息；仅在解码成功时写入。
    /// @return 帧有效且协议受支持时返回 true。
    virtual bool decodeMessage(const struct can_frame& rx_frame, double timestamp, PiperMessage& msg) = 0;

    /// 将一条逻辑消息编码为 CAN 帧。
    /// @param msg 待编码消息。
    /// @param tx_frame 输出帧；成功时填充 ID、DLC 和数据区。
    /// @return 消息类型受支持且编码完整时返回 true。
    virtual bool encodeMessage(const PiperMessage& msg, struct can_frame& tx_frame) = 0;

    /// 返回该解析器实现的协议版本。
    virtual uint8_t getProtocolVersion() const = 0;

    /// 选择 Piper 固件对应的 MIT/运动模式线协议。
    virtual void setFirmwareProtocol(PiperFirmwareProtocol protocol) = 0;
};

} // piper_cpp 命名空间
