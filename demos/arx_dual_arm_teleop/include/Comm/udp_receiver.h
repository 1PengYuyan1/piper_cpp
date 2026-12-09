#pragma once

#include <cstdint>

namespace teleop {

constexpr uint32_t kPosePacketMagic = 0x50525841u; // "AXRP"

/// A 机 ARX5 主臂发送的 64 字节末端位姿 UDP 数据包（小端序）
struct __attribute__((packed)) MasterPosePacket {
    uint32_t magic;
    uint32_t seq;
    double x;       // m
    double y;       // m
    double z;       // m
    double roll;    // rad (sxyz)
    double pitch;   // rad (sxyz)
    double yaw;     // rad (sxyz)
    double gripper; // 缩放后的夹爪开合量 (0..5)
};
static_assert(sizeof(MasterPosePacket) == 64, "MasterPosePacket must be 64 bytes");

/// 非阻塞 UDP 位姿包接收器（小缓冲 + 排空取最新帧）
class UdpReceiver {
public:
    UdpReceiver() = default;
    ~UdpReceiver();

    UdpReceiver(const UdpReceiver&) = delete;
    UdpReceiver& operator=(const UdpReceiver&) = delete;

    /// 创建并绑定非阻塞 UDP 监听端口
    bool open(int port);

    /// 关闭当前 UDP 套接字
    void close();

    /// 排空接收缓冲，仅输出最新 1 帧有效的 AXRP 位姿包
    bool recvLatest(MasterPosePacket& out);

private:
    int fd_ = -1;
};

} // namespace teleop
