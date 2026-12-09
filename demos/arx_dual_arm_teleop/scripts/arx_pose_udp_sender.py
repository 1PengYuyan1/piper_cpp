#!/usr/bin/env python3
"""ARX5（ROS 1）-> PiPER（UDP）事件驱动末端位姿转发脚本（支持单臂或双臂单进程运行）。

通信协议（64 字节，小端序，与 B 机 UdpReceiver::MasterPosePacket 完全一致）：
    uint32  magic             = 0x50525841（ASCII "AXRP"，用于校验包类型）
    uint32  seq               = 单调递增帧序号（左右臂各自独立计数）
    float64 x, y, z           = ARX5 基坐标系下的末端位置（单位：m）
    float64 roll, pitch, yaw  = ARX5 基坐标系下的 KDL sxyz 欧拉角（单位：rad）
    float64 gripper           = 原始 msg.gripper * gripper_scale 并限幅到 [0.0, gripper_max]
"""

import argparse
import socket
import struct
import time

import rospy
from arm_control.msg import PosCmd

# 协议魔数与结构体格式：2 个 uint32 + 7 个 float64 = 8 + 56 = 64 字节
PACKET_MAGIC = 0x50525841
PACKET_FMT = "<II7d"
PACKET_SIZE = struct.calcsize(PACKET_FMT)
# ROS 话题断流判定阈值（秒），超过该时长未收到新帧则打印看门狗告警
STALE_TIMEOUT_SEC = 0.2


class ArmPoseChannel:
    """单臂事件驱动 UDP 位姿转发通道。

    订阅一路 arm_control/PosCmd 话题，在回调函数中直接打包并发送 UDP，
    避免定时轮询引入额外延迟，从而以主臂原生 ~200 Hz 频率转发给 B 机。
    """

    def __init__(self, label, topic, target_ip, port, max_rate_hz, gripper_scale, gripper_max, sock):
        """初始化单臂转发通道并注册低延迟 ROS 订阅者。"""
        self.label = label
        self.topic = topic
        self.target = (target_ip, port)
        # max_rate_hz <= 0 表示不限频，按 ROS 原生回调频率直发
        self.min_interval = (1.0 / max_rate_hz) if max_rate_hz > 0.0 else 0.0
        self.gripper_scale = gripper_scale
        self.gripper_max = gripper_max
        self._sock = sock

        # 运行态统计与看门狗时间戳（使用单调时钟避免系统校时跳变）
        self._seq = 0
        self._last_rx = 0.0
        self._last_tx = 0.0
        self._last_log = 0.0
        self._tx_since_log = 0
        self._streaming = False

        # queue_size=1 仅保留最新帧防止旧帧堆积；tcp_nodelay=True 消除 TCPROS Nagle 延迟
        self._sub = rospy.Subscriber(
            self.topic,
            PosCmd,
            self._pose_cb,
            queue_size=1,
            tcp_nodelay=True,
        )
        rospy.loginfo(
            "[%s] ready: %s -> udp://%s:%d (magic=0x%08X, max_rate=%s, gripper_scale=%.2f, tcp_nodelay=True)",
            self.label,
            self.topic,
            self.target[0],
            self.target[1],
            PACKET_MAGIC,
            f"{max_rate_hz:.1f}Hz" if max_rate_hz > 0.0 else "native",
            self.gripper_scale,
        )

    def _pose_cb(self, msg):
        """ROS 话题回调：收到一帧主臂位姿后立即打包并通过 UDP 发出。"""
        now = time.monotonic()
        self._last_rx = now

        # 若设置了发送频率上限，则按最小发送间隔做节流
        if self.min_interval > 0.0 and (now - self._last_tx) < self.min_interval:
            return

        # 注意：arx.cpp 发布 PosCmd 时写入的是原始 current_pos[6]（约 0~0.64），
        # 未像 JointState 那样乘 5；此处显式按 gripper_scale 缩放并限幅，与 B 机量纲对齐。
        gripper = max(0.0, min(self.gripper_max, float(msg.gripper) * self.gripper_scale))
        packet = struct.pack(
            PACKET_FMT,
            PACKET_MAGIC,
            self._seq,
            float(msg.x),
            float(msg.y),
            float(msg.z),
            float(msg.roll),
            float(msg.pitch),
            float(msg.yaw),
            gripper,
        )
        try:
            self._sock.sendto(packet, self.target)
        except OSError as exc:
            rospy.logwarn_throttle(2.0, "[%s] UDP sendto(%s:%d) failed: %s", self.label, self.target[0], self.target[1], exc)
            return

        self._last_tx = now
        self._tx_since_log += 1

        # 首次收包时输出激活提示，之后每隔 1 秒汇总打印一次实际发送频率与位姿
        if not self._streaming:
            self._streaming = True
            self._last_log = now
            self._tx_since_log = 0
            rospy.loginfo("[%s] Receiving %s; event-driven pose UDP forwarding active.", self.label, self.topic)
        elif (now - self._last_log) >= 1.0:
            dt = now - self._last_log
            hz = self._tx_since_log / dt if dt > 0 else 0.0
            rospy.loginfo(
                "[%s] TX udp://%s:%d %.0fHz seq=%u xyz=(%+.3f,%+.3f,%+.3f) rpy=(%+.3f,%+.3f,%+.3f) g=%.3f",
                self.label,
                self.target[0],
                self.target[1],
                hz,
                self._seq,
                msg.x,
                msg.y,
                msg.z,
                msg.roll,
                msg.pitch,
                msg.yaw,
                gripper,
            )
            self._last_log = now
            self._tx_since_log = 0

        # 32 位无符号序号循环递增
        self._seq = (self._seq + 1) & 0xFFFFFFFF

    def check_watchdog(self, now):
        """检查 ROS 话题是否断流；事件驱动下断流即自动停发，这里负责输出告警日志。"""
        if self._streaming and (now - self._last_rx) > STALE_TIMEOUT_SEC:
            self._streaming = False
            rospy.logwarn(
                "[%s] No new message on %s for %.3fs (> %.2fs); UDP stream stopped.",
                self.label,
                self.topic,
                now - self._last_rx,
                STALE_TIMEOUT_SEC,
            )


def parse_args(argv):
    """解析命令行参数（已剔除 ROS 重映射参数）。"""
    parser = argparse.ArgumentParser(
        description="Low-latency ARX5 PosCmd -> 64-byte UDP pose forwarder (single or dual arm)."
    )
    parser.add_argument("--target-ip", required=True, help="B 机（PiPER）目标 IPv4 地址。")
    parser.add_argument("--port", type=int, default=15001, help="右臂目标 UDP 端口（默认 15001，设 0 禁用）。")
    parser.add_argument("--topic", default="/master/pose_right", help="右臂 PosCmd 话题名。")
    parser.add_argument("--left-port", type=int, default=0, help="左臂目标 UDP 端口（如 15002，设 0 禁用）。")
    parser.add_argument("--left-topic", default="/master/pose_left", help="左臂 PosCmd 话题名。")
    parser.add_argument("--rate", type=float, default=0.0, help="最大发送频率 Hz（默认 0 = 原生 ~200 Hz）。")
    parser.add_argument("--gripper-scale", type=float, default=5.0, help="原始 PosCmd.gripper 缩放系数（默认 5.0）。")
    parser.add_argument("--gripper-max", type=float, default=5.0, help="缩放后的夹爪限幅上限（默认 5.0）。")
    return parser.parse_args(argv)


def main():
    """节点入口：创建共享 UDP 套接字、挂载右/左臂通道并运行 10 Hz 看门狗循环。"""
    args = parse_args(rospy.myargv()[1:])
    rospy.init_node("arx_pose_udp_sender", anonymous=True)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    channels = []
    if args.port > 0:
        channels.append(
            ArmPoseChannel("RIGHT", args.topic, args.target_ip, args.port, args.rate, args.gripper_scale, args.gripper_max, sock)
        )
    if args.left_port > 0:
        channels.append(
            ArmPoseChannel("LEFT", args.left_topic, args.target_ip, args.left_port, args.rate, args.gripper_scale, args.gripper_max, sock)
        )

    # 主线程仅以 10 Hz 巡检断流看门狗，实际转发在 ROS 订阅回调线程中事件驱动完成
    rate = rospy.Rate(10.0)
    try:
        while not rospy.is_shutdown():
            now = time.monotonic()
            for ch in channels:
                ch.check_watchdog(now)
            rate.sleep()
    except rospy.ROSInterruptException:
        pass
    finally:
        sock.close()


if __name__ == "__main__":
    main()
