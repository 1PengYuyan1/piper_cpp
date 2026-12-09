#!/usr/bin/env python3
"""Event-driven ROS 1 -> UDP end-effector pose forwarder (single or dual ARX5 -> PiPER).

Packet format (64 bytes, little-endian, matching B-machine UdpReceiver):
    uint32  magic    = 0x50525841  (ASCII "AXRP")
    uint32  seq      = monotonic sequence number (per arm)
    float64 x, y, z  = ARX5 end-effector position in base frame (m)
    float64 roll, pitch, yaw = KDL sxyz Euler orientation in base frame (rad)
    float64 gripper  = msg.gripper * gripper_scale, clamped to [0.0, gripper_max]
"""

import argparse
import socket
import struct
import time

import rospy
from arm_control.msg import PosCmd

PACKET_MAGIC = 0x50525841
PACKET_FMT = "<II7d"
PACKET_SIZE = struct.calcsize(PACKET_FMT)  # 64 bytes
STALE_TIMEOUT_SEC = 0.2


class ArmPoseChannel:
    """Single-arm event-driven UDP pose forwarding channel."""

    def __init__(self, label, topic, target_ip, port, max_rate_hz, gripper_scale, gripper_max, sock):
        self.label = label
        self.topic = topic
        self.target = (target_ip, port)
        self.min_interval = (1.0 / max_rate_hz) if max_rate_hz > 0.0 else 0.0
        self.gripper_scale = gripper_scale
        self.gripper_max = gripper_max
        self._sock = sock

        self._seq = 0
        self._last_rx = 0.0
        self._last_tx = 0.0
        self._last_log = 0.0
        self._tx_since_log = 0
        self._streaming = False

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
        now = time.monotonic()
        self._last_rx = now
        if self.min_interval > 0.0 and (now - self._last_tx) < self.min_interval:
            return

        # arx.cpp publishes raw current_pos[6] on PosCmd (unlike JointState which multiplies by 5).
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

        self._seq = (self._seq + 1) & 0xFFFFFFFF

    def check_watchdog(self, now):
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
    parser = argparse.ArgumentParser(
        description="Low-latency ARX5 PosCmd -> 64-byte UDP pose forwarder (single or dual arm)."
    )
    parser.add_argument("--target-ip", required=True, help="Destination IPv4 address of B machine (PiPER).")
    parser.add_argument("--port", type=int, default=15001, help="Right-arm UDP port (default: 15001, 0 disables).")
    parser.add_argument("--topic", default="/master/pose_right", help="Right-arm PosCmd topic.")
    parser.add_argument("--left-port", type=int, default=0, help="Left-arm UDP port (e.g. 15002, 0 disables).")
    parser.add_argument("--left-topic", default="/master/pose_left", help="Left-arm PosCmd topic.")
    parser.add_argument("--rate", type=float, default=0.0, help="Max UDP rate in Hz (default: 0 = native ~200 Hz).")
    parser.add_argument("--gripper-scale", type=float, default=5.0, help="Scale factor for raw PosCmd.gripper (default: 5.0).")
    parser.add_argument("--gripper-max", type=float, default=5.0, help="Upper clamp after scaling (default: 5.0).")
    return parser.parse_args(argv)


def main():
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
