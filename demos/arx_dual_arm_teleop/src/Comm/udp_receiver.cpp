#include "Comm/udp_receiver.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>

namespace teleop {

namespace {

bool isValidPosePacket(const MasterPosePacket& p) {
    return p.magic == kPosePacketMagic &&
           std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
           std::isfinite(p.roll) && std::isfinite(p.pitch) && std::isfinite(p.yaw) &&
           std::isfinite(p.gripper);
}

} // namespace

UdpReceiver::~UdpReceiver() { close(); }

bool UdpReceiver::open(int port) {
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) {
        std::perror("socket");
        return false;
    }

    int reuse = 1;
    int rcvbuf = 4096;
    ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    ::setsockopt(fd_, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
    ::fcntl(fd_, F_SETFL, ::fcntl(fd_, F_GETFL, 0) | O_NONBLOCK);

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(static_cast<uint16_t>(port));
    if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        std::perror("bind");
        close();
        return false;
    }
    return true;
}

void UdpReceiver::close() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

bool UdpReceiver::recvLatest(MasterPosePacket& out) {
    bool got = false;
    MasterPosePacket tmp{};
    while (true) {
        ssize_t n = ::recvfrom(fd_, &tmp, sizeof(tmp), MSG_DONTWAIT, nullptr, nullptr);
        if (n <= 0) break;
        if (n == static_cast<ssize_t>(sizeof(tmp)) && isValidPosePacket(tmp)) {
            out = tmp;
            got = true;
        }
    }
    return got;
}

} // namespace teleop
