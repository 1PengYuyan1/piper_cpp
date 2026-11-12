#ifndef PIPER_CPP_STD_CAN_INTERFACE_H
#define PIPER_CPP_STD_CAN_INTERFACE_H

#include "piper_cpp/can_utils.h"
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <functional>
#include <iostream>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <optional>
#include <poll.h>
#include <string>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

namespace piper_cpp
{

/// Linux SocketCAN 原始套接字的轻量 RAII 封装。
///
/// 可选回调会在 `readCanMessage()` 中同步调用，并接收每个有效的 `can_frame`。
/// 本类拥有套接字和唤醒描述符，禁止拷贝。
class StdCanInterface
{
public:
    /// 接收回调：帧数据以及套接字接收时间戳（单位秒）。
    using CanCallback = std::function<void(const struct can_frame&, double)>;

    /// 打开指定名称的 SocketCAN 接口。
    /// @param channel_name 接口名称，例如 `"can0"`。
    /// @param expected_bitrate 当 `judge_flag` 为 true 时要求匹配的比特率。
    /// @param judge_flag 打开前校验接口是否存在、链路是否启用以及比特率是否正确。
    /// @param auto_init 为 true 时立即打开并绑定套接字；否则需手动调用 `init()`。
    /// @param callback `readCanMessage()` 使用的可选帧回调。
    /// @throws std::runtime_error 接口校验或唤醒描述符创建失败时抛出。
    StdCanInterface(
        std::string channel_name = "can0", int expected_bitrate = 1000000, bool judge_flag = true,
        bool auto_init = true, CanCallback callback = nullptr
    )
        : channel_name_(std::move(channel_name)), expected_bitrate_(expected_bitrate), sock_(-1), wake_fd_(-1),
          callback_(std::move(callback))
    {
        // 先完成校验再创建 eventfd：构造函数抛出异常时不会执行析构函数。
        if (judge_flag)
            judgeCanInfo();
        wake_fd_ = makeWakeFd();
        if (auto_init)
            init();
    }

    /// 接管一个已打开的套接字，该套接字每个数据报交付一个 `can_frame`（可以是原始 CAN 套接字，
    /// 也可以是测试中的 socketpair）。本类接管 `socket_fd` 的所有权。该传输对象只能使用一次：
    /// 打开期间 `init()` 是空操作，调用 `close()` 后也无法重新打开。
    explicit StdCanInterface(int socket_fd, CanCallback callback = nullptr)
        : channel_name_(), expected_bitrate_(0), sock_(socket_fd), wake_fd_(makeWakeFd()),
          callback_(std::move(callback))
    {
        int enable = 1;
        if (setsockopt(sock_, SOL_SOCKET, SO_TIMESTAMP, &enable, sizeof(enable)) < 0)
            perror("setsockopt SO_TIMESTAMP");
    }

    // 本类拥有文件描述符，拷贝会导致重复关闭。
    StdCanInterface(const StdCanInterface&) = delete;
    StdCanInterface& operator=(const StdCanInterface&) = delete;

    /// 释放套接字所有权并关闭唤醒描述符。
    ~StdCanInterface()
    {
        close();
        ::close(wake_fd_);
    }

    /// 打开并绑定原始 CAN 套接字。失败时不会保留任何资源，因此后续调用会从头重试，
    /// 而不会把未绑定的套接字误报为已打开。
    /// @return 调用后套接字已打开则返回 true，失败时返回 false。
    bool init()
    {
        if (sock_ != -1)
            return true;
        int fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (fd < 0)
        {
            perror("socket");
            return false;
        }

        int enable = 1;
        if (setsockopt(fd, SOL_SOCKET, SO_TIMESTAMP, &enable, sizeof(enable)) < 0)
            perror("setsockopt SO_TIMESTAMP");

        struct ifreq ifr;
        strncpy(ifr.ifr_name, channel_name_.c_str(), IFNAMSIZ);
        if (ioctl(fd, SIOCGIFINDEX, &ifr) < 0)
        {
            perror("ioctl");
            ::close(fd);
            return false;
        }

        addr_.can_family = AF_CAN;
        addr_.can_ifindex = ifr.ifr_ifindex;
        if (bind(fd, (struct sockaddr*)&addr_, sizeof(addr_)) < 0)
        {
            perror("bind");
            ::close(fd);
            return false;
        }
        drainWake(); // 上一次会话遗留的中断通知不能取消本次的第一次读取。
        sock_ = fd;
        return true;
    }

    /// 关闭 CAN 套接字；可安全重复调用。
    void close()
    {
        if (sock_ >= 0)
        {
            ::close(sock_);
            sock_ = -1;
        }
    }

    /// 校验配置的接口存在、已启用，且比特率符合预期。
    /// @throws std::runtime_error 任一项检查失败时抛出。
    void judgeCanInfo()
    {
        if (!isInterfaceAvailable())
            throw std::runtime_error("CAN interface " + channel_name_ + " not found");
        if (!piper_cpp::interfaceIsUp(channel_name_))
            throw std::runtime_error("CAN interface " + channel_name_ + " is not up");
        auto br = piper_cpp::getInterfaceBitrate(channel_name_);
        if (!br || *br != expected_bitrate_)
            throw std::runtime_error(
                "CAN bitrate mismatch: expected " + std::to_string(expected_bitrate_) + ", got " +
                std::to_string(br.value_or(-1))
            );
    }

    /// 阻塞等待一个帧到达并交给回调，或等待 `interruptRead()` 被调用。仅在帧已交付给回调时
    /// 返回 true；发生中断、收到不足一个完整 `can_frame` 的数据报（已丢弃）或套接字已失效
    /// （接口关闭、对端消失）时返回 false，套接字失效后 `isOpen()` 为 false。
    bool readCanMessage()
    {
        if (sock_ < 0)
            return false;

        struct pollfd fds[2] = {
            {sock_,    POLLIN, 0},
            {wake_fd_, POLLIN, 0}
        };
        int ready;
        do
        {
            ready = poll(fds, 2, -1);
        } while (ready < 0 && errno == EINTR);
        if (ready < 0)
            return false;
        if (fds[1].revents & POLLIN)
        {
            drainWake();
            return false;
        }

        struct can_frame frame;
        struct msghdr msg = {};
        struct iovec iov;
        char ctrlmsg[CMSG_SPACE(sizeof(struct timeval))];

        iov.iov_base = &frame;
        iov.iov_len = sizeof(frame);

        msg.msg_iov = &iov;
        msg.msg_iovlen = 1;
        msg.msg_control = ctrlmsg;
        msg.msg_controllen = sizeof(ctrlmsg);

        ssize_t nbytes = recvmsg(sock_, &msg, 0);
        if (nbytes < 0 && (errno == EAGAIN || errno == EINTR))
            return false;
        if (nbytes <= 0)
        {
            // 错误或 EOF：套接字会在每次 poll 时持续报告该状态，因此直接关闭，避免调用方空转。
            if (nbytes < 0)
                perror("recvmsg");
            close();
            return false;
        }
        if (nbytes != static_cast<ssize_t>(sizeof(frame)))
            return false;

        double timestamp = 0.0;
        struct timeval tv;
        memset(&tv, 0, sizeof(tv));
        for (struct cmsghdr* cmsg = CMSG_FIRSTHDR(&msg); cmsg != nullptr; cmsg = CMSG_NXTHDR(&msg, cmsg))
        {
            if (cmsg->cmsg_level == SOL_SOCKET && cmsg->cmsg_type == SO_TIMESTAMP)
            {
                memcpy(&tv, CMSG_DATA(cmsg), sizeof(tv));
                timestamp = tv.tv_sec + tv.tv_usec / 1e6;
                break;
            }
        }

        if (callback_)
        {
            callback_(frame, timestamp);
            return true;
        }
        return false;
    }

    /// 当前拥有且已打开 CAN 套接字时返回 true。
    bool isOpen() const { return sock_ >= 0; }

    /// 唤醒阻塞在 `readCanMessage()` 中的线程，使其返回 false。可从任意线程安全调用。
    /// 如果当前没有读取操作在进行，则下一次 `readCanMessage()` 会返回一次 false。
    void interruptRead() { eventfd_write(wake_fd_, 1); }

    /// 替换接收回调。该操作不与 `readCanMessage()` 同步；请在开始读取前设置。
    void setCallback(CanCallback callback) { callback_ = std::move(callback); }

    /// 发送一个经典 CAN 帧。
    /// @param id 标准 11 位 CAN 标识符。
    /// @param data 数据区字节；最多发送 8 字节。
    /// @return 写入成功返回 true；套接字已关闭或写入失败时返回 false。
    bool sendCanMessage(uint32_t id, const std::vector<uint8_t>& data)
    {
        if (sock_ < 0)
            return false;
        struct can_frame frame
        {
        };
        frame.can_id = id;
        frame.can_dlc = std::min((size_t)8, data.size());
        std::copy(data.begin(), data.begin() + frame.can_dlc, frame.data);
        return write(sock_, &frame, sizeof(frame)) > 0;
    }

    /// 发现 CAN 接口并仅返回接口名称。
    static std::vector<std::string> getCanPorts()
    {
        std::vector<std::string> ports;
        for (const auto& p : piper_cpp::findPorts())
            ports.push_back(p.first);
        return ports;
    }

    /// 返回指定接口的状态、类型和比特率摘要，便于阅读和打印。
    static std::string getCanPortInfo(const std::string& iface)
    {
        std::ifstream op("/sys/class/net/" + iface + "/operstate");
        std::ifstream tp("/sys/class/net/" + iface + "/type");
        auto bitrate = piper_cpp::getInterfaceBitrate(iface);
        std::string state = op ? std::string((std::istreambuf_iterator<char>(op)), {}) : "?";
        std::string type = tp ? std::string((std::istreambuf_iterator<char>(tp)), {}) : "?";
        return "CAN port " + iface + ": State=" + state + ", Type=" + type +
               ", Bitrate=" + (bitrate ? std::to_string(*bitrate) : "Unknown");
    }

private:
    /// 检查接口是否出现在 `/sys/class/net` 下。
    bool isInterfaceAvailable()
    {
        std::ifstream f("/sys/class/net/" + channel_name_ + "/operstate");
        return f.good();
    }

    /// 创建用于唤醒阻塞中 `readCanMessage()` 的 eventfd。
    /// @throws std::runtime_error 描述符创建失败时抛出。
    static int makeWakeFd()
    {
        int fd = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
        if (fd < 0)
            throw std::runtime_error(std::string("eventfd: ") + strerror(errno));
        return fd;
    }

    /// 以非阻塞方式消费一个待处理的唤醒通知。
    void drainWake()
    {
        eventfd_t value;
        (void)eventfd_read(wake_fd_, &value);
    }

    std::string channel_name_;
    int expected_bitrate_;
    int sock_;
    int wake_fd_;
    struct sockaddr_can addr_
    {
    };
    CanCallback callback_;
};

} // piper_cpp 命名空间

#endif // PIPER_CPP_STD_CAN_INTERFACE_H
