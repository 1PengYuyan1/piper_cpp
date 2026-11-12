// 使用 socketpair 而非 CAN 适配器测试 StdCanInterface：写入对端的每条记录都会以单个 can_frame
// 到达被接管的一端，与原始 CAN 套接字的交付方式完全一致。SOCK_SEQPACKET 像数据报套接字一样
// 保留记录边界，并且不同于 SOCK_DGRAM，会在对端关闭时通知存活方。

#include "piper_cpp/std_can_interface.h"

#include <gtest/gtest.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <future>
#include <linux/can.h>
#include <sys/socket.h>
#include <thread>
#include <vector>

using namespace std::chrono_literals;
using piper_cpp::StdCanInterface;

namespace
{

/// 创建一个已连接的 socketpair，用于在没有硬件的情况下测试 CAN 传输层。
/// @return `{adopted, peer}`：前者交给 `StdCanInterface`，后者保持原始描述符。
std::pair<int, int> makeSocketPair()
{
    int sv[2];
    if (socketpair(AF_UNIX, SOCK_SEQPACKET, 0, sv) != 0)
        throw std::runtime_error("socketpair failed");
    return {sv[0], sv[1]};
}

struct RawFd
{
    int fd; ///< 由本对象拥有的文件描述符。

    /// 离开作用域时关闭描述符。
    ~RawFd() { ::close(fd); }
};

} // 匿名命名空间

// 验证 `interruptRead()` 能唤醒阻塞在静默套接字上的接收调用。
TEST(StdCanInterface, InterruptReadUnblocksSilentSocket)
{
    auto [adopted, peer] = makeSocketPair();
    RawFd peer_guard{peer};
    StdCanInterface can(adopted, [](const can_frame&, double) {});

    auto result = std::async(std::launch::async, [&] { return can.readCanMessage(); });
    ASSERT_EQ(result.wait_for(100ms), std::future_status::timeout) << "read should block while the bus is silent";

    can.interruptRead();
    ASSERT_EQ(result.wait_for(1s), std::future_status::ready) << "interruptRead() must wake the blocked read";
    EXPECT_FALSE(result.get());
}

// 验证待处理的中断只取消一次读取，不会丢弃已排队的数据帧。
TEST(StdCanInterface, PendingInterruptCancelsOnlyTheNextRead)
{
    auto [adopted, peer] = makeSocketPair();
    RawFd peer_guard{peer};
    int frames = 0;
    StdCanInterface can(adopted, [&](const can_frame&, double) { ++frames; });

    can.interruptRead();
    can_frame f{};
    f.can_dlc = 1;
    ASSERT_EQ(::send(peer, &f, sizeof(f), 0), static_cast<ssize_t>(sizeof(f)));

    // 中断优先于队列中的流量，因此即使总线繁忙，断开连接仍能停止读取线程；中断随后会被消费，
    // 且不能吞掉其后的帧。
    EXPECT_FALSE(can.readCanMessage());
    EXPECT_TRUE(can.readCanMessage());
    EXPECT_EQ(frames, 1);
}

// 验证截断的数据报会被丢弃，同时套接字仍可继续使用。
TEST(StdCanInterface, ShortRecordIsDroppedWithoutClosing)
{
    auto [adopted, peer] = makeSocketPair();
    RawFd peer_guard{peer};
    int frames = 0;
    StdCanInterface can(adopted, [&](const can_frame&, double) { ++frames; });

    const uint8_t partial[5] = {};
    ASSERT_EQ(::send(peer, partial, sizeof(partial), 0), 5);
    EXPECT_FALSE(can.readCanMessage());
    EXPECT_EQ(frames, 0);
    EXPECT_TRUE(can.isOpen());

    can_frame f{};
    ASSERT_EQ(::send(peer, &f, sizeof(f), 0), static_cast<ssize_t>(sizeof(f)));
    EXPECT_TRUE(can.readCanMessage());
    EXPECT_EQ(frames, 1);
}

// 验证对端关闭时本端会关闭套接字，而不是进入忙循环。
TEST(StdCanInterface, PeerCloseClosesSocketInsteadOfSpinning)
{
    auto [adopted, peer] = makeSocketPair();
    int frames = 0;
    StdCanInterface can(adopted, [&](const can_frame&, double) { ++frames; });

    ::close(peer);
    EXPECT_FALSE(can.readCanMessage());
    EXPECT_FALSE(can.isOpen()) << "a dead socket must be closed, or every later read would return immediately";
    EXPECT_EQ(frames, 0);
}

// 验证生产者和接收者并发运行时仍能按序交付数据。
TEST(StdCanInterface, DeliversEveryFrameInOrder)
{
    constexpr uint32_t kFrames = 2000;
    const auto deadline = std::chrono::steady_clock::now() + 5s;

    auto [adopted, peer] = makeSocketPair();
    RawFd peer_guard{peer};
    std::vector<uint32_t> received;
    StdCanInterface can(adopted, [&](const can_frame& f, double) { received.push_back(f.can_id); });

    // 套接字缓冲区远不能容纳 kFrames 个数据报，因此只有读取方持续取走数据，生产方才可能完成；
    // MSG_DONTWAIT 与截止时间可避免读取方停止时测试挂起。
    std::thread producer(
        [&, peer = peer]
        {
            can_frame f{};
            f.can_dlc = 1;
            for (uint32_t id = 0; id < kFrames; ++id)
            {
                f.can_id = id;
                while (::send(peer, &f, sizeof(f), MSG_DONTWAIT) < 0 && errno == EAGAIN &&
                       std::chrono::steady_clock::now() < deadline)
                    std::this_thread::yield();
            }
        }
    );

    std::promise<void> done;
    std::thread watchdog(
        [&, finished = done.get_future()]
        {
            if (finished.wait_until(deadline) == std::future_status::timeout)
                can.interruptRead();
        }
    );

    while (received.size() < kFrames && can.readCanMessage())
    {
    }
    done.set_value();
    watchdog.join();
    producer.join();

    ASSERT_EQ(received.size(), kFrames);
    for (uint32_t id = 0; id < kFrames; ++id)
        ASSERT_EQ(received[id], id) << "frame " << id << " arrived out of order";
}

// 验证 `init()` 失败后对象仍可复用，以便稍后重试。
TEST(StdCanInterface, InitFailureCanBeRetried)
{
    // 如果不使用原始 CAN 套接字，init() 会在被测步骤之前失败，测试便无法证明任何问题。
    int probe = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (probe < 0)
        GTEST_SKIP() << "PF_CAN sockets unavailable: " << strerror(errno);
    ::close(probe);

    // 该接口不存在，因此 init() 会在查询 ifindex 时失败。修复前会保留这个半打开的套接字，
    // 导致第二次 init() 误报成功。
    StdCanInterface can("piper_cpp_no_such_iface", 1000000, /*judge_flag=*/false, /*auto_init=*/false);
    EXPECT_FALSE(can.init());
    EXPECT_FALSE(can.init());
}
