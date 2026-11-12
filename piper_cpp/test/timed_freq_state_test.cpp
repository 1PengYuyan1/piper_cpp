#include "piper_cpp/interface/timed_freq_state.h"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <string>
#include <thread>

using namespace std::chrono_literals;
using piper_cpp::StateSnapshot;
using piper_cpp::TimedFreqState;

namespace
{

struct Reading
{
    int n{0}; ///< 测试载荷值。

    /// 将值转换为字符串，供 `StateSnapshot::toString()` 使用。
    std::string toString() const { return std::to_string(n); }
};

} // 匿名命名空间

// 超时时间相对休眠时间设置得较宽裕，以免测试线程被调度挂起时，状态在“仍然健康”的断言执行前过期。
// 验证新鲜度会独立于有效性过期。
TEST(TimedFreqState, HealthExpiresAfterTheTimeout)
{
    TimedFreqState<Reading> state;
    state.setHealthTimeout(200ms);
    state.set(Reading{1}, 0.0);
    EXPECT_TRUE(state.isHealthy());

    std::this_thread::sleep_for(400ms);
    EXPECT_FALSE(state.isHealthy()) << "no update for longer than the timeout";
    EXPECT_TRUE(state.isValid()) << "validity is about having received, not freshness";
}

// 验证配置 `kNoHealthTimeout` 的一次性状态会持续保持健康。
TEST(TimedFreqState, NoTimeoutStaysHealthyOnceReceived)
{
    TimedFreqState<Reading> state;
    state.setHealthTimeout(1ms);
    state.set(Reading{1}, 0.0);
    std::this_thread::sleep_for(5ms);
    ASSERT_FALSE(state.isHealthy());

    state.setHealthTimeout(piper_cpp::kNoHealthTimeout);
    EXPECT_TRUE(state.isHealthy()) << "a one-shot response does not go stale";
}

// 验证多部分消息的每个部分都必须保持新鲜，整体才健康。
TEST(TimedFreqState, MultipartHealthNeedsEveryPartFresh)
{
    TimedFreqState<Reading> state;
    state.setNumCallers(3);
    state.setHealthTimeout(200ms);
    for (int part = 0; part < 3; ++part)
        state.set(Reading{part}, 0.0, part);
    ASSERT_TRUE(state.isHealthy());

    std::this_thread::sleep_for(400ms);
    state.set(Reading{0}, 0.0, 0);
    EXPECT_FALSE(state.isHealthy()) << "one fresh part cannot hide two stale ones";
    state.set(Reading{1}, 0.0, 1);
    state.set(Reading{2}, 0.0, 2);
    EXPECT_TRUE(state.isHealthy());
}

// 验证快照中的数据值与元数据始终来自同一次更新。
TEST(TimedFreqState, SnapshotPairsValueWithItsOwnMetadata)
{
    // 写入线程让数值和时间戳保持相等，因此快照中二者不同就说明混入了两次更新。
    // 使用独立锁的读取接口此前正是会产生这种问题。
    TimedFreqState<Reading> state;
    std::atomic<bool> stop{false};
    std::thread writer(
        [&]
        {
            for (int n = 1; !stop.load(); ++n)
                state.set(Reading{n}, static_cast<double>(n));
        }
    );

    int valid = 0;
    int mismatches = 0;
    for (int i = 0; i < 20000; ++i)
    {
        const StateSnapshot<Reading> snap(state);
        if (!snap.is_valid)
            continue;
        ++valid;
        if (static_cast<double>(snap.value.n) != snap.timestamp)
            ++mismatches;
    }
    stop.store(true);
    writer.join();
    EXPECT_GT(valid, 0) << "the check needs snapshots that saw the writer";
    EXPECT_EQ(mismatches, 0);
}

// 验证 `reset()` 会同时清除保存的数据值和到达记录。
TEST(TimedFreqState, ResetForgetsValueAndArrivals)
{
    TimedFreqState<Reading> state;
    state.set(Reading{7}, 3.0);
    ASSERT_TRUE(state.isValid());

    state.reset();
    EXPECT_FALSE(state.isValid());
    EXPECT_FALSE(state.isHealthy());
    EXPECT_EQ(state.getValue().n, 0);
    EXPECT_EQ(state.getTimestamp(), 0.0);

    state.set(Reading{8}, 4.0);
    EXPECT_TRUE(state.isValid());
}
