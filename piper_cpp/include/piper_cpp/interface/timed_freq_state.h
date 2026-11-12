#pragma once

#include <algorithm>
#include <chrono>
#include <mutex>
#include <numeric>
#include <sstream>
#include <utility>
#include <vector>

namespace piper_cpp
{

template <typename T> struct StateSnapshot;

/// 传给 `TimedFreqState::setHealthTimeout()`，用于只更新一次的状态；收到后始终保持健康。
inline constexpr std::chrono::steady_clock::duration kNoHealthTimeout = std::chrono::steady_clock::duration::max();

/// 由 CAN 接收线程更新的状态值，并逐部分记录到达时间，
/// 使调用方能够区分实时数据与过期数据。多部分消息会为每个部分注册独立的调用方编号。
template <typename T> class TimedFreqState
{
    using clock = std::chrono::steady_clock;

public:
    /// 创建一个空状态，默认等待一个数据源更新。
    TimedFreqState()
    {
        setNumCallers(1); // 默认只有一个调用方
    }

    /// 设置组成一个完整值所需的独立部分（调用方）数量。
    ///
    /// 多部分消息对每个部分分别调用一次 `set()`，并使用不同的 `caller_id`。
    /// 调整数量会丢弃当前到达记录，因此应在初始化阶段、接收线程启动前调用。
    void setNumCallers(size_t num_callers)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        last_received_.resize(num_callers);
        initialized_.resize(num_callers, false);
        hz_.resize(num_callers, 0.0);
    }

    /// 返回当前独立跟踪的消息部分数量。
    size_t getNumCallers() const
    {
        std::lock_guard<std::mutex> lk(mutex_);
        return last_received_.size();
    }

    /// 任一数据部分距离最后一次 `set()` 超过该时长后，状态即视为不健康。
    /// 默认值为 1 秒，适合周期性反馈数据流。
    void setHealthTimeout(clock::duration timeout)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        health_timeout_ = timeout;
    }

    /// 原子地替换内部值，并更新时间戳和频率元数据。
    /// @param newValue 新数据值；对于多部分消息，可以是局部值。
    /// @param timestamp 调用方提供的接收时间戳（Unix 纪元秒）。
    /// @param caller_id 部分索引，范围为 `[0, getNumCallers())`；各部分必须互不相同。
    /// @throws std::out_of_range 当 `caller_id` 超出配置范围时抛出。
    void set(const T& newValue, double timestamp, int caller_id = 0)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        const auto now = clock::now();

        // 仅在之前已经初始化过时计算更新频率
        if (initialized_.at(caller_id))
        {
            const double dt = std::chrono::duration<double>(now - last_received_.at(caller_id)).count();
            hz_.at(caller_id) = (dt > 0.0) ? (1.0 / dt) : 0.0;
        }
        value_ = newValue;
        timestamp_ = timestamp; // 使用调用方提供的时间戳，而不是当前时间
        last_received_.at(caller_id) = now;
        initialized_.at(caller_id) = true;
    }

    /// 清除内部值及所有部分的到达记录，恢复到构造时的状态。
    void reset()
    {
        std::lock_guard<std::mutex> lk(mutex_);
        value_ = T{};
        timestamp_ = 0.0;
        std::fill(initialized_.begin(), initialized_.end(), false);
        std::fill(hz_.begin(), hz_.end(), 0.0);
    }

    /// 当所有已配置的消息部分都至少收到过一次时返回 true。
    bool isValid() const
    {
        std::lock_guard<std::mutex> lk(mutex_);
        return isValidLocked();
    }

    /// 当数据有效且每个部分都在健康超时时间内到达时返回 true。
    bool isHealthy() const
    {
        std::lock_guard<std::mutex> lk(mutex_);
        return isHealthyLocked(clock::now());
    }

    /// 原子地读取当前数据值。
    T getValue() const
    {
        std::lock_guard<std::mutex> lk(mutex_);
        return value_;
    }
    /// 返回最近一次 `set()` 调用传入的时间戳。
    double getTimestamp() const
    {
        std::lock_guard<std::mutex> lk(mutex_);
        return timestamp_;
    }
    /// 根据最近 `set()` 调用计算的瞬时更新频率（多个调用方时取平均值）。
    double getHz() const
    {
        std::lock_guard<std::mutex> lk(mutex_);
        return getHzLocked();
    }

    /// 在同一把锁内读取数据值和元数据，确保二者来自同一次更新。
    StateSnapshot<T> snapshot() const;

private:
    /// 内部无锁辅助函数：供已持有 `mutex_` 的调用方检查数据是否有效。
    bool isValidLocked() const
    {
        return initialized_.size() > 0 &&
               std::all_of(initialized_.begin(), initialized_.end(), [](bool init) { return init; });
    }

    /// 内部无锁辅助函数：供已持有 `mutex_` 的调用方检查数据是否新鲜。
    bool isHealthyLocked(clock::time_point now) const
    {
        if (!isValidLocked())
            return false;
        for (const auto& received : last_received_)
        {
            if (now - received > health_timeout_)
                return false;
        }
        return true;
    }

    /// 内部无锁辅助函数：计算所有消息部分的平均更新频率。
    double getHzLocked() const { return std::accumulate(hz_.begin(), hz_.end(), 0.0) / hz_.size(); }

    mutable std::mutex mutex_;
    T value_{};
    double timestamp_{0.0};
    clock::duration health_timeout_{std::chrono::seconds(1)};
    std::vector<double> hz_; // 各部分的瞬时更新频率
    std::vector<clock::time_point> last_received_;
    std::vector<bool> initialized_;
};

template <typename T> struct StateSnapshot
{
    T value;         ///< 最新数据值。
    double timestamp; ///< 随更新传入的时间戳，单位：Unix 纪元秒。
    double hz;        ///< 实测更新频率；多部分消息取平均值。
    bool is_valid;    ///< 本次连接中所有消息部分均收到后为 true。
    bool is_healthy;  ///< 数据仍满足配置的新鲜度超时要求时为 true。

    /// 在同一把锁内复制状态值及全部新鲜度元数据。
    StateSnapshot(const TimedFreqState<T>& state) : StateSnapshot(state.snapshot()) {}

    /// 使用已复制的数据值和元数据构造快照。
    StateSnapshot(T value_, double timestamp_, double hz_, bool is_valid_, bool is_healthy_)
        : value(std::move(value_)), timestamp(timestamp_), hz(hz_), is_valid(is_valid_), is_healthy(is_healthy_)
    {
    }

    /// 将快照元数据和数据值格式化为字符串，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "StateSnapshot(valid=" << (is_valid ? "true" : "false") << "; timestamp=" << timestamp << "; hz=" << hz
            << "; is_healthy=" << (is_healthy ? "true" : "false") << "; value=" << value.toString() << ")";
        return oss.str();
    }
};

/// 原子地捕获数据值及其有效性和新鲜度元数据。
template <typename T> StateSnapshot<T> TimedFreqState<T>::snapshot() const
{
    std::lock_guard<std::mutex> lk(mutex_);
    const auto now = clock::now();
    return StateSnapshot<T>(value_, timestamp_, getHzLocked(), isValidLocked(), isHealthyLocked(now));
}

} // piper_cpp 命名空间
