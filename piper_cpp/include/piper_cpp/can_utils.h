#ifndef PIPER_CPP_CAN_UTILS_H
#define PIPER_CPP_CAN_UTILS_H

#include <optional>
#include <string>
#include <vector>

namespace piper_cpp
{
/// 将 CAN 接口名称映射到其 USB 总线地址（例如 `can0` -> `1-2:1.0`）。
using PortPair = std::pair<std::string, std::string>;

/// 发现可用的 CAN 接口及其 USB 总线地址。
/// @return 每个接口对应一组“名称/地址”；枚举失败时返回空列表。
std::vector<PortPair> findPorts();

/// 列出当前处于启用状态的 CAN 接口。
std::vector<std::string> activePorts();

/// 激活一组 CAN 端口：配置比特率、启用接口，并可选重命名。
/// 端口按 USB 总线地址排序，并依次命名为 `<prefix>0`、`<prefix>1` 等。
/// @param ports 要配置的接口；为空表示自动发现全部 CAN 端口。
/// @param default_name_prefix 分配接口名称时使用的前缀。
/// @param default_bitrate CAN 比特率，单位 bit/s。
/// @param timeout 自动发现端口时的可选等待秒数。
/// @throws std::runtime_error 超时仍无端口出现，或端口无法停止、配置或启用时抛出。
void activate(
    const std::vector<PortPair>& ports = {}, const std::string& default_name_prefix = "can",
    int default_bitrate = 1000000, std::optional<int> timeout = std::nullopt
);

/// 获取 CAN 接口对应 USB 适配器的序列号。
/// @return 序列号字符串；无法获取时返回 `std::nullopt`。
std::optional<std::string> getCanAdapterSerial(const std::string& can_port);

/// 当指定网络接口已设置 `IFF_UP` 标志时返回 true。
bool interfaceIsUp(const std::string& name);

/// 从 `ip -details link show` 输出中读取已配置的 CAN 比特率。
/// @return 比特率（bit/s）；无法解析时返回 `std::nullopt`。
std::optional<int> getInterfaceBitrate(const std::string& name);

} // piper_cpp 命名空间

#endif // PIPER_CPP_CAN_UTILS_H
