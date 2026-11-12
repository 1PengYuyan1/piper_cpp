#include "piper_cpp/can_utils.h"
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <libsocketcan.h>
#include <memory>
#include <net/if.h>
#include <sstream>
#include <stdexcept>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>

namespace piper_cpp
{

/// 枚举 CAN 接口，并将每个接口名称与 ethtool 报告的 USB 总线信息配对。
static std::vector<PortPair> getCanInterfacesInternal()
{
    std::vector<PortPair> result;
    std::array<char, 256> buf;
    FILE* pipe = popen("ip -br link show type can", "r");
    if (!pipe)
        return result;
    while (fgets(buf.data(), buf.size(), pipe))
    {
        std::string line(buf.data());
        if (line.empty())
            continue;
        auto iface = line.substr(0, line.find(' '));
        FILE* epipe = popen((std::string("ethtool -i ") + iface).c_str(), "r");
        if (!epipe)
            continue;
        while (fgets(buf.data(), buf.size(), epipe))
        {
            std::string el(buf.data());
            if (el.find("bus-info") != std::string::npos)
            {
                auto usb = el.substr(el.find_last_of(' ') + 1);
                usb.erase(std::remove(usb.begin(), usb.end(), '\n'), usb.end());
                result.emplace_back(iface, usb);
                break;
            }
        }
        pclose(epipe);
    }
    pclose(pipe);
    return result;
}

/// 当指定接口已设置 `IFF_UP` 标志时返回 true。
bool interfaceIsUp(const std::string& name)
{
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0)
        return false;
    struct ifreq ifr;
    std::memset(&ifr, 0, sizeof(ifr));
    std::strncpy(ifr.ifr_name, name.c_str(), IFNAMSIZ - 1);
    bool is_up = false;
    if (ioctl(sock, SIOCGIFFLAGS, &ifr) == 0)
    {
        is_up = (ifr.ifr_flags & IFF_UP) != 0;
    }
    close(sock);
    return is_up;
}

/// 通过 `SIOCSIFNAME` 重命名接口。调用前必须先停用该接口。
static bool renameInterface(const std::string& old_name, const std::string& new_name)
{
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0)
        return false;
    struct ifreq ifr;
    std::memset(&ifr, 0, sizeof(ifr));
    std::strncpy(ifr.ifr_name, old_name.c_str(), IFNAMSIZ - 1);
    std::strncpy(ifr.ifr_newname, new_name.c_str(), IFNAMSIZ - 1);
    bool ok = (ioctl(sock, SIOCSIFNAME, &ifr) == 0);
    close(sock);
    return ok;
}

/// 返回一个用于两阶段重命名的空闲临时接口名。
/// 名称长度不超过 IFNAMSIZ，未被占用，且不与最终目标名称重复。
static std::string freeTemporaryName(const std::vector<std::string>& targets)
{
    for (int n = 0;; ++n)
    {
        const std::string tmp = "cantmp" + std::to_string(n);
        if (if_nametoindex(tmp.c_str()) == 0 && std::find(targets.begin(), targets.end(), tmp) == targets.end())
            return tmp;
    }
}

/// 发现可用的 CAN 接口及其 USB 总线地址。
std::vector<PortPair> findPorts() { return getCanInterfacesInternal(); }

/// 返回所有已发现且链路处于启用状态的 CAN 接口名称。
std::vector<std::string> activePorts()
{
    std::vector<std::string> up;
    for (auto& p : findPorts())
    {
        if (interfaceIsUp(p.first))
            up.push_back(p.first);
    }
    return up;
}

/// 依次停止、可选重命名、配置比特率并启用每个 CAN 接口。
void activate(const std::vector<PortPair>& ports, const std::string& prefix, int bitrate, std::optional<int> timeout)
{
    auto list = ports.empty() ? findPorts() : ports;
    if (list.empty() && timeout)
    {
        auto start = std::chrono::steady_clock::now();
        while (std::chrono::duration_cast<std::chrono::seconds>(std::chrono::steady_clock::now() - start).count() <
               *timeout)
        {
            list = findPorts();
            if (!list.empty())
                break;
            std::this_thread::sleep_for(std::chrono::seconds(5));
        }
        if (list.empty())
            throw std::runtime_error("Timed out waiting for CAN devices");
    }
    std::sort(list.begin(), list.end(), [](auto& a, auto& b) { return a.second < b.second; });

    // 内核只会重命名处于关闭状态的接口，而且目标名称可能已被错误的适配器占用（例如两个适配器
    // 互换名称）。因此先停止所有相关接口，把需要改名的适配器临时挂到临时名称下，再分配最终名称
    // 并启动接口。
    std::vector<std::string> targets;
    for (size_t i = 0; i < list.size(); ++i)
        targets.push_back(prefix + std::to_string(i));
    std::vector<std::string> current;
    for (size_t i = 0; i < list.size(); ++i)
    {
        const std::string iface = list[i].first;
        if (can_do_stop(iface.c_str()) < 0)
            throw std::runtime_error("Failed to stop interface " + iface);
        std::string name = iface;
        if (iface != targets[i])
        {
            const std::string tmp = freeTemporaryName(targets);
            if (!renameInterface(iface, tmp))
                std::cerr << "[WARN] rename " << iface << "->" << tmp << " failed";
            else
                name = tmp;
        }
        current.push_back(name);
    }
    for (size_t i = 0; i < list.size(); ++i)
    {
        std::string name = current[i];
        const std::string& target = targets[i];
        if (name != target)
        {
            if (!renameInterface(name, target))
                std::cerr << "[WARN] rename " << name << "->" << target << " failed";
            else
                name = target;
        }
        if (can_set_bitrate(name.c_str(), static_cast<unsigned int>(bitrate)) < 0)
            throw std::runtime_error("Failed to set bitrate on " + name);
        if (can_do_start(name.c_str()) < 0)
            throw std::runtime_error("Failed to start interface " + name);
    }
}

/// 读取 CAN 适配器 bus-info 路径对应的 USB 序列号。
std::optional<std::string> getCanAdapterSerial(const std::string& port)
{
    std::array<char, 128> buf;
    FILE* pipe = popen((std::string("ethtool -i ") + port).c_str(), "r");
    if (!pipe)
        return std::nullopt;
    std::string usb;
    while (fgets(buf.data(), buf.size(), pipe))
    {
        std::string line(buf.data());
        if (line.find("bus-info") != std::string::npos)
        {
            usb = line.substr(line.find_last_of(' ') + 1);
            usb = usb.substr(0, usb.find(':'));
            break;
        }
    }
    pclose(pipe);
    if (usb.empty())
        return std::nullopt;
    std::ifstream f("/sys/bus/usb/devices/" + usb + "/serial");
    std::string serial;
    if (f && std::getline(f, serial))
        return serial;
    return std::nullopt;
}

/// 从 `ip -details link show <interface>` 的输出中解析已配置比特率。
std::optional<int> getInterfaceBitrate(const std::string& interface)
{
    try
    {
        std::array<char, 512> buffer;
        std::string command = "ip -details link show " + interface;
        FILE* pipe = popen(command.c_str(), "r");
        if (!pipe)
            return std::nullopt;

        std::string output;
        while (fgets(buffer.data(), buffer.size(), pipe))
            output += buffer.data();
        pclose(pipe);

        std::istringstream stream(output);
        std::string line;
        while (std::getline(stream, line))
        {
            auto pos = line.find("bitrate");
            if (pos != std::string::npos)
            {
                std::istringstream ls(line.substr(pos + 7));
                int br;
                ls >> br;
                return br;
            }
        }
    }
    catch (...)
    {
        return std::nullopt;
    }
    return std::nullopt;
}

} // piper_cpp 命名空间
