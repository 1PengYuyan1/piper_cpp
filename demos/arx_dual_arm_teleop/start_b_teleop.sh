#!/usr/bin/env bash
# B 机双臂 200 Hz 末端位姿遥操一键启动脚本（支持本地运行与 A 机 SSH 远程拉起）
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BIN="${DIR}/build/arx_to_piper_teleop"
ETH_DEV="${ETH_DEV:-enx9c69d3ac0be8}"
IP_BIN="/usr/sbin/ip"

# 非帮助模式下，仅在网口或 CAN 口未就绪时才调用 sudo /usr/sbin/ip
if [[ " $* " != *" -h "* && " $* " != *" --help "* ]]; then
    if "$IP_BIN" link show "$ETH_DEV" >/dev/null 2>&1 && ! "$IP_BIN" -4 addr show dev "$ETH_DEV" | grep -q "192.168.1.2/24"; then
        sudo "$IP_BIN" addr replace 192.168.1.2/24 dev "$ETH_DEV"
        sudo "$IP_BIN" link set "$ETH_DEV" up
    fi

    if [[ " $* " != *" --dry-run "* ]]; then
        for dev in can0 can1; do
            if "$IP_BIN" link show "$dev" >/dev/null 2>&1 && ! "$IP_BIN" -br link show dev "$dev" | grep -q "UP"; then
                sudo "$IP_BIN" link set "$dev" up type can bitrate 1000000
            fi
        done
    fi
fi

# 首次或源码更新时自动构建
if [[ ! -f "${DIR}/build/CMakeCache.txt" ]]; then
    cmake -S "$DIR" -B "${DIR}/build" -DCMAKE_BUILD_TYPE=Release
fi
cmake --build "${DIR}/build" -j --target arx_to_piper_teleop >/dev/null

exec "$BIN" "$@"
