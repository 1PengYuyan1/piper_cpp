#!/usr/bin/env bash
# One-command dual-machine ARX5 (A) -> PiPER (B) end-effector pose teleop launcher:
#   1. Bring up A-machine CAN (can0/can2), start roscore & ARX5 master nodes (auto-homing on start)
#   2. Start event-driven 200 Hz AXRP UDP pose forwarder (R:15001, L:15002)
#   3. Simultaneously launch B-machine PiPER controller via passwordless SSH (auto-homing to ready pose)
#   4. Ctrl+C stops UDP first, then smoothly homes BOTH ARX5 (via 'r' FIFO) and PiPER (via remote SIGINT)
#      back to their folded park poses before exiting cleanly. (Press Ctrl+C a 2nd time to abort immediately.)

set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ -d "${SCRIPT_DIR}/src/remote_control-x86-can-v2" ]]; then
    WORKSPACE_DIR="${SCRIPT_DIR}"
else
    WORKSPACE_DIR="$(cd "${SCRIPT_DIR}/../.." && pwd)"
fi
MASTER1_DIR="${WORKSPACE_DIR}/src/remote_control-x86-can-v2/master1"
MASTER2_DIR="${WORKSPACE_DIR}/src/remote_control-x86-can-v2/master2"

ARMS="both"
TARGET_IP="192.168.1.2"
B_USER="mind"
B_SCRIPT="~/piper_cpp/demos/arx_dual_arm_teleop/start_b_teleop.sh"
RIGHT_PORT="15001"
LEFT_PORT="15002"
RATE="0"
GRIPPER_SCALE="5.0"
LOCAL_ONLY=0
SKIP_HOME=0
B_EXTRA_ARGS=()

ORIG_STTY=""
if [[ -t 0 ]]; then
    ORIG_STTY="$(stty -g 2>/dev/null || true)"
fi

usage() {
    cat <<EOF
Usage: $(basename "$0") [TARGET_IP] [options]

One-command dual-machine launch (starts both A-machine ARX5 and B-machine PiPER):
  $(basename "$0")                       # Dual-arm A+B -> 192.168.1.2 (R:15001/can0, L:15002/can1)
  $(basename "$0") --dry-run             # Dual-arm dry-run (no PiPER CAN motion)
  $(basename "$0") --arms right --speed 30
  $(basename "$0") --backend movep       # Compare firmware MoveP backend on B
  $(basename "$0") --local-only          # Start A-machine only (do not SSH-launch B)

Options:
  --arms both|right|left  Active arms on both A and B (default: both)
  --target-ip IP          B-machine IPv4 address (default: ${TARGET_IP})
  --b-user USER           B-machine SSH username (default: ${B_USER})
  --right-port PORT       Right-arm UDP port (default: ${RIGHT_PORT})
  --left-port PORT        Left-arm UDP port  (default: ${LEFT_PORT})
  --rate HZ               Max UDP rate in Hz (default: 0 = native ~200 Hz)
  --gripper-scale VAL     Scale factor for raw PosCmd.gripper (default: ${GRIPPER_SCALE})
  --local-only            Run A-machine only without launching B via SSH
  --no-home               Skip exit homing on A and start/exit homing on B
  --backend dls|movep     Forwarded to B machine
  --speed <0..100>        Forwarded to B machine
  --pos-scale <val>       Forwarded to B machine
  --pos-only              Forwarded to B machine
  --dry-run               Forwarded to B machine
  --no-gripper            Forwarded to B machine
  -h, --help              Show this help message
EOF
}

if [[ $# -gt 0 && "$1" != -* ]]; then
    TARGET_IP="$1"
    shift
fi

while [[ $# -gt 0 ]]; do
    case "$1" in
        --arms)          ARMS="$2"; shift 2 ;;
        --target-ip)     TARGET_IP="$2"; shift 2 ;;
        --b-user)        B_USER="$2"; shift 2 ;;
        --right-port)    RIGHT_PORT="$2"; shift 2 ;;
        --left-port)     LEFT_PORT="$2"; shift 2 ;;
        --rate)          RATE="$2"; shift 2 ;;
        --gripper-scale) GRIPPER_SCALE="$2"; shift 2 ;;
        --local-only)    LOCAL_ONLY=1; shift ;;
        --no-home)       SKIP_HOME=1; B_EXTRA_ARGS+=("--no-home"); shift ;;
        --backend|--speed|--pos-scale|--smooth|--home-speed|--can-right|--can-left)
                         B_EXTRA_ARGS+=("$1" "$2"); shift 2 ;;
        --pos-only|--dry-run|--no-gripper|--no-start-home|--no-exit-home)
                         B_EXTRA_ARGS+=("$1"); shift ;;
        -h|--help)       usage; exit 0 ;;
        *)               echo "[ERROR] Unknown argument: $1" >&2; usage; exit 1 ;;
    esac
done

case "${ARMS}" in
    both)  USE_RIGHT=1; USE_LEFT=1 ;;
    right) USE_RIGHT=1; USE_LEFT=0 ;;
    left)  USE_RIGHT=0; USE_LEFT=1 ;;
    *)     echo "[ERROR] --arms must be both|right|left (got: ${ARMS})" >&2; exit 1 ;;
esac

ensure_can() {
    local dev="$1" iface="$2" label="$3"
    if ip link show "${iface}" 2>/dev/null | grep -q "UP"; then
        echo "[OK] ${iface} (${label}) is already UP."
        return 0
    fi
    if ip link show "${iface}" >/dev/null 2>&1; then
        echo "[INFO] Bringing up existing ${iface} (${label})..."
        sudo ip link set "${iface}" up
    else
        if [[ ! -e "${dev}" ]]; then
            echo "[ERROR] ${dev} (${label}) not found!" >&2
            return 1
        fi
        echo "[INFO] Initializing ${iface} (${label}) from ${dev}..."
        sudo pkill -f "slcand.*${iface}" 2>/dev/null || true
        sleep 0.2
        sudo slcand -o -f -s8 "${dev}" "${iface}"
        sleep 0.3
        sudo ip link set "${iface}" up
    fi
    echo "[OK] ${iface} (${label}) is UP."
}

[[ "${USE_RIGHT}" -eq 1 ]] && ensure_can "/dev/canable0" "can0" "master1-right"
[[ "${USE_LEFT}" -eq 1 ]] && ensure_can "/dev/canable2" "can2" "master2-left"

if ping -c 1 -W 1 "${TARGET_IP}" >/dev/null 2>&1; then
    echo "[OK] Target ${TARGET_IP} is reachable."
else
    echo "[WARN] Target ${TARGET_IP} did not reply to ping yet (continuing anyway)."
fi

set +u
source /opt/ros/noetic/setup.bash
set -u

ROSCORE_PID=""
MASTER1_PID=""
MASTER2_PID=""
UDP_PID=""
B_SSH_PID=""
FIFO_R=""
FIFO_L=""
CLEANED_UP=0
ABORT_HOME=0

restore_tty() {
    if [[ -t 0 ]]; then
        if [[ -n "${ORIG_STTY}" ]]; then
            stty "${ORIG_STTY}" 2>/dev/null || stty sane 2>/dev/null || true
        else
            stty sane 2>/dev/null || true
        fi
    fi
}

stop_pid() {
    local pid="$1" sig="${2:-INT}"
    if [[ -n "${pid}" ]] && kill -0 "${pid}" 2>/dev/null; then
        kill "-${sig}" "${pid}" 2>/dev/null || true
    fi
}

force_abort() {
    ABORT_HOME=1
    echo ""
    echo "[WARN] 2nd Ctrl+C received: aborting homing immediately!"
    if [[ "${LOCAL_ONLY}" -eq 0 ]]; then
        ssh -o BatchMode=yes -o ConnectTimeout=2 "${B_USER}@${TARGET_IP}" \
            "pkill -INT -f '/build/[a]rx_to_piper_teleop' 2>/dev/null || true" >/dev/null 2>&1 &
    fi
}

cleanup() {
    [[ "${CLEANED_UP}" -eq 1 ]] && return
    CLEANED_UP=1
    trap force_abort INT TERM

    echo ""
    echo "[INFO] Stopping UDP stream & starting synchronized homing (Ctrl+C again to abort)..."

    # 1. Stop UDP forwarding immediately so PiPER does not follow ARX5's homing trajectory
    stop_pid "${UDP_PID}" INT

    # 2. Trigger remote B-machine SIGINT (PiPER smoothly homes to park zero pose)
    if [[ "${LOCAL_ONLY}" -eq 0 && -n "${B_SSH_PID}" ]] && kill -0 "${B_SSH_PID}" 2>/dev/null; then
        ssh -o BatchMode=yes -o ConnectTimeout=3 "${B_USER}@${TARGET_IP}" \
            "pkill -INT -f '/build/[a]rx_to_piper_teleop' 2>/dev/null || true" >/dev/null 2>&1 &
    fi

    # 3. Trigger local ARX5 return-to-home ('r' key into each isolated arm FIFO)
    if [[ "${SKIP_HOME}" -eq 0 ]]; then
        [[ -n "${MASTER1_PID}" ]] && kill -0 "${MASTER1_PID}" 2>/dev/null && printf 'r' >&7 2>/dev/null || true
        [[ -n "${MASTER2_PID}" ]] && kill -0 "${MASTER2_PID}" 2>/dev/null && printf 'r' >&8 2>/dev/null || true

        # Wait ~3.0 s for ARX5 homing to complete (interruptible by 2nd Ctrl+C)
        for _ in $(seq 1 15); do
            [[ "${ABORT_HOME}" -eq 1 ]] && break
            sleep 0.2
        done
    fi

    # 4. Wait for B-machine SSH process to finish homing & exit (up to 4 s more)
    if [[ -n "${B_SSH_PID}" ]]; then
        for _ in $(seq 1 20); do
            [[ "${ABORT_HOME}" -eq 1 ]] && break
            kill -0 "${B_SSH_PID}" 2>/dev/null || break
            sleep 0.2
        done
        stop_pid "${B_SSH_PID}" TERM
    fi

    # 5. Stop local master arm nodes and roscore cleanly
    stop_pid "${MASTER1_PID}" INT
    stop_pid "${MASTER2_PID}" INT
    sleep 0.4
    for pid in "${UDP_PID}" "${MASTER1_PID}" "${MASTER2_PID}"; do
        stop_pid "${pid}" TERM
    done
    sleep 0.2
    stop_pid "${ROSCORE_PID}" INT

    exec 7>&- 2>/dev/null || true
    exec 8>&- 2>/dev/null || true
    rm -f "${FIFO_R}" "${FIFO_L}" 2>/dev/null || true
    wait 2>/dev/null || true

    restore_tty
    echo "[OK] Both A & B teleop stopped cleanly and terminal restored."
}
trap cleanup EXIT INT TERM

# Create private read-write FIFOs so arm_node/arm_node3 never touch user TTY,
# while allowing cleanup() to inject 'r' for smooth ARX5 exit homing.
FIFO_R="/tmp/arx_r_stdin_$$"
FIFO_L="/tmp/arx_l_stdin_$$"
mkfifo "${FIFO_R}" "${FIFO_L}"
exec 7<>"${FIFO_R}"
exec 8<>"${FIFO_L}"

if rostopic list >/dev/null 2>&1; then
    echo "[OK] Existing ROS master detected."
else
    echo "[INFO] Starting roscore..."
    setsid roscore >/dev/null 2>&1 </dev/null &
    ROSCORE_PID=$!
    ready=0
    for _ in $(seq 1 30); do
        if rostopic list >/dev/null 2>&1; then
            ready=1; break
        fi
        sleep 0.2
    done
    if [[ "${ready}" -ne 1 ]]; then
        echo "[ERROR] roscore failed to start." >&2
        exit 1
    fi
    echo "[OK] roscore is ready."
fi

# Launch master arms in isolated sessions (immune to raw terminal SIGINT so cleanup() can home them first)
if [[ "${USE_RIGHT}" -eq 1 ]]; then
    echo "[INFO] Starting master1 (right arm, can0 -> /master/pose_right)..."
    (
        set +u
        source /opt/ros/noetic/setup.bash
        source "${MASTER1_DIR}/devel/setup.bash"
        export ROS_PACKAGE_PATH="${MASTER1_DIR}/src:/opt/ros/noetic/share"
        set -u
        cd "${MASTER1_DIR}"
        exec setsid "${MASTER1_DIR}/devel/lib/arm_control/arm_node" <&7
    ) &
    MASTER1_PID=$!
fi

if [[ "${USE_LEFT}" -eq 1 ]]; then
    echo "[INFO] Starting master2 (left arm, can2 -> /master/pose_left)..."
    (
        set +u
        source /opt/ros/noetic/setup.bash
        source "${MASTER2_DIR}/devel/setup.bash"
        export ROS_PACKAGE_PATH="${MASTER2_DIR}/src:/opt/ros/noetic/share"
        set -u
        cd "${MASTER2_DIR}"
        exec setsid "${MASTER2_DIR}/devel/lib/arm_control/arm_node3" <&8
    ) &
    MASTER2_PID=$!
fi

r_port=0
l_port=0
[[ "${USE_RIGHT}" -eq 1 ]] && r_port="${RIGHT_PORT}"
[[ "${USE_LEFT}" -eq 1 ]] && l_port="${LEFT_PORT}"

echo "[INFO] Starting event-driven pose UDP forwarder -> ${TARGET_IP} (R:${r_port}, L:${l_port}, rate=${RATE}, g_scale=${GRIPPER_SCALE})"
(
    set +u
    source /opt/ros/noetic/setup.bash
    source "${MASTER1_DIR}/devel/setup.bash"
    set -u
    exec setsid python3 "${SCRIPT_DIR}/arx_pose_udp_sender.py" \
        --target-ip "${TARGET_IP}" \
        --port "${r_port}" \
        --topic /master/pose_right \
        --left-port "${l_port}" \
        --left-topic /master/pose_left \
        --rate "${RATE}" \
        --gripper-scale "${GRIPPER_SCALE}" </dev/null
) &
UDP_PID=$!

if [[ "${LOCAL_ONLY}" -eq 0 ]]; then
    b_cmd="${B_SCRIPT} --arms ${ARMS} --port-right ${RIGHT_PORT} --port-left ${LEFT_PORT}"
    for arg in "${B_EXTRA_ARGS[@]}"; do
        b_cmd+=" $(printf '%q' "${arg}")"
    done
    echo "[INFO] Launching B machine (${B_USER}@${TARGET_IP}): ${b_cmd}"
    setsid ssh -o BatchMode=yes -o ServerAliveInterval=5 "${B_USER}@${TARGET_IP}" \
        "bash -lc $(printf '%q' "${b_cmd}")" </dev/null &
    B_SSH_PID=$!
fi

echo "[READY] Dual-machine teleop active. Press Ctrl+C to smoothly home both arms & exit."
if [[ -n "${B_SSH_PID}" ]]; then
    b_rc=0
    wait "${B_SSH_PID}" || b_rc=$?
    if [[ "${b_rc}" -ne 0 && "${CLEANED_UP}" -eq 0 ]]; then
        echo "[ERROR] B machine exited unexpectedly (rc=${b_rc}). Check B-machine log above." >&2
    fi
else
    wait
fi
