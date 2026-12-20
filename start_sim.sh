#!/usr/bin/env bash
# MuJoCo simulation entry point (default simulation path: /home/wanqiq/Mujoco).
# Override the simulation directory with SIM_DIR=/path/to/Mujoco.
# Examples:
#   ./start_sim.sh
#   ./start_sim.sh --scene rmuc-2026 --gui --rviz
#   ./start_sim.sh --scene slalom --phase navigation --rviz
#   ROS_DOMAIN_ID=42 ./start_sim.sh bt_monitor:=true --scene rmuc-2026 --gui --rviz
# Foxglove Bridge listens on port 8765 when available and stops when this script exits.
set -eo pipefail

WORKSPACE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_DIR="${SIM_DIR:-/home/wanqiq/Mujoco}"
ROS_DISTRO="${ROS_DISTRO:-jazzy}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/${ROS_DISTRO}/setup.bash}"
NAV_INSTALL_DIR="${NAV_INSTALL_DIR:-${WORKSPACE_DIR}/install}"

if [[ ! -d "${SIM_DIR}" ]]; then
    echo "MuJoCo simulation directory not found: ${SIM_DIR}" >&2
    echo "Set SIM_DIR to your MuJoCo simulation directory." >&2
    exit 1
fi

SIM_RUNNER="${SIM_DIR}/run.bash"
if [[ ! -x "${SIM_RUNNER}" ]]; then
    echo "MuJoCo runner not found or not executable: ${SIM_RUNNER}" >&2
    echo "Build the MuJoCo simulator first: (cd ${SIM_DIR} && ./build.bash)" >&2
    exit 1
fi

if [[ ! -f "${ROS_SETUP}" ]]; then
    echo "ROS setup not found: ${ROS_SETUP}" >&2
    exit 1
fi
source "${ROS_SETUP}"

if [[ ! -f "${NAV_INSTALL_DIR}/setup.bash" ]]; then
    echo "Workspace is not built: ${NAV_INSTALL_DIR}/setup.bash" >&2
    echo "Run ./build.bash first." >&2
    exit 1
fi
source "${NAV_INSTALL_DIR}/setup.bash"

bt_monitor=false
sim_args=()
for arg in "$@"; do
    case "$arg" in
        bt_monitor:=true|bt_monitor:=false) bt_monitor="${arg#bt_monitor:=}"; continue ;;
        bt_monitor:=*) echo "bt_monitor must be true or false." >&2; exit 1 ;;
    esac
    sim_args+=("$arg")
done

if [[ "$bt_monitor" == true ]]; then
    if [[ ! "${ROS_DOMAIN_ID:-}" =~ ^[1-9][0-9]*$ || -n "${ROS_STATIC_PEERS:-}" ]]; then
        echo "For bt_monitor:=true, use a separate nonzero ROS_DOMAIN_ID and no ROS_STATIC_PEERS." >&2
        exit 1
    fi
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    unset ROS_LOCALHOST_ONLY
    if ! bt_prefix="$(ros2 pkg prefix bt_manager)"; then
        echo "Build and source bt_manager to use bt_monitor:=true." >&2
        exit 1
    fi
    if ss -ltn '( sport = :1667 or sport = :1668 )' | grep -q LISTEN; then
        echo "Groot2 port 1667 or 1668 is already in use." >&2
        exit 1
    fi
fi

bridge_pid=""
decision_pid=""
cleanup() {
    for pid in "${decision_pid}" "${bridge_pid}"; do
        if [[ -n "${pid}" ]]; then
            kill -TERM "${pid}" 2>/dev/null || true
            wait "${pid}" 2>/dev/null || true
        fi
    done
}
trap cleanup EXIT

if [[ "$bt_monitor" == true ]]; then
    trap 'exit 130' INT
    trap 'exit 143' TERM
    python3 "${WORKSPACE_DIR}/src/utils/bt_editor/start_sim_decision.py" "${bt_prefix}/lib/bt_manager/bt_manager_node" &
    decision_pid=$!
fi

if ros2 pkg prefix foxglove_bridge >/dev/null 2>&1; then
    if ss -ltn 'sport = :8765' | grep -q LISTEN; then
        echo "Port 8765 is already in use; using the existing Foxglove connection if available."
    else
        ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765 &
        bridge_pid=$!
        echo "Starting Foxglove Bridge on ws://localhost:8765"
    fi
fi

export NAVIGATION_PREFIX="${NAVIGATION_PREFIX:-${NAV_INSTALL_DIR}}"
cd "${SIM_DIR}"
"${SIM_RUNNER}" "${sim_args[@]}"
