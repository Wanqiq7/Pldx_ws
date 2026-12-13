#!/usr/bin/env bash
# Simulation with navigation and RViz (default world: rmuc_2026 with tunnel navigation).
# Worlds with measured tunnels select the folding CAD model by default.
#   ./start_sim.sh
#   ./start_sim.sh robot_model:=real
#   ./start_sim.sh world:=rmuc_2024 headless:=true rviz:=false
#   ROS_DOMAIN_ID=42 ./start_sim.sh bt_monitor:=true
# The launch applies the selected model profile to sentry1.yaml or params_file:=.
# Foxglove Bridge listens on port 8765 and stops when this script exits.
set -eo pipefail

WORKSPACE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_DISTRO="${ROS_DISTRO:-jazzy}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/${ROS_DISTRO}/setup.bash}"
NAV_INSTALL_DIR="${NAV_INSTALL_DIR:-${WORKSPACE_DIR}/install}"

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

cd "${WORKSPACE_DIR}"
for required_package in navi2 sentry_simulation; do
    if ! ros2 pkg prefix "${required_package}" >/dev/null 2>&1; then
        echo "Required ROS package '${required_package}' is missing from ${NAV_INSTALL_DIR}." >&2
        echo "Build the workspace with ./build.bash, then source ${NAV_INSTALL_DIR}/setup.bash." >&2
        exit 1
    fi
done

world=""
has_folding_gimbal=false
robot_model=""
bt_monitor=false
launch_args=()
for arg in "$@"; do
    case "$arg" in
        bt_monitor:=true|bt_monitor:=false) bt_monitor="${arg#bt_monitor:=}"; continue ;;
        bt_monitor:=*) echo "bt_monitor must be true or false." >&2; exit 1 ;;
        world:=*) world="${arg#world:=}" ;;
        folding_gimbal:=*) has_folding_gimbal=true ;;
        robot_model:=*) robot_model="${arg#robot_model:=}" ;;
    esac
    launch_args+=("$arg")
done
set -- "${launch_args[@]}"
if [[ -z "$world" ]]; then
    set -- world:=rmuc_2026 "$@"
fi
if [[ "$robot_model" == real && "$world" == rmuc_2025 && "$has_folding_gimbal" == false ]]; then
    set -- "$@" folding_gimbal:=false
fi

if ! ros2 pkg prefix foxglove_bridge >/dev/null 2>&1; then
    echo "foxglove_bridge is not installed or not available in the sourced ROS environment." >&2
    exit 1
fi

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

if ss -ltn 'sport = :8765' | grep -q LISTEN; then
    echo "Port 8765 is already in use; using the existing Foxglove connection if available."
else
    ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765 &
    bridge_pid=$!
    echo "Starting Foxglove Bridge on ws://localhost:8765"
fi

ros2 launch sentry_simulation simulation.launch.py "$@"
