#!/usr/bin/env bash
# Real-vehicle navigation bringup without bt_manager.
# Use this to verify RViz 2D Goal Pose -> nav_executor -> MINCO -> /cmd_vel_mpc -> MCU.
# A default DEFEND behavior heartbeat is published so the chassis accepts speed.
# Simulation (default: /home/wanqiq/Mujoco): ./start_nav.sh --sim --scene rmuc-2026 --gui --rviz
set -eo pipefail

WORKSPACE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${1:-}" == "--sim" ]]; then
    shift
    exec "${WORKSPACE_DIR}/start_sim.sh" "$@"
fi
export BT_MANAGER_ENABLE=0
exec "${WORKSPACE_DIR}/start.bash" "$@"
