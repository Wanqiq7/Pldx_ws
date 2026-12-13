#!/usr/bin/env bash
set -eo pipefail

usage() {
    cat <<'EOF'
用法
  ./start_test.bash --map-to-camera-init X Y Z YAW [--enable-chassis] [--no-rviz]
  ./start_test.bash --check

X Y Z YAW 为现场标定的 camera_init 原点在 slalom 地图中的位置和航向，单位为米和弧度。
先将底盘摆到标定位姿，Point-LIO 初始化期间保持静止。
默认启动单 MID-360、固定地图定位、Nav2 和 RViz。可在 Waypoint Editor 手动发送 13 点任务。
--enable-chassis  在导航就绪后启动 LibXR 底盘桥。启用前请先在 RViz 核对地图和点云对齐。
--no-rviz         以无界面方式启动。
--check           检查依赖、地图和生成的参数，退出前不启动节点。
EOF
}

fail() {
    printf '[start_test] %s\n' "$*" >&2
    exit 1
}

alignment=()
enable_chassis=false
use_rviz=true
check_only=false
while (( $# > 0 )); do
    case "$1" in
        --map-to-camera-init)
            (( $# >= 5 )) || fail '请提供 X Y Z YAW'
            alignment=("$2" "$3" "$4" "$5")
            shift 5
            ;;
        --enable-chassis) enable_chassis=true; shift ;;
        --no-rviz) use_rviz=false; shift ;;
        --check) check_only=true; shift ;;
        -h|--help) usage; exit 0 ;;
        *) fail "未知选项 $1，请参阅 --help" ;;
    esac
done

if ! "$check_only" && (( ${#alignment[@]} != 4 )); then
    fail '请通过 --map-to-camera-init 提供现场标定的 X Y Z YAW'
fi
if (( ${#alignment[@]} > 0 )); then
    for value in "${alignment[@]}"; do
        [[ "$value" =~ ^[+-]?([0-9]+(\.[0-9]*)?|\.[0-9]+)$ ]] || fail "标定坐标必须是有限十进制数，收到 $value"
    done
fi

workspace_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ros_setup=${ROS_SETUP:-/opt/ros/jazzy/setup.bash}
nav_install_dir=${NAV_INSTALL_DIR:-$workspace_dir/install}
[[ -r "$ros_setup" ]] || fail "找不到 ROS 环境 $ros_setup"
[[ -r "$nav_install_dir/setup.bash" ]] || fail "找不到工作区环境 $nav_install_dir/setup.bash"
source "$ros_setup"
source "$nav_install_dir/setup.bash"
cd "$workspace_dir"
set -u

packages=(navi2 point_lio tf2_ros)
if "$use_rviz"; then
    packages+=(rviz2 waypoint_editor)
fi
if "$enable_chassis"; then
    packages+=(ros2_libxr ros_interfaces)
fi
for package in "${packages[@]}"; do
    ros2 pkg prefix "$package" >/dev/null || fail "找不到 ROS 包 $package"
done

navi_share=$(ros2 pkg prefix --share navi2)
map_yaml=$navi_share/maps/slalom/slalom.yaml
waypoint_file=$navi_share/maps/slalom/waypoints.csv
bt_xml=$navi_share/behavior_tree/navigate_slalom.xml
rviz_config=$navi_share/config/slalom.rviz
for path in "$map_yaml" "$waypoint_file" "$bt_xml"; do
    [[ -r "$path" ]] || fail "找不到 $path，请重新构建 navi2"
done
if "$use_rviz"; then
    [[ -r "$rviz_config" ]] || fail "找不到 $rviz_config，请重新构建 navi2"
fi

log_root=${LOG_DIR:-$workspace_dir/log}
mkdir -p "$log_root"
run_dir=$(mktemp -d "$log_root/slalom-real-XXXXXXXX")
params_file=$(realpath "$run_dir/nav2.yaml")
/usr/bin/python3 - "$navi_share/params/sentry1.yaml" "$map_yaml" "$bt_xml" "$params_file" <<'PY'
import sys
from pathlib import Path

import yaml

base_file, map_file, bt_xml, output_file = map(Path, sys.argv[1:])
map_config = yaml.safe_load(map_file.read_text())
map_image = map_file.parent / map_config["image"]
with map_image.open("rb") as image:
    if image.read(2) not in (b"P2", b"P5"):
        raise SystemExit(f"地图图像不是 PGM 文件 {map_image}")

params = yaml.safe_load(base_file.read_text())
params["map_server"]["ros__parameters"]["yaml_filename"] = str(map_file)
params.setdefault("amcl", {}).setdefault("ros__parameters", {})["tf_broadcast"] = False
params["bt_navigator"]["ros__parameters"]["default_nav_through_poses_bt_xml"] = str(bt_xml)
planner = params["planner_server"]["ros__parameters"]["MincoPlanner"]
planner["rog_map"]["projection"]["prior_map"].update(
    yaml_path=str(map_file), pgm_path="", frame_id="map",
)
planner["minco_optimizer"].update(
    enable_yaw_opt=False, safe_dist=max(0.55, planner["minco_optimizer"]["safe_dist"]),
    max_velocity=0.45, min_turn_vel=0.20, max_acceleration=0.6,
)
planner["recovery_server"]["escape_speed"] = 0.20
controller = params["controller_server"]["ros__parameters"]
controller["general_goal_checker"]["yaw_goal_tolerance"] = 3.141592653589793
controller["FollowPath"].update(
    vx_min=-0.30, vx_max=0.30, vy_min=-0.30, vy_max=0.30,
    ax_min=-0.6, ax_max=0.6, ay_min=-0.6, ay_max=0.6,
    omega_min=0.0, omega_max=0.0, use_small_gyro_mode=False,
    deadzone_speed_threshold=0.04,
)
output_file.write_text(yaml.safe_dump(params, sort_keys=False))
PY

navigation=(ros2 launch navi2 navigation2.launch.py "map:=$map_yaml" "params_file:=$params_file"
    use_sim_time:=false use_rviz:=false)
printf '[start_test] 地图 %s\n[start_test] 日志与生效参数 %s\n' "$map_yaml" "$run_dir"
if "$check_only"; then
    "${navigation[@]}" --show-args >/dev/null
    printf '[start_test] 配置检查通过\n'
    exit 0
fi

active_nodes=$(timeout 8s ros2 node list --no-daemon --spin-time 2) || fail '无法检查当前 ROS 域'
while IFS= read -r node_name; do
    case "$node_name" in
        /map_server|/amcl|/slam_toolbox|/gicp_relocalization_node|/static_tf_map_to_camera_init|\
        /map_to_camera_init|/slalom_map_to_camera_init|/livox_pointlio_container|/bt_navigator|/ros2_libxr|/bt_manager)
            fail "当前 ROS 域已有 $node_name，请先结束已有启动进程"
            ;;
    esac
done <<< "$active_nodes"

child_pids=()
cleanup() {
    local child_index
    for (( child_index=${#child_pids[@]}-1; child_index>=0; child_index-- )); do
        kill -TERM -- "-${child_pids[$child_index]}" 2>/dev/null || true
    done
    wait || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

start_process() {
    local name=$1
    shift
    setsid "$@" >"$run_dir/$name.log" 2>&1 &
    child_pids+=("$!")
}

start_process point_lio ros2 launch point_lio single_livox_pointlio_intra_process.launch.py
printf '[start_test] 等待 Point-LIO 初始化，请保持车辆静止\n'
timeout 50s ros2 topic echo /cloud_registered_full sensor_msgs/msg/PointCloud2 \
    --once --timeout 40 --qos-profile sensor_data \
    --field header >"$run_dir/point_lio_ready.log" 2>&1 || fail "等待 Point-LIO 点云超时，详见 $run_dir/point_lio.log"

start_process map_tf ros2 run tf2_ros static_transform_publisher \
    --x "${alignment[0]}" --y "${alignment[1]}" --z "${alignment[2]}" --yaw "${alignment[3]}" \
    --frame-id map --child-frame-id camera_init --ros-args -r __node:=slalom_map_to_camera_init
start_process navigation "${navigation[@]}"
if "$use_rviz"; then
    start_process rviz ros2 run rviz2 rviz2 -d "$rviz_config"
fi

printf '[start_test] 等待 Nav2 生命周期节点激活\n'
for lifecycle_node in /map_server /bt_navigator; do
    deadline=$((SECONDS + 45))
    until lifecycle_result=$(timeout 5s ros2 lifecycle get --no-daemon --spin-time 1 "$lifecycle_node" 2>/dev/null) &&
        [[ $'\n'"$lifecycle_result"$'\n' == *$'\nactive [3]\n'* ]]; do
        (( SECONDS < deadline )) || fail "$lifecycle_node 未激活，详见 $run_dir/navigation.log"
        sleep 1
    done
done

if "$enable_chassis"; then
    chassis_behavior_topic=/slalom_test/chassis_behavior
    start_process libxr ros2 launch ros2_libxr ros2_libxr_launch.py "behavior_topic:=$chassis_behavior_topic"
    start_process chassis_behavior ros2 topic pub -r 10 "$chassis_behavior_topic" ros_interfaces/msg/Behavior \
        '{desired_stance: 2, not_aim_enemy: true, use_gyro_mode: false}'
    printf '[start_test] 已启动 LibXR 底盘桥\n'
fi
printf '[start_test] 导航已就绪，可在 RViz 手动发送航点任务\n'
wait -n || fail "启动进程异常退出，详见 $run_dir"
