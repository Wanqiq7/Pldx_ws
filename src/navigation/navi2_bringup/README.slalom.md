# Gazebo PGM 绕桩仿真

从工作区根目录执行。现有 `install` 已包含本场景时，可以直接启动。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
colcon build --build-base build --install-base install --symlink-install \
    --packages-select navi2 sentry_simulation waypoint_editor \
    --allow-overriding navi2 sentry_simulation waypoint_editor
source install/setup.bash
export ROS_DOMAIN_ID=169 GZ_PARTITION=slalom
ros2 launch sentry_simulation simulation.launch.py world:=slalom use_icp:=false
```

Gazebo 使用与 RMUL 2027 3v3 折叠仿真相同的工具栏、场景面板和相机视角，相机以绕桩出生点为参照。
RViz 使用同一套面板、视角和显示项，相机焦点设在绕桩场地中央。**Map** 显示绕桩 PGM，**TF** 显示机器人位姿，
**Global Planner** 下可查看 MINCO 轨迹，**PointCloud2** 可开关实时点云 `/cloud_registered_full`。
启动时，Waypoint Editor 自动加载 `maps/slalom/waypoints.csv` 的 13 个航点，并在地图上显示编号和连接线。
每个弯保留入弯、外侧和折返三个航点，Slalom 行为树在距中间航点 0.50 m 时切换到下一段。
原 21 点路线保留在同目录的 `waypoints_21.csv`，可以通过 **Load WPs** 载入对比。
Gazebo 出生点 `(2.0, 1.0)` 已与地图对齐。导航就绪后，在面板点击 **Navigate Through WPs** 发送一次任务。
点击 **Cancel Navigation** 可取消当前任务。用 **Load WPs** 可重新载入默认路线或导入编辑后的 CSV。
绕桩场景默认使用可折叠的 Real 模型。原地停稳后，点击 Gazebo 的 3D 视图，按 **F** 折叠、**R** 展开。
运行当前绕桩路线前，请等待上装恢复展开并完成导航初始化。

若要验收路线，可在点击导航前从第二个终端启动观察脚本。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=169 GZ_PARTITION=slalom
/usr/bin/python3 scripts/check_sim_slalom.py --observe --report /tmp/slalom-result.json
```

无桌面运行时，在仿真启动命令末尾添加 `headless:=true headless_rendering:=true rviz:=false`，
并从验收命令中去掉 `--observe`，由脚本执行一次自动回归。
自动回归支持 `--waypoints src/navigation/navi2_bringup/maps/slalom/waypoints_21.csv`，可在当前切点半径下对比原 21 点路线。两条路线使用相同的 Gazebo 真值检查点。

脚本依赖 Gazebo Harmonic 的 `python3-gz-transport13` 和 `python3-gz-msgs10`。
任务从 `(2.0, 1.0)` 向右起步，自下而上沿五条近水平的横向路段往返。
每次从桩的下方进入，经外侧改变平移方向，再从桩的上方折返。四个弯的外侧依次为右、左、右、左，
最后向右到达 `(8.0, 7.0)`。命令只下发一次，MINCO 和 MPC 逐段规划与跟踪。
`slalom` 场景关闭 MINCO 的 yaw 优化，MPC 将 `angular.z` 固定为 0，底盘仅接收 XY 平移速度。

验收使用 Gazebo 真值，要求依次通过四个弯各自的入弯、外侧和折返点，且全程无桩或墙接触。
起步后在终点区域外，平移速度不超过 0.05 m/s 达到 0.50 秒即判定为中途停顿。
终点要求车中心距目标不超过 0.20 m、平移速度不超过 0.05 m/s，持续 2 秒。车头朝向不限。
脚本检查 `/cmd_vel_mpc` 和 `/sim/cmd_vel` 的 yaw 指令均为 0，并记录 Gazebo 实测 yaw 角速度峰值。
报告记录各检查点的实测位置和速度，以及完整采样轨迹。复跑前重启仿真以恢复出生位姿。
