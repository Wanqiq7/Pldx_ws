# MuJoCo PGM 绕桩仿真

从工作区根目录执行。现有 `install/` 已包含本场景且 `/home/wanqiq/Mujoco` 已构建时，可以直接启动：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
colcon build --build-base build --install-base install --symlink-install \
    --packages-select navi2 waypoint_editor \
    --allow-overriding navi2 waypoint_editor
source install/setup.bash
./start_sim.sh --scene slalom --phase navigation --rviz
```

RViz 相机焦点设在绕桩场地中央。**Map** 显示绕桩 PGM，**TF** 显示机器人位姿，
**Global Planner** 下可查看 MINCO 轨迹，**PointCloud2** 可开关实时点云 `/cloud_registered_full`。
启动时，Waypoint Editor 自动加载 `maps/slalom/waypoints.csv` 的 13 个航点，并在地图上显示编号和连接线。
每个弯保留入弯、外侧和折返三个航点，Slalom 路径在距中间航点 0.50 m 时切换到下一段。
原 21 点路线保留在同目录的 `waypoints_21.csv`，可以通过 **Load WPs** 载入对比。

出生点 `(2.0, 1.0)` 已与地图对齐。导航就绪后，在面板点击 **Navigate Through WPs** 发送一次任务。
点击 **Cancel Navigation** 可取消当前任务。用 **Load WPs** 可重新载入默认路线或导入编辑后的 CSV。

任务从 `(2.0, 1.0)` 向右起步，自下而上沿五条近水平的横向路段往返。
每次从桩的下方进入，经外侧改变平移方向，再从桩的上方折返。四个弯的外侧依次为右、左、右、左，
最后向右到达 `(8.0, 7.0)`。命令只下发一次，MINCO 和 MPC 逐段规划与跟踪。
`slalom` 场景关闭 MINCO 的 yaw 优化，MPC 将 `angular.z` 固定为 0，底盘仅接收 XY 平移速度。
