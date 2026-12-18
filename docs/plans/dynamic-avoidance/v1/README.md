# 动态避障第一版

首版覆盖导航方案第 1–3 步。现有导航工作树已接入单车横穿检测、制动与原航点续行。实车继续默认关闭。未实现主动绕行、四车速度场或制动中直接切轨。

## 工作树和提交

开工时的 develop 包含独立 nav_executor、ROGMap 新版、轨迹扫掠、底盘里程计以及 LIO 会话等未提交改动。提交只包含本次增量。可单独提交的模块和测试在 src 中。其余 14 个已有改动的文件包含未跟踪的 nav_executor_node.cpp，针对它们的增量保存在 [integration.patch](integration.patch)。当前工作树已经包含这些改动，不能重复应用。可在仓库根目录只读核对。

```bash
git apply --reverse --check docs/plans/dynamic-avoidance/v1/integration.patch
```

如果要在另一份工作树复现，需要先还原同一份开工前的独立导航源码，再用 git apply --check 检查补丁，检查通过后方可应用。单独检出原始 HEAD 缺少这些依赖。合入独立导航基线后，可在集成提交中直接纳入已修改的源文件并移除临时补丁。

## 工作模式

- `off` 是默认值。不开启前景跟踪或动态许可。
- `shadow` 使用工作线程检查时空冲突，按轨迹时间估算进度，记录旁路判断，不控制速度。
- `guard` 需要显式填写仿真或实测标定值。启用后限制规划速度，并在实际控制输出处复核。模式切换需要重启。参数缺失、无效或不足以覆盖停车距离和时间时拒绝启动。

下列数值只用于本次平面 MuJoCo 场景。场景脚本在独立输出目录生成配置，规划速度取 1.25 m/s，车辆半径 0.321 m，控制器死区 0.02 m/s。未改实车参数、地图、TF、雷达外参或 IP。

```yaml
nav_executor:
  ros__parameters:
    planner:
      dynamic_avoidance:
        mode: guard
        trace: true
        response_sec: 0.20
        deceleration: 2.0
        speed_limit: 1.55
        visible_range: 3.5
        horizon_sec: 1.5
        target_radius: 0.36
        observation_timeout_sec: 0.20
        max_skew_sec: 0.08
        hold_timeout_sec: 8.0
```

## 数据与执行

ROGMap 在更新后提取当帧命中与前景掩码的交集，关闭可视化时仍工作。跟踪工作线程只保留最新待处理帧。相对车距和局部地高用于筛点，聚类中心在进入 Kalman 前变回固定的 camera_init 坐标。短时漏检使用最后真实命中，保留至多 0.5 s。观测和地图带会话、序号及时戳。观察中断、会话切换和换图会使旧代次过期。

规划器按同一发布时间戳复核新轨迹，执行期按控制器反馈的参考进度再次检查。检查覆盖多项式曲线、MPC 插值和停留末点。保留原静态地图约束。MPC 是 /cmd_vel_mpc 唯一发布者。隧道整形之后，实际指令还要通过进程内许可、速度、可见距离和制动扫掠检查。许可最长 90 ms，且不超过本次观测剩余有效期。

冲突或许可失效时，撤销参考并保持零速。制动阶段要求 /chassis/odom 持续至少 0.20 s 实测平移速度不超过 0.05 m/s。等待期间以新鲜观测复核新计划，使用原航点续行。超时终止任务。停车不会自动推进航点。取消和定位失信由执行器优先处理。

## 验证方法

在导航仓库执行构建和测试。仿真脚本来自配套 MuJoCo 仓库 tests/navigation，需要 Python 环境同时提供 MuJoCo、NumPy、PyYAML 与 Jazzy 的 rclpy。以下命令在独占本机 ROS 域中运行，需将 MUJOCO_ROOT 设为该仓库根目录。

```bash
source /opt/ros/jazzy/setup.bash
./build.bash
source install/setup.bash
export NAVIGATION_ROOT="$PWD" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=163
unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER
colcon test --packages-select ros_interfaces dbscan_cluster rog_map minco_planner minco_controller navi2 --event-handlers console_cohesion+
colcon test-result --verbose
scene="$MUJOCO_ROOT/tests/navigation"
out=$(mktemp -d)
python3 "$scene/test_dynamic_crossing.py"
python3 "$scene/dynamic_crossing.py" > "$out/brakes.json"
python3 "$scene/run_dynamic_crossing.py" "$out/empty" --mode off --empty
python3 "$scene/run_dynamic_crossing.py" "$out/crossing" --mode guard
python3 "$scene/run_dynamic_crossing.py" "$out/early" --cross-at 0.1
python3 "$scene/run_dynamic_crossing.py" "$out/late" --cross-at 4.1
python3 "$scene/run_dynamic_crossing.py" "$out/loss" --empty --dropout
python3 "$scene/run_dynamic_crossing.py" "$out/odom" --empty --odom-dropout
python3 "$scene/run_dynamic_crossing.py" "$out/reset" --empty --reset
python3 "$scene/run_dynamic_crossing.py" "$out/cancel" --reset --cancel
python3 "$scene/run_dynamic_crossing.py" "$out/localization" --empty --localization
python3 "$scene/run_dynamic_crossing.py" "$out/fail" --empty --permanent-dropout
```

横穿时间相对单次发送的导航目标。去掉 --empty 并使用 --mode off 或 --mode shadow 可测量无制动保护下的接触基线。接触和超时将返回非零状态并保留记录。每次使用新目录。result.json 包含结果和故障窗口统计，trace.csv 记录物理状态、车体命令、参考 ID、脚本目标和接触时间。commands.csv 单列指令接收时刻，executor.log 记录跟踪、复核和状态转换。ROS 时钟比物理时间多 1 s，任务在物理时间 1 s 发出。

## 适用范围

脚本通过 MuJoCo 射线生成配准点云，使用理想底盘里程计与固定地图关系，单独注入定位状态和会话边界。真值目标只用于评测。简化车模采用平面受限速度伺服，坡度试验通过改变切向重力模拟。响应时间受 10 ms 采样间隔限制。预测误差是可见点簇中心与脚本车体中心之差，不能作为完整车体的误差保证。

聚类连接距离按 0.5 m 方车的对角线取 0.72 m。相近车辆可能合并，遮挡可能导致漏检。扇区回波只提供可见距离估计。实车启用前仍需验证不同距离和方位的跟踪误差、制动距离、端到端延迟、盲区、真实定位恢复、下位机失联保护及多车场景。
