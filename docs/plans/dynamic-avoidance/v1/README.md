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
- `guard` 目前只接受使用仿真时钟的 `mujoco_flat_v1` 圆形底盘测试配置。启用后限制规划速度，并在实际控制输出处复核。模式切换需要重启。没有对应标定、使用多边形轮廓或参数不足以覆盖停车距离和时间时拒绝启动。该开关无法识别混入仿真域的真实硬件。

下列数值只用于本次平面 MuJoCo 场景。场景脚本在独立输出目录生成配置，规划速度取 1.25 m/s，车辆半径 0.321 m，控制器死区 0.02 m/s。未改实车参数、地图、TF、雷达外参或 IP。

```yaml
nav_executor:
  ros__parameters:
    use_sim_time: true
    planner:
      dynamic_avoidance:
        mode: guard
        calibration_profile: mujoco_flat_v1
        trace: true
        response_sec: 0.20
        deceleration: 2.7
        speed_limit: 1.5
        visible_range: 3.0
        horizon_sec: 1.5
        target_radius: 0.36
        observation_timeout_sec: 0.20
        max_skew_sec: 0.08
        hold_timeout_sec: 8.0
```

## 数据与执行

ROGMap 在更新后提取当帧命中与前景掩码的交集，关闭可视化时仍工作。跟踪工作线程只保留最新待处理帧。相对车距和局部地高用于筛点，聚类中心在进入 Kalman 前变回固定的 camera_init 坐标。跟踪器最多保留 0.5 s 的漏检轨迹。保护模块独立记住丢失目标的最后位置和误差范围。原方向被遮挡、仅其他方向有回波、同帧重复检查都不能证明通道恢复。只有两帧观测覆盖原目标所在扇区并看至其后方，才移除这条约束。观测带雷达坐标系、会话、地图版次、序号、有效范围及时戳。观察中断、会话切换和换图会使旧代次过期。

规划器按同一发布时间戳复核新轨迹，执行期按控制器反馈的参考进度再次检查。检查覆盖多项式曲线、MPC 插值和停留末点。保留原静态地图约束。MPC 是 /cmd_vel_mpc 唯一发布者。隧道整形之后，实际指令还要通过进程内许可、速度、可见距离和制动扫掠检查。许可上限为 90 ms，并受底盘样本的 80 ms 和点云的 200 ms 有效期约束。按实测速度推算发令位置，用仿真伺服每轴最大加速度 3 m/s² 扩展位置误差。发令处将 80 ms 许可、20 ms 看门狗周期、10 ms 控制周期和 10 ms 伺服采样合计为 120 ms 反应窗口。规划保留 200 ms 总响应预算。换轨瞬间降低速度指令时，仍按实际速度和可达到的最大减速度检查停车范围。参考进度超出已检查的时间余量也将拒绝。

冲突或许可失效时，撤销参考并保持零速。制动阶段要求 /chassis/odom 持续至少 0.20 s 实测平移速度不超过 0.05 m/s。等待期间以新鲜观测复核新计划，使用原航点续行。持续阻塞 1 s 后尝试一次全局重搜。累计 32 次有效尝试或等待超过 8 s 后终止任务。守护模式下静态无解也采用停车重试，禁用无许可的推离动作。停车不会自动推进航点。取消和定位失信由执行器优先处理。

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
python3 "$scene/run_dynamic_crossing.py" "$out/crossdrop" --dropout
python3 "$scene/run_dynamic_crossing.py" "$out/odom" --empty --odom-dropout
python3 "$scene/run_dynamic_crossing.py" "$out/reset" --empty --reset
python3 "$scene/run_dynamic_crossing.py" "$out/cancel" --empty --reset --cancel
python3 "$scene/run_dynamic_crossing.py" "$out/localization" --empty --localization
python3 "$scene/run_dynamic_crossing.py" "$out/fail" --empty --permanent-dropout
```

横穿时间相对单次发送的导航目标。去掉 --empty 并使用 --mode off 或 --mode shadow 可测量无制动保护下的接触基线。接触、意外超时、错时组触发制动或故障窗口出现运动指令都返回非零状态并保留记录。永久断流预期任务超时失败。每次使用新目录。result.json 包含结果和故障窗口统计，trace.csv 记录物理状态、车体命令、参考 ID、脚本目标和接触时间。commands.csv 记录指令接收时刻、平移和角速度以及当时最近收到的参考信息，executor.log 记录跟踪、复核和状态转换。两个话题的接收顺序可能不同，故障后是否仍使用旧参考以控制器实际发令的 [GuardCommand] 日志为准。ROS 时钟比物理时间多 1 s，任务在物理时间 1 s 发出。

## 仿真标定范围

在 0.5、1.0、1.5、2.0 m/s，0°、45°、90°、180°，坡度 −5°、0°、5° 共 [48 种组合](braking.csv) 下发零速度。周期为 10 ms，所有组合在第一采样周期检测到速度下降。平地 1.5 m/s 正向停车距离为 0.374 m，该速度档含坡度的最大值为 0.523 m。这里只测速度伺服，未测传感器至下位机的物理延迟。

以目标在任务开始后 1.91、2.38、3.84 s 横穿的三组旁路数据估计平地预测误差。仅使用距雷达不超过 3 m、同一目标持续至少 0.60 s、有当帧真实命中的确认样本。三组合计 242 条。下表单位为米，时间从最后真实命中算起。被跟踪车辆为 0.5 m 见方的方车，外接半径向上取 0.36 m。对这些样本，将实测的最大中心误差加在该半径上即可包围脚本方车，仍需另加自车半径。

| 预测时间 | 0.25 s | 0.50 s | 1.00 s | 1.50 s |
|---|---:|---:|---:|---:|
| 三组中心偏差最大值 | 0.348 | 0.387 | 0.470 | 0.557 |
| 首版采用的误差余量 | 0.408 | 0.465 | 0.580 | 0.695 |

保护计算取 `0.35 + 0.23 × 预测秒数`，与协方差给出的标准差取大，另计漏检。对新目标、远距离目标及未确认目标，按最后位置加 1.2 m/s 的可达范围检查。这个速度来自本次横穿脚本。该余量属于单一工况的经验设置，不能视为其他速度、方向、遮挡或地形的安全证明。

## 2026-12-18 仿真记录

ROS 2 Jazzy 全量构建后对改动包做增量重建。六包测试和全工作区测试均通过。汇总 264 项，0 错误、0 失败，既有的 MpcSolver.DISABLED_Benchmark 跳过。MuJoCo 单元测试 2 项通过。执行 ROS 测试时独立使用工作区的 Python 环境，混用 MuJoCo 虚拟环境中的 NumPy 会让系统 SciPy 导入失败。

横穿车速度 1.2 m/s，目标只发一次，交叉点位于 x = 2 m，终点位于 x = 4 m。下表为 15 场景中各一次运行的实测值。详细数值见 [trials.csv](trials.csv)，计时从发目标算起。接触时长按 1 ms 物理步计数。

| 场景 | 结果 |
|---|---|
| 空场 | off、shadow、guard 分别在 4.18、4.15、4.16 s 到达。三组均无接触。 |
| 同步横穿基线 | off 接触 257 ms，15 s 未完成。shadow 接触 232 ms 后到达。两者均按预期触发接触断言。 |
| 同步横穿 guard | 0.17 s 起步，0.54 s 开始持续停稳，5.55 s 恢复跟踪，10.16 s 到达。最小轮廓间隙 1.290 m。 |
| 提前 2 s | **直通未通过**。起步阶段触发一次制动，3.88 s 达到起步速度，8.61 s 到达，零接触。关闭保护的两次补测也有起步延迟或超时。保留原静态地图和整段轨迹的硬约束。 |
| 延后 2 s | 无制动和接触，4.16 s 到达，最小间隙 1.090 m。 |
| 短时故障 | 空场点云断流、横穿中点云断流、底盘里程计断流、LIO 会话重置、定位失信恢复后均到达原目标。 |
| 取消及永久断流 | 重置后取消得到 canceled。永久断流 9.24 s 返回 failed。所有故障用例均无接触，静默窗口内非零命令数和恢复后复用旧参考数均为 0。 |

开发中出现过延后横穿时制动过晚、停在交点内被撞的情况。一次中间版本的十次延后横穿中有两次接触。将实测状态加入回归测试后，修正了重复计入预测误差、观测与控制延迟、换轨时低速指令与底盘实测速度间的差异。遇到新点云与放行并发时，在原检查预算内再复核一次。原失败记录和最终重复试跑分开列在 CSV 中。

修正后重新安装，在独立 ROS 域完成 10 轮配对重复试跑。同步组 10/10 在交点前停稳并到达原目标，耗时 9.38–10.57 s，其中一轮发生两次制动。延后组 10/10 无制动到达，耗时 4.09–4.16 s。两组均零接触，最小间隙分别为 1.290 m 和 1.090 m。这些是相同几何和相位的调度重复，尚未完成 30 次独立留出验收。

CSV 中 matrix 为最终 15 场景，repeat 为最终配对，before_fix 为中间版本。配对的编号后缀 -0 表示同步，-1 表示延后。exit_code 为测试脚本退出码，status 为导航任务结果，时间单位为秒，contact_ms 为毫秒，距离为米。空白为该场景不适用或没有相应证据。仿真仓库提交为 41d3b78 和 9dceedd。

## 适用范围

脚本通过 MuJoCo 射线生成配准点云，使用理想底盘里程计与固定地图关系，单独注入定位状态和会话边界。真值目标只用于评测。简化车模采用平面受限速度伺服，坡度试验通过改变切向重力模拟。响应时间受 10 ms 采样间隔限制。预测误差是可见点簇中心与脚本车体中心之差，不能作为完整车体的误差保证。

聚类连接距离按 0.5 m 方车的对角线取 0.72 m。相近车辆可能合并，遮挡可能导致漏检。扇区回波只提供可见距离估计。实车启用前仍需验证不同距离和方位的跟踪误差、制动距离、端到端延迟、盲区、真实定位恢复、下位机失联保护及多车场景。
