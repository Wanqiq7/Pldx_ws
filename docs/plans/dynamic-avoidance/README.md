# 哨兵导航 V2 对照实施方案

2026-12-18 · 设计提案，尚未实施。按导航工作树 `develop`（HEAD `0c29c4d8545f`）及外部 MuJoCo 工作树（HEAD `f10bfa0461c1`）的当前文件核对。两处均有未提交修改。下文 `M` 指 [仿真入口](../../../start_sim.sh#L12) 选中的 MuJoCo 仓库。本文中的模式、接口和验收值均为提议，现状和实测另行标明。

**先让车在横穿目标前可靠停住，目标离开后继续原任务，再让它学会提前绕行。** 复用 ROGMap、现有聚类跟踪、MINCO 和 MPC。第一阶段只记录预测，第二阶段允许预测阻止危险动作，第三阶段才让预测改变局部轨迹。这样能分别回答车辆有没有看见、来不来得及停、主动绕行是否值得。

## 视频能证明什么，工程还缺什么

对照用户提供的《RoboMaster 哨兵导航 V2｜RMUC 2026 全栈实测》。片中为 Gazebo Harmonic 与 RViz 仿真，以下时间取自画面和字幕。视频未公开 `velocity_delta` 的计算公式、误差边界或实车刹停数据。

| 片段 | 可以复核的行为 | 本工程的起点与优先级 |
|---|---|---|
| 00:10–00:18，03:41–03:56 | 片中双 MID-360，展示各模块频率和 P99 耗时 | [默认单雷达](../../../start.bash#L99)，[导航进程内组装规划和控制](../../../src/navigation/navi2_bringup/src/nav_executor_node.cpp#L193)。P0 先测单雷达可见距离和延迟，双雷达按盲区证据另评。 |
| 00:25–01:50 | 平地、坡面、斜隧道、崖边和约 5 cm 高地边沿 | 已有[斜隧道和低梁测试](../../../src/perception/rog_map/test/test_rog_map_v2_terrain.cpp#L419)及[5 cm 落差与 4.7 cm 边沿测试](../../../src/perception/rog_map/test/test_rog_map_v2_terrain.cpp#L438)。P0 保住硬边界，P1 复核坡面误占、过洞和限速。 |
| 01:53–02:25 | 注入 1.09 m、55.4° 漂移。画面报告 1.916 s 恢复跟踪、恢复后 XY ATE 15.3 mm。02:00 附近可见制动、实测停稳、等待、新轨迹提交 | 已有[同幅度的创新量拒绝测试](../../../src/perception/icp_relocalization/test/test_localization_v2.cpp#L208)和[暂停、续行逻辑](../../../src/navigation/navi2_bringup/src/nav_executor_node.cpp#L951)。P0 隔离旧会话，P1 分别测量定位恢复、重新运动和完成原任务的耗时。 |
| 02:26–03:20 | 四个同尺寸运动目标，02:41 日志出现制动中提交新轨迹，02:49 迎面车速约 1.2 m/s | [聚类节点](../../../src/perception/dbscan_cluster/src/ros_interface.cpp#L103)能发框、ID 和速度。[默认启动](../../../src/navigation/navi2_bringup/launch/navigation_launch.py#L43)未接入这条数据流，[规划状态机](../../../src/navigation/minco_planner/include/minco_core/minco_fsm.hpp#L15)缺少制动和等待。P0 补齐。 |
| 03:21–03:39 | 保留 TrackerBox，对比关闭和开启速度场，开启时更早横向绕行 | 目前 [MINCO 位置代价](../../../src/navigation/minco_planner/src/traj_opt/minco_optimizer.cpp#L321)只查询位置。P0 做同一时刻的冲突检查，P1 用时变代价优化绕行与让行。 |

## 第一批工作如何拆分

按下表顺序开发和验收。新增 `planner.dynamic_avoidance.mode`，默认 `off`，只在启动时选择。下表给出各阶段最高可用模式。

| 步骤 | 改动范围与产物 | 完成条件 |
|---|---|---|
| 1 · P0 基线，`off` | 在 `M/tests/navigation` 增加脚本化横穿车、接触和真值记录。导航侧记录点云、快照、轨迹、制动、最终指令和实测速度的关联时间线 | 目标可被激光看见且能产生物理接触。空场与横穿回放可复现，测出不同速度、方向、坡度下的制动距离和响应延迟。 |
| 2 · P0 跟踪，`shadow` | `rog_map` 提供当帧观测，`dbscan_cluster` 导出跟踪库，`minco_planner` 接收只读快照。先离线计算冲突，再在线旁路记录 | 关闭 RViz 仍有更新。平移场景后检测等价，漏检、遮挡、重置可区分。旁路无权修改指令。 |
| 3 · P0 制动与恢复，`guard` | `TrajectorySafetyChecker` 增加时域检查，`MincoFsm` 增加制动和等待，控制器回传执行进度并在输出前检查许可 | 遇到单车横穿时能停车再续行。失联、定位重置和撤销并发时，旧指令不能再次生效。建议在此交付第一版。 |
| 4 · P1 主动绕行，`full` | `MincoOptimizer` 增加时变风险及梯度，局部规划比较左绕、右绕、延时通过，保留步骤 3 的检查 | 数值梯度通过。与 `guard` 同条件对照，安全及到达率达标，等待或任务耗时有可复现收益。 |
| 5 · P1 综合验证 | 地形和定位专项可从步骤 1 并行开展，最后合入四车、坡道、隧道、漂移联合测试 | 原任务、最小间距、异常恢复和周期预算全部报告。任何一项未达标均保留原默认配置。 |

## 研究依据与方法取舍

**选择按预计通过时间查询动态风险。** Fiorini 与 Shiller 的 Velocity Obstacles 用相对速度和目标轮廓刻画未来冲突，并在每次更新中重新计算，以适应速度变化。ORCA 将避碰责任在两车间各分一半，适用于预期双方均执行避让的场景。这里仅从传感器观测其他小车，首版采用单方避让和有界的短时恒速外推。空间里的速度方向热图适合解释轨迹变化，规划仍要比较同一时刻的车体与目标占据范围，避免把不同时刻经过同一区域判为冲突。[Fiorini 与 Shiller，§3 和 §6](https://www.ariel.ac.il/sites/shiller/papers/fiorini98motion.pdf) · [ORCA 作者项目页](https://gamma-web.iacs.umd.edu/ORCA/)

**接入 MINCO 的空间和时间梯度。** Wang 等给出对连续时间惩罚做梯形求积的方法。Zhou 等进一步按同一绝对时刻计算其他机器人的椭圆距离，并推导前序分段时长对避碰代价的梯度。本项目拟用平面椭圆表示软代价的作用范围。对距观测时间 `Δt = t_eval − t_obs` 的目标，取预测中心 `μ_i = p_i + v_i Δt`，以膨胀后椭圆矩阵 `Q_i` 定义 `g_i = 1 − (p − μ_i)ᵀQ_i(p − μ_i)`，沿候选轨迹积分 `Σ_i w_i max(0, g_i)³`。椭圆轴长根据目标尺寸、自车轮廓及预测误差调节，只作优化偏好。第 `k` 段采样时间为 `t_start + Σ_{j<k} T_j + u T_k`。优化段时长时，目标外推和包络若随时间变化，梯度须包含其显式时间项，并用有限差分覆盖前序段时长。论文演示接收其他机器人发布的轨迹，工程中的传感器外推误差需要独立验收。[Wang 等，§V-D，式 (88)–(90)](https://zhepeiwang.github.io/pubs/tro_2022_gcopter.pdf#page=12) · [Zhou 等，§III-D.5，式 (21)–(30)](https://arxiv.org/pdf/2106.12481#page=5)

**用连续区间复核和可停性约束处理执行。** 对候选轨迹按时间划分检查区间，复用现有连续扫掠思想，同时核对同一区间目标预测包络。相离可通过，重叠时继续细分，预算耗尽仍不确定则拒绝。MADER 的区间外包络设计提供参考，其多机保证依赖已承诺轨迹和提交前复查。Fox 等的动态窗口法另以可在障碍前停车作为速度准入条件。工程中可用 `v·τ + v²/(2a_eff) + margin` 估计静态场景的停车空间，`τ` 取实测闭环响应延迟，`a_eff` 取可稳定达到的有效减速度。动态会车还需沿制动轨迹复核同时刻占据，恢复前检查新轨迹和实际底盘状态。恒速模型只在经验证的短预测窗口内使用，具体权重、裕量和窗口由回放与仿真标定。这是本项目拟采用的模型，视频展示了速度场的效果与状态转换。[现有连续轨迹检查](../../../src/navigation/minco_planner/src/minco_core/components/trajectory_safety_checker.cpp#L132) · [Tordesillas 与 How，MADER](https://arxiv.org/abs/2010.11061) · [Fox 等，§3.1(b)](https://publications.ri.cmu.edu/storage/publications/pub_files/pub1/fox_dieter_1996_1/fox_dieter_1996_1.pdf#page=4)

## P0 · 数据要能追溯到一次真实观测

沿用[规划器持有 ROGMapROS](../../../src/navigation/minco_planner/src/minco_core/minco_planner.cpp#L176)的结构。把[聚类和 Kalman 实现](../../../src/perception/dbscan_cluster/CMakeLists.txt#L32)拆成可链接库，`minco_planner` 负责调度，`rog_map` 只提供观测，保留独立节点供诊断。首版无需变更现有 ROS 消息、TF 发布者及 QoS。

1. **取当帧命中。** [地图输入](../../../src/navigation/navi2_bringup/params/sentry1.yaml#L140)为 `/cloud_registered_full`。[当前前景](../../../src/perception/rog_map/src/rog_map/rog_map.cpp#L925)用近期障碍柱排除膨胀先验，[提取函数](../../../src/perception/rog_map/src/rog_map/rog_map.cpp#L948)遍历积累占据，[发布](../../../src/perception/rog_map/include/rog_map_ros/rog_map_ros2.hpp#L530)受[可视化开关](../../../src/perception/rog_map/include/rog_map_ros/rog_map_ros2.hpp#L876)与订阅数限制。拟在[同帧地图更新](../../../src/perception/rog_map/include/rog_map_ros/rog_map_ros2.hpp#L365)时固定前景掩码、局部地高及窗口原点，只取该次点云与候选柱的交集。锁内保存最小数据，锁外聚类。队列只留最新待处理帧，记录覆盖次数。禁止把历史保留点重复计作测量。
2. **修正筛选。** [独立节点配置](../../../src/perception/dbscan_cluster/config/dbscan_cluster.params.yaml#L4)使用 `/cloud_registered`，默认簇大小 20–50 点。[输入坐标](../../../src/perception/Point-LIO/src/laserMapping.cpp#L919)为 `camera_init`，[固定 Z 和距原点过滤](../../../src/perception/dbscan_cluster/src/dbscan_cluster.cpp#L31)会随场地位置改变结果。按点云戳配准雷达位姿和底盘参考点，用相对车距、局部离地高度、车体自滤和距离分段点数门槛。核对[目前只取最新里程计](../../../src/perception/rog_map/include/rog_map_ros/rog_map_ros2.hpp#L289)造成的时间差。近墙漏检、地高未知、簇粘连都要保留原始障碍约束。
3. **区分测量和外推。** 先保留[距离与框重叠率的贪心关联](../../../src/perception/dbscan_cluster/src/kalman_tracker.cpp#L112)，若同尺寸交叉时频繁换 ID，再对照带门限的全局分配。修正[丢帧时固定 Z](../../../src/perception/dbscan_cluster/src/kalman_tracker.cpp#L254)。按真实戳差预测，重复和倒序帧丢弃，长间隔后重新确认。未确认或合并目标用保守占据，短时失配扩大误差范围。最近冲突目标失联，须有新观测证实通道清空或绕开其可能区域才可放行。
4. **明确快照契约。** [现有障碍消息](../../../src/ros_interfaces/msg/DynamicObstacle.idl)缺少观测年龄与可信度。新增进程内只读 `TrackSnapshot`，含 [LIO 会话](../../../src/ros_interfaces/msg/LioSession.msg)、地图代次、观测时间、序号、坐标系、有效性和覆盖范围。每条轨迹含 ID、最后真实命中戳、该时刻的位置速度、3D 框、协方差、确认状态和漏检时长。只外推一次。区分有效且无目标、视野未覆盖、输入失效。[会话切换](../../../src/perception/rog_map/include/rog_map_ros/rog_map_ros2.hpp#L192)、换图或时间回跳撤销快照与旧任务结果，迟到线程按代次丢弃。预测用 ROS 时间，计算预算用单调时钟，仿真暂停不累计运动时间。[ROS 时间设计](https://design.ros2.org/articles/clock_and_time.html)
5. **固定坐标关系。** 在同一会话的 `camera_init` 坐标系中跟踪，导航仍用 `map`。扩展 [PlanningQuery::capture](../../../src/navigation/minco_planner/src/minco_core/components/map_query_adapters.cpp#L33)，一次求解固定地图、`toField` 和同会话且时差合格的跟踪快照。位置变换到局部场计算，梯度乘旋转矩阵的转置传回。记录每份快照的观测戳与版次，避免把全局定位修正当成目标速度。

**可复现的小样本。** 在已有独立节点上隔离话题，以 10 Hz 输入三个同形点簇，初始中心为 (2,1)、(2,−1)、(12,1) m，X 速度分别为 +1、−1、+1 m/s。每簇用 7×5 网格、6 cm 间隔、Z 交替为 0.08 和 0.38 m。前两簇在 0.7 s 时 ID 延续，估速约 ±0.85 m/s，第三簇被 10 m 原点范围排除。将此转成回归测试时把车和点簇共同平移 10 m，要求相对几何不变时输出等价。该样本未覆盖四车交叉。

## P0 · 决定什么时候必须停

### 看得见多远，才允许开多快

[局部窗口](../../../src/navigation/navi2_bringup/params/sentry1.yaml#L126)名义为 10 m × 10 m，中心还有偏移。[规划上限](../../../src/navigation/navi2_bringup/params/sentry1.yaml#L294)为 3 m/s、2 m/s²。以直线迎面为例，假设从首次可观测到开始有效减速共 0.15 s，减速度稳定为 2 m/s²，对车以 1.2 m/s 继续接近。下表按 `t_stop = τ + v/a_eff`、`d_close = vτ + v²/(2a_eff) + v_other·t_stop` 计算。

| 自车速度 | 停车时间 | 自车移动 | 双方合计接近 | 加两个示例半径 0.321 m 所需初始中心距 |
|---:|---:|---:|---:|---:|
| 2.0 m/s | 1.15 s | 1.30 m | 2.68 m | 3.322 m |
| 2.5 m/s | 1.40 s | 1.94 m | 3.62 m | 4.260 m |
| 3.0 m/s | 1.65 s | 2.70 m | 4.68 m | 5.322 m |

**3 m/s 这一档已经超过名义半窗 5 m**，还没计入误差或自车停稳后对方继续接近的风险。示例半径取自 `M/ros/navigation.launch.py:149–156`，只用于估算。实际按相对方向取可见净距、跟踪稳定距离、局部场边界中的最小值，结合最慢有效减速、最坏响应延迟及误差求速度上限。对盲弯、下坡、横移分别标定。预测可信窗口若短于下一次复核加制动所需时间，先降速或停止。停车位置仍在对车路径上时优先提前选择有侧向余量的让行点，无法规避时记录剩余风险。

### 同一套检查覆盖规划和实际执行

- **几何。** 按[当前车体轮廓](../../../GLOSSARY.md)统一读取外形、参考点及 padding，核对[先验半径](../../../src/navigation/navi2_bringup/src/nav_executor_node.cpp#L116)、[走廊与优化距离](../../../src/navigation/navi2_bringup/params/sentry1.yaml#L284)和仿真覆盖 `M/ros/sentry_sim_runtime/real_robot.py:7–37`。硬检查用车体在时间区间内的扫掠外包络，加跟踪误差。对方用外推中心线段、可能朝向的框和实测预测误差集做 Minkowski 和。看不全目标时计入外形缺失。用包围盒快速排除，再细分重叠区间。保留[主轨迹整段净空与 MPC 插值及末点检查](../../../src/navigation/minco_planner/src/minco_core/components/trajectory_safety_checker.cpp#L201)，首版不从融合地图抹掉已跟踪目标，单列残留占据造成的等待。
- **时间。** [提交逻辑](../../../src/navigation/minco_planner/src/minco_core/minco_planner.cpp#L1340)会重写起始戳，现有 100 ms 门限只限制计算完成后的等待。工作线程按预计开始时刻规划，提交时按真正用于发布的同一时间戳、最新可信快照、底盘状态重新检查。新轨迹失败时独立复核旧轨迹，禁止沿用旧结论。动态检查只授权能在观察范围内停住的一段，并设到期时间，余段随新观测滚动复核。
- **执行。** [MPC 平移跟踪](../../../src/navigation/minco_controller/src/minco_mpc_controller.cpp#L613)按空间最近点推进，原地转向、终端模式和延迟补偿另有处理。控制器回传轨迹 ID、实际参考索引、戳及最终输出。按可达的进度区间检查，含减速、打滑和停在末点的时间。进度含糊时扩大区间，无法覆盖则制动。每次复核还要覆盖“等到下一次安全检查才制动”的轨迹，计入调度抖动和执行延迟，不能只看当前点。
- **最后一道检查。** 由 `nav_executor` 共享只读的执行许可，绑定任务代次、轨迹 ID、速度界和有效期限。[控制器发布前](../../../src/navigation/minco_controller/src/minco_mpc_controller.cpp#L834)核对隧道策略处理后的实际命令。撤销、许可超时、指令超出已检查范围都输出零速，含[脱困动作](../../../src/navigation/minco_planner/src/minco_core/minco_planner.cpp#L2488)。许可读取不得等待规划锁。遵守 [ADR-0002](../../adr/0002-controller-owns-tunnel-command-policy.md) 的单一 `/cmd_vel_mpc` 发布者、隧道准备减速与 [ADR-0004](../../adr/0004-point-lio-owns-chassis-output/README.md) 的底盘状态来源。

**启用条件。** 在 `shadow` 回放中按距离、遮挡程度及运动方向统计首次有效检测延迟，分别计算 0.25、0.5、1.0、1.5 s 后的轮廓预测误差。用独立样本验证误差包络和可见范围。将预测期限、观测超时、可用减速度下界和总延迟上界与配置一起存档。没有覆盖相应速度档的标定数据，或预测已过期且缺少新观测时，`guard/full` 不放行。

### 制动、等待与续行

[旧 EMER_STOP 分支已停用](../../../src/navigation/minco_planner/src/minco_core/minco_fsm.cpp#L283)。即使重新启用，[备用轨迹](../../../src/navigation/minco_planner/src/minco_core/minco_utils.cpp#L180)也带 `BLOCK_COMMAND`，[控制器](../../../src/navigation/minco_controller/src/minco_mpc_controller.cpp#L412)会清参考并输出零速，且[生成步长 0.1 s](../../../src/navigation/minco_planner/src/minco_core/minco_planner.cpp#L2286)与[按规划频率计算](../../../src/navigation/minco_controller/src/minco_mpc_controller.cpp#L608)的[跟踪步长 0.05 s](../../../src/navigation/minco_controller/include/minco_controller/mpc_types.hpp#L43)不同。首版沿用空 `BLOCK_COMMAND` 撤销参考，控制器持续输出零速，用实测刹停包络判断何时触发。若实测滑行不稳定，冻结该速度档，另立有明确时基和失效回退的受控制动参考。

| 触发条件 | 状态与动作 |
|---|---|
| 预计将冲突，当前仍有可停空间 | 留在 `FOLLOW_TRAJ`，提前触发异步重规划，合并重复请求，避开[现有 1 s 定时刷新](../../../src/navigation/minco_planner/src/minco_core/minco_fsm.cpp#L153)造成的等待。 |
| 再执行一周期将失去安全停车余量、执行许可失效或安全检查超时 | 转 `BRAKING`，立刻撤销一次，保持任务和当前航点，持续请求零速，异步准备新轨迹。[每次撤销都会增加规划版本](../../../src/navigation/minco_planner/src/minco_core/minco_planner.cpp#L2357)，等待期间重复清空会打断恢复。 |
| 连续收到未过期的 `/chassis/odom`，实测平移速度持续低于阈值 | 转 `HOLDING`。仿真初值取 ≤0.05 m/s 持续 0.20 s，检查独立样本与时间跨度。有旋转时按旋转扫掠轮廓检查。[缺失里程计回退的零值](../../../src/navigation/minco_planner/src/minco_core/minco_planner.cpp#L2457)不能确认停稳。 |
| `HOLDING` 中通道恢复 | 连续观测确认计划通道可用，且从实测状态生成的新轨迹通过最新复核并提交，才回 `FOLLOW_TRAJ`。持续阻塞先请求一次全局绕路，仍无解则按有限次数和总等待上限报 `FAILED`。算力超时独立记录，禁止向动态障碍推离。 |
| `BRAKING` 中已有安全新轨迹 | 首版仍走停稳路径。后续单独开关验证视频的直接续行分支，要求新轨迹起点与实测位置速度连续、许可有效、切换期间的指令及制动余量合格。 |
| 取消、换目标或定位失信 | 任务取消和[定位暂停](../../../src/navigation/navi2_bringup/src/nav_executor_node.cpp#L441)优先。保留执行器对任务的所有权。定位恢复仍经[默认 0.40 s 可信期](../../../src/navigation/navi2_bringup/src/nav_executor_node.cpp#L143)，另验当前会话的地图、观测和有效底盘状态，再提交原航点。 |

`guard/full` 下还需覆盖[执行器查询位姿失败提前返回和航点推进](../../../src/navigation/navi2_bringup/src/nav_executor_node.cpp#L992)。拒绝执行时主动请求控制器发零速，禁止以缺失速度的默认值完成任务。制动停稳与[位置到达](../../../GLOSSARY.md)分别判断。实车另验下位机在上位机无新指令时的停止行为。

## P1 · 从会停到会绕

先按时刻直接查询每个目标的风险，保留原有 SMAC 全局路线和二维距离场。目标速度确定时，椭圆长轴沿速度方向，横轴随横向误差增长，低速或方向不稳定时用各向同性。软权重在有效预测末端平滑衰减，硬检查独立生效。RViz 可分别画当前框、未来框、风险切片、首次冲突点和停车范围。若对照显示按需查询耗时偏高，再评估缓存时间切片。

**轨迹选择。** 正面对称会车时，仅在中心线上优化可能得不到侧向梯度。以原轨迹、可行左偏、可行右偏和延时通过为候选，先剔除穿墙、越崖、违反隧道对齐或不可刹停的方案，再比较通行时间、风险、控制变化和换侧代价。安全且收益接近时保留上次绕行侧。狭窄入口优先在洞外等待。所有候选共享同一规划预算。

**梯度验算。** 在[现有梯形积分](../../../src/navigation/minco_planner/src/traj_opt/minco_optimizer.cpp#L381)保留积分长度和位置导数，另加目标运动、椭圆轴长和权重造成的显式时间导数。令 `f` 为动态被积函数，`w_j` 为归一化求积权重。第 k 段给本段时长增加 `T_k Σ_j w_j u_j ∂f/∂t`，给每个更早时长增加 `T_k Σ_j w_j ∂f/∂t`。用反向累加实现，再走[已有 MINCO 反传](../../../src/navigation/minco_planner/src/traj_opt/minco_optimizer.cpp#L184)。

本次做了独立的两段数值校验。用 `T=(0.6,0.8)`，`k=0,1`，`p=(0.6k+uT_k,0)`，`t=Σ_{l<k} T_l+uT_k`，`μ=(0.98,0.9t−0.82)`，`Q=diag((0.45+0.04t)⁻²,(0.32+0.08t)⁻²)`。每段 16 个梯形区间，代价取上文单目标三次惩罚，权重 1。中心差分步长 10⁻⁶，得到 `J=0.288417225`，时长梯度 `(−0.28939078,−0.00086359)`，最大绝对误差 `5.85×10⁻¹¹`。第一项全部来自第二段整体延后，漏掉前序项会算成零。此例仅校验固定系数的偏导，接入后仍需对完整优化变量进行差分测试，覆盖坐标旋转和多目标场景。

## P1 · 地形与定位专项

- **地形。** 当前[配置](../../../src/navigation/navi2_bringup/params/sentry1.yaml#L218)有 4.5 cm 崖边阈值和 1.5 s 占据保持。`passable_as_free` 使[可通行坡面和隧道的投影代价取零](../../../src/perception/rog_map/src/rog_map/projection_layer.cpp#L1055)，规划另有[坡面航向处理](../../../src/navigation/minco_planner/src/minco_core/minco_planner.cpp#L1793)。回放固定 TF 和固定掩码两组，逐柱记录原始分类、最终掩码、保持截止、净空与入口拒绝。先测坡面的侧滑和刹停，再决定分坡度限速或路线软代价。保留崖边、低梁和侧壁的硬约束。
- **定位。** [已有三次复验](../mujoco-path-planning/README.perception-recovery.md#L75)中两次到达、一次超时，超时那次有 71 次全局搜索和 17 次左上目标拒绝。证据不足以归因于单个模块。仅在 `M/ros/config/point_lio_sim.yaml:96` 开启注入，[实车开关](../../../src/perception/Point-LIO/config/mid360.yaml#L95)保持关闭。记录注入、失信、零速指令、实测停稳、首次 `NORMAL`、连续可信、新快照、重新运动、完成原目标的时间，报告恢复后 1 s 内再次失信次数和底盘参考点 XY 误差。注明 `M/ros/navigation.launch.py:90–95` 使用半场冷启动先验。

## 验收与回退

**首个闭环用例。** 在空旷直道设置垂直交叉口，先记录无障碍时自车通过交点的时刻。让一辆 1.2 m/s 的车按固定脚本在同一时刻到达交点，再各做提前、延后 2 s 的对照。冲突组限制侧向空间，要求 `guard` 在交点前停稳，通道清空后不重发目标即可到达。错时组在轮廓间隙足够时应直接通过。随后放开侧向空间，比较 `full` 与 `guard` 首次横移距预计冲突的时间、停留和总用时。

**试验隔离。** 先用 `--phase navigation` 测导航，禁用额外选路实验、替换库和借用仿真真值的入口制动，再用 `--phase full` 验证决策协同。记录实际加载库、参数、场景、种子、仿真实时率与启动方式。参见 `M/tests/navigation/route_study/README` 和 `M/ros/navigation.launch.py:132–175`。按 `M/assets/lidar/warp_worker.py:212–232` 核实车模进入激光可见分组，另验碰撞几何。真值仅给评测器，规划器只用车载观测。每次新建记录目录，独占本机 ROS 域。

| 组别 | 输入与故障 | 必查结果 |
|---|---|---|
| 基础回归 | 空场巡航、假目标、固定箱体、目标同路不同时间通过 | 地图硬约束保留，正常通过无新增误停。固定时钟及输入回放时，`off/shadow` 决策一致。 |
| 单车冲突 | 交叉口横穿、1.2 m/s 迎面、同向慢车、突然停车、窄道封堵再离开 | 首次有效观测、首次预测冲突、最晚可制动点、最小轮廓间距、等待时长、恢复原目标。永久封堵应有界退出。 |
| 四车与遮挡 | 四个同尺寸目标交叉、交错会车、贴墙消失、重现及急转 | 换 ID 次数、漏跟时长、预测误差分位数、换侧次数、目标离开后的地图残留和实际碰撞。 |
| 边界与并发 | 采样间穿越、MPC 末点停留、隧道准备减速、脱困、消息断流、计算超时、时钟回跳、撤销与提交同周期 | 过期许可或旧会话放行次数为零。不存在把失联当作清空或停稳的转换。 |
| 地形与漂移 | 4.7/5 cm 边沿、斜隧道、真低梁、坡道会车、横穿中注入上述漂移 | 崖边无越界，低梁无误放行，恢复后不沿用旧地图和旧目标速度。分别报告恢复跟踪与任务成功。 |

**建议的仿真准入值，待基线后冻结。** 调参与验收用不同的目标出发相位和种子。每个核心可通行场景，每模式先做 10 次配对试跑，再做 30 次独立留出试验。四组共用脚本、外形、起终点、超时和资源条件，轮换顺序。相同种子仍可能有调度差异，保留失败日志，按整次任务统计。

1. `guard/full` 在可避免碰撞场景中，车辆碰撞、越崖、危险旧指令均为 0。按实际几何记录最小带符号间隙及非轮体接触。在试验前用首次可见时的真实位置、速度和制动包络划分压力样本，单列已无法避开的情况，保留其失败数。仿真零碰撞不能外推为实车安全保证。
2. 在每个可通行场景，`guard` 与 `full` 各自完成原目标至少 29/30 次，超时计失败。`full` 对 `guard` 到达率不降。在预先指定的可绕行组中，从下发到完成的耗时中位数降低至少 10%，失败按超时上限计入，另列 P95 和停车时长。无稳定收益则保留 `guard`。
3. 按[现有 50 ms 双定时器](../../../src/navigation/minco_planner/src/minco_core/minco_planner.cpp#L689)和[配置预算](../../../src/navigation/navi2_bringup/params/sentry1.yaml#L91)分别检查 FSM 与安全回调 P99 ≤5 ms，异步规划预算 500 ms，另报超时率和实际提交间隔。按[100 Hz 控制](../../../src/navigation/navi2_bringup/params/sentry1.yaml#L14)检查控制周期内计算 P99 ≤10 ms。记录建图、跟踪、定位、规划、复核、控制各自 P50/P95/P99，另报点云到决策、首次可见到制动的端到端尾延迟和最大值。任何一次超出已标定延迟上限都要验证降级路径。

**实施后的验证顺序。** 在根目录用既有输出目录执行，无需启动实车。先跑改动包，再做全工作区测试，最后执行上述场景。场景脚本与四档开关属于待实现内容。

```bash
source /opt/ros/jazzy/setup.bash
./build.bash
source install/setup.bash
colcon test --packages-select dbscan_cluster rog_map minco_planner minco_controller navi2 icp_relocalization --event-handlers console_cohesion+
colcon test-result --verbose
colcon test --event-handlers console_cohesion+
colcon test-result --verbose
```

**回退。** 观察到误放行、旧数据复用或制动超界时，先停机保留证据。在静止状态下重启，`full` 的优化回归可退到已验收的 `guard`，跟踪或保护异常退到 `shadow/off` 仅做离线排查。首版保持实车默认关闭，实车启用前单独复测视野、制动、延迟、车体标定和下位机失联保护。
