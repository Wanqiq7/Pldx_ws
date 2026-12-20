# MuJoCo 导航感知复查

2026-12-18。读取两棵含未提交改动的工作树，导航 HEAD 为 `0c29c4d8545f`，MuJoCo HEAD 为 `f10bfa0461c1`。下文 `M` 指 `/home/wanqiq/Mujoco`，`V` 指 `M/output/planner-verification-3q16Y2`，`R` 指 `M/tests/navigation/route_study`。使用源码、原始日志、配置、轨迹和已有栅格档案。未重新编译或启动仿真。任务耗时用原始目标的仿真时间，定位后端日志的墙钟差单独标注。车体真值对齐在实体底盘参考点，避开把雷达转动当成底盘转动。见 [导航术语](../../../GLOSSARY.md)、[ADR-0003](../../adr/0003-physical-chassis-state-for-yaw-mounted-lidar.md)、[ADR-0004](../../adr/0004-point-lio-owns-chassis-output/README.md) 及 `M/GLOSSARY.md`、`M/docs/adr/0012-simulation-time-and-reset.md`、`0015-navigation-source-and-config.md`。

## 实时障碍物投影

**已证实。** `V/experiment-{1,2,3}/console.log` 对目标格 (245, 268) 打印了 38、18、18 次 `goal cell is not traversable, cost=131`。以 `experiment-1:179–183` 为例，精确请求是 (12.250, 13.410) m，随后打印的静态格心是 (12.275, 13.425) m，静态诊断的 5×5 邻域 25 格可通行。三个运行最终都完成原始目标。实验 2 全程既无进入 `SUSPECT` 的跟踪日志，也无在线重置，说明端点拒绝可以独立于这些定位事件出现。该点位于 `home_left` 西入口，右上洞口的旧回放属于另一空间区域。出处为上述控制台日志及 `V/results.csv:5–7`、`V/experiment-2/world.yaml:1–10`。

**当前机制。** 主流程要求精确终点。有局部快照时，SMAC 在扩展前对精确请求坐标调用零长度 `edgeFree`，经 `PlanningQuery::edgeClear` 检查融合值是否为 253/254，以及该点插值下界是否高于净空线。仿真参数为 0.321 m。窗口外继续使用先验。静态诊断只读取静态层，现有 `blocked indices` 则在扩展之后打印格心距离缓存，无法解释这条提前返回，也不会标注是融合值拒绝、距离拒绝还是字段无效。见 [端点与诊断](../../../src/navigation/minco_planner/src/minco_core/components/global_path_searcher.cpp#L618)、[SMAC 早退](../../../src/navigation/minco_planner/src/smac_search/smac_planner_2d_simple.cpp#L333)、[格心追踪](../../../src/navigation/minco_planner/src/smac_search/smac_planner_2d_simple.cpp#L540)、[局部场边检查](../../../src/navigation/minco_planner/src/minco_core/components/map_query_adapters.cpp#L88)、[净空下界](../../../src/perception/rog_map/src/rog_map/field_bounds.cpp#L61) 及 `V/experiment-1/navigation.yaml:73`。

**待验证。** 新一轮先记录首次失败检查实际使用的请求坐标、转换后的局部坐标、融合值、净空和检查分支，并关联 `epoch`、输入点云戳、搜索序号及 `snapshot/projection/mask/field_sequence`。对导致拒绝的邻近种子标注实时、先验或两者重叠，再检查实时柱的原始地形、最终掩码及保持时间。归档只证明融合约束拒绝了该点，具体种子和占据成因尚无同一快照的记录。用 `experiment-2` 保持无重置的对照条件，再比较必拒真障碍、首个可通快照前后的拒绝次数、清除后拒绝持续时间以及原始目标状态。现有记录入口 `R/observe.py:31–84` 能按输入戳保存静态、实时、地形以及 TF，搜索内仍需补事件关联和原始柱数据。快照已有的字段见 [快照发布](../../../src/perception/rog_map/src/rog_map/rog_map.cpp#L1039) 和 [柱记录](../../../src/perception/rog_map/include/rog_map/projection_layer.hpp#L53)。

## 定位恢复

**已证实。** 基础 1 的首次故障经历三次 NIS 冲突、进入 `SUSPECT` 并制动、重定位候选对应 1.106 m 修正量、进入 `LOST`、0.50 s 制动等待、前端进入 epoch 1，ROGMap 同时清理本地地图及先验变换，后端以 3 帧重定位。基础 1/2 分别有 7/5 次进入 `SUSPECT`、3/4 次在线重置。基础 2 在 epoch 3 内两次报告 `NORMAL`，随后各约 39/44 ms 墙钟又因里程计速度发散进入 `LOST`，两次均未实际恢复导航。同期有 ROGMap 里程计低于虚拟地面的日志，代码此时仍可滑动窗口，但会跳过当次射线更新。见 `V/baseline-1/console.log:90–105`、`V/baseline-2/console.log:253–293` 及 [射线更新门限](../../../src/perception/rog_map/src/rog_map/prob_map.cpp#L535)。

按 `M/tests/navigation/tunnel_localization.py:92–128` 从 `V/baseline-2/localization.json`、`obs.json`、`gicp-results.csv`、`simulation.csv` 复算。每行取 TF 戳前 6 ms 的最近底盘真值，TF 采样年龄不超过 0.10 s。epoch 4 在线重置边界为仿真 25.342 s。

| TF 仿真时间 / s | Epoch | 底盘 XY 误差 / m | 车体倾角 / ° |
|---:|---:|---:|---:|
| 23.975 | 3 | 5.599 | 2.30 |
| 24.480 | 3 | 0.130 | 1.49 |
| 25.182 | 3 | 1.686 | 1.56 |
| 25.990 | 4 | 0.043 | 1.56 |

**当前机制。** `SUSPECT` 确认候选若带来超过 0.80 m 或 10° 的里程计修正，或 10 s 内已有至少两次 `SUSPECT` 恢复，会升级为 `LOST` 并申请重置。重置协调器还有 2.5 s 单调时钟间隔，制动等待用 ROS 时钟，ROS 时间尚未开始时回退单调时钟。基础 2 epoch 3 请求附近与间隔限制相符，但归档没有逐次记录 `begin()` 被拒原因。成功匹配能重新锚定并报告 `NORMAL`，后续坏里程计仍可再次触发发散。导航连续可信 0.40 s 后才按当前航点重新提交，需要可用底盘位姿。源码见 [恢复与重新锚定](../../../src/perception/icp_relocalization/src/gicp_ros_interface.cpp#L1195)、[重置事务](../../../src/perception/icp_relocalization/src/gicp_ros_interface.cpp#L1471)、[冷却条件](../../../src/perception/icp_relocalization/src/localization_state_machine.cpp#L315)、[恢复当前航点](../../../src/navigation/navi2_bringup/src/nav_executor_node.cpp#L951) 及 `V/baseline-2/gicp.yaml:99–103`。

**待验证。** 将首次 `NORMAL` 与持续恢复分开记录。采集 `SUSPECT/LOST` 至制动、事务申请/受理/新 epoch、首个可信 TF 与有效距离场、恢复航点、实际重新行驶，以及恢复后 1 s 内再次失效的次数。对候选质量同时记录 RMSE、重叠率、可观秩、NIS/物理上限、重置是否因冷却或事务在途被拒、底盘真值误差和前端速度。恢复后应核对首次新轨迹是否引用新 epoch 地图，以及持续异常的前端是否比再次全局重定位更早被识别。合成入口为 [定位状态机和重置协调器](../../../src/perception/icp_relocalization/test/test_localization_v2.cpp#L200)。闭环对齐入口为 `M/tests/navigation/tunnel_localization_collect.py:18–48` 和 `tunnel_localization.py:23–84,92–183`，可复用采集与对齐函数。全程多洞记录应按原目标和通道分别归因。

**本轮改动前的源码缺口。** `resetForFrontendEpoch` 重建投影层和距离层、清空融合缓冲并使先验 TF 无效，但未从共享查询撤销上一份快照。新快照发布前，读者仍可能取得旧版地图。归档中已观测到清图和导航制动，缺少证明旧快照被用于恢复任务的关联记录。回归应先生成有效场，触发 epoch 切换后在新点云到达前立即断言旧场不可用，再确认新会话的第一份有效场可获取。见变更前 [会话清理](../../../src/perception/rog_map/src/rog_map/rog_map.cpp#L327)、[快照发布](../../../src/perception/rog_map/src/rog_map/rog_map.cpp#L1039) 和 [规划快照取得](../../../src/navigation/minco_planner/src/minco_core/components/map_query_adapters.cpp#L33)。

## 斜坡区距离场稳定性

**变更前记录。** 从 `M/output/portal/replay.csv:2–276` 独立汇总，右上洞口旧采样/格心采样的连通数为 5 cm 下 83/83（175 帧），4 cm 下 38/44（100 帧）。以该目录原始 NPZ 及 `R/replay.py:16–80`、`R/diagnose.py:13–34` 重算 `both-1` 和 `fine-1` 各 25 帧，按同一 0.321 m 阈值和同一 TF 重建 EDT。下表为连通帧数，末列只在离线分析中把实时障碍类叠回先验。

| 存档 | 原采样融合 | 格心融合 | 仅先验 | 仅实时 | 先验加实时 `OBSTACLE` |
|---|---:|---:|---:|---:|---:|
| `both-1`，5 cm | 7 | 7 | 25 | 7 | 7 |
| `fine-1`，4 cm | 1 | 7 | 25 | 7 | 7 |

两条样本中，格心校正后的剩余断开可以用实时障碍类复现。旧帧的 `OBSTACLE` 表示最终显示地形，无法区分真实侧壁、坡面被判成障碍或历史占据的保持。重放裁剪到固定洞口矩形做八邻接连通，未运行当前 SMAC 的精确端点和连续边检查。帧间相关，不能根据表中连通比选择分辨率。出处为 `M/output/portal/{both-1,fine-1}.npz`、`R/replay.py:29–80` 和 [地形发布编码](../../../src/perception/rog_map/include/rog_map_ros/rog_map_ros2.hpp#L475)。

**当前机制。** 坡面由地面柱邻域拟合。坡度超过 28° 或平面残差超过 0.035 m 可进入障碍类，柱内或邻域落差还可能触发崖边。合格坡面为 `PASSABLE`，该仿真将值写 0。原始分类退出占据后，最终掩码仍可继续保持 1.5 s。同一个障碍种子一旦进入实时或先验掩码，就会进入融合掩码的 EDT，二次插值及连续净空判断会把变化传到附近路径。有效 EDT 在掩码或几何变化时重建，`field_stamp` 保持不变可能只是掩码不变，要同时看观测与掩码版次。见 [分类规则](../../../src/perception/rog_map/src/rog_map/projection_layer.cpp#L775)、[占据保持](../../../src/perception/rog_map/src/rog_map/projection_layer.cpp#L1085)、[融合和重建](../../../src/perception/rog_map/src/rog_map/rog_map.cpp#L753) 及 `V/experiment-1/navigation.yaml:182–185,238–262`。

**待验证。** 优先用同一批观测分别固定掩码扫描 TF、固定 TF 回放掩码，再对比请求点的净空余量、截断的连续时长和触发格 `raw_type → base_type → mask`。先验重投影在地图更新时查询最新二维 TF，搜索另取最新三维 TF 后固定在该次搜索。里程计与点云也没有按消息戳匹配，点云回调使用当时最新已收到的里程计及其接收年龄。定位失去信任时，后端固定缓存的全局车体位置，仍会随当前里程计重算 `map→odom`。这三处时序都可能改变重投影，证据不足以判定它们导致了入口误拒。应记录构图 TF 与查询 TF 的时间差和投影偏移、点云与里程计采样时间差、地图窗口几何，以及坡面高度统计、平面残差、占据保持截止。见 [ROS 层先验 TF](../../../src/perception/rog_map/include/rog_map_ros/rog_map_ros2.hpp#L80)、[点云配姿](../../../src/perception/rog_map/include/rog_map_ros/rog_map_ros2.hpp#L270)、[搜索 TF 固定](../../../src/navigation/minco_planner/src/minco_core/components/map_query_adapters.cpp#L55) 及 [定位冻结投影](../../../src/perception/icp_relocalization/src/localization_state_machine.cpp#L269)。

**本轮改动前的源码缺口。** 概率层执行移窗即调用 `markAllDirtyColumns`，它清空逐列记录并置全刷标志，同帧新命中的脏列也会因该标志被跳过。投影层在普通 XY 移窗时屏蔽这个全刷标志，若 Z 窗口不变且新边带未超过全刷比例，则只处理边带及其邻域。这会遗漏同帧重叠区内远离边带的占据变化。可用“先填满旧窗口，再移动一格并投射重叠区障碍”的输入断言该障碍和距离场当帧更新，同时比较未移窗和强制全刷对照。尚未在归档中找到同帧证据把这处缺口与某条端点失败关联起来。见变更前 [移窗与射线更新](../../../src/perception/rog_map/src/rog_map/prob_map.cpp#L502)、[脏列记录](../../../src/perception/rog_map/src/rog_map/prob_map.cpp#L1993) 和 [全量或增量刷新选择](../../../src/perception/rog_map/src/rog_map/rog_map.cpp#L484)。

判读障碍时须分别标注 LiDAR 所见及底盘实际可碰撞面。归档使用 Warp，射线筛选包含组 2 的可视网格。RMUC 的物理支撑和接触来自单独的组 3 碰撞网格，按审核过的面索引移除了地面标线。右上入口的碰撞网格实测示例在 x=19.251 m、y 从 12.54 到 12.78 m 之间，支撑面从 0.082 升至 0.140 m，对应约 13.6°。同列仍包含屋顶表面，离线高度对照需要区分支撑、立面与上方遮挡。标线是否参与本批误拒仍待在命中种子处检查。见 `M/assets/lidar/warp_worker.py:207–232`、`M/assets/worlds/rmuc-2026/rmuc_2026.xml:2–8`、`M/tests/navigation/test_rmuc_mesh.py:23–86` 及 `M/output/portal/{geometry.py,heights.txt}`。

### 可复用回归与验收

| 验证环节 | 已有入口 | 新增观测与断言 |
|---|---|---|
| 投影与坡面 | [坡面与陡墙、斜隧道及低梁](../../../src/perception/rog_map/test/test_rog_map_v2_terrain.cpp#L320)，[前景分离、距离和衰减](../../../src/perception/rog_map/test/test_rog_map_v2_terrain.cpp#L484) | 对同一坡面依次施加观察角、点云时间差与占据保持。统计坡面误占面积、连续清除延迟和真障碍保留。 |
| 距离与时序 | [格心与边界](../../../src/perception/rog_map/test/test_field_centres.cpp#L43)，[同版可视化](../../../src/perception/rog_map/test/test_rog_map_visualization.cpp#L11)，`M/tests/navigation/rog_map_follow.py:60–102,152–157` | 固定地图与查询变换应得到相同净空。分开测滑窗、先验重投影与点云变化。以同位点净空余量、阈值翻转次数和连通断开时长衡量，保留 0.321 m。跟随探针已有的是窗口时空跟随指标。 |
| 原任务闭环 | `R/observe.py`、`R/diagnose.py`、`M/tests/navigation/tunnel_localization_collect.py`、`V/{baseline-2,experiment-2}` 原始档案 | 同一入口和方向分别覆盖正常坡面及实体障碍，固定运行版本与覆盖配置。报告原目标成功/失败/超时、原目标仿真耗时、实际里程，以及首次拒绝、重置和恢复后再次失效的时间序列。 |
## 本轮最终实施与验证（2026-12-18）

本轮实际修改已完成。导航源、构建和 Git 状态没有被 MuJoCo 运行过程写入。每次运行都生成 `audit-result.json`，`unchanged=true`。最终自动恢复增加了拟合后位置半径检查，避免候选关键帧在局部恢复时收敛到场地另一侧。手动全局重定位不提供可信位置时仍不受该范围限制。

工作区验证结果如下。

| 范围 | 结果 |
|---|---|
| `rog_map` CTest | 3/3 通过 |
| `icp_relocalization` CTest | 2/2 通过 |
| `minco_planner` CTest | 7/7 通过 |
| 工作区 `colcon test` | 242 项，0 失败，1 项既有禁用 |
| MuJoCo 实验库自测 | 8/8 组通过 |
| 定位事务和恢复合成测试 | 16/16 通过 |

最终版本库的校验值记录在 MuJoCo 输出目录的 `versions-after.txt` 和 `perception-versions.txt`。实车没有启动，未做真实传感器时序和碰撞验证。

最终同条件复验使用三个新种子，输入与 `before-*` 相同，输出分别为 `check-1`、`check-2`、`check-3`。结果为两次到达和一次超时。

| 记录 | 状态 | 耗时 s | 里程 m | 终误差 m | 通道 | 最长停留 s | 全局搜索 | 左上目标拒绝 | 可疑 / 重置 | 定位峰值 m |
|---|---|---:|---:|---:|---|---:|---:|---:|---:|---:|
| `check-1` | 到达 | 30.169 | 32.755 | 0.081 | 左上 → 右上 | 1.7 | 12 | 0 | 0 / 0 | 0.227 |
| `check-2` | 到达 | 26.243 | 23.151 | 0.061 | 左上 → 右上 | 2.6 | 17 | 7 | 1 / 1 | 0.833 |
| `check-3` | 超时 | — | 32.967 | 10.766 | 左上 | 4.8 | 71 | 17 | 1 / 1 | 1.136 |

`check-2` 的左上入口拒绝主要是实时障碍，包含保持中的崖边或障碍来源。规划器日志记录了固定快照序号、投影版次、掩码版次、字段版次、净空、栅格代价和地形来源。`check-3` 在左上通道后未能完成下一段任务，说明实时障碍和定位抖动仍会造成路线层面的退化。当前数据不足以宣称样本统计改善，安全阈值没有降低。

最终输出目录包括 `results.csv`、`endpoints.csv`、`resets.csv`、`recovery.csv`、`portal.csv`、`upper.csv`、`table.txt` 及每轮的 `route-report.json`。这些文件只用于本次仿真复核。非轮体接触仍作为诊断项保存，没有把短时擦碰自动判作任务失败。

未指示的工程决策是保留原实车选路参数和 0.321 m 硬净空，同时让普通 XY 滑窗继续使用增量重算，只有几何变化、旧脏索引或超比例脏列才全量刷新。这样避免每帧平移都付出全图开销，并由回归测试约束增量结果和全量结果一致。
