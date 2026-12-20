# 路径规划优化评估与 MuJoCo 回放

## 2026-12-18 实施与复验

导航工作树 `develop` 基于 `0c29c4d8545f`，MuJoCo 工作树基于 `f10bfa0461c1`，均含未提交改动。最终导航安装库 SHA-256 前缀为 `7cd31dc4f653`，配套实验库为 `a0b91c567e8a`。

本轮按**原始目标是否成功、耗时、实际里程、停滞与恢复**评估。非轮体接触保留为诊断字段，只有影响通行或任务结果时才专项分析。硬禁行、静态膨胀、实时距离阈值及控制器的时间约束继续生效。

### 导航工程已经生效的变化

- **地图和换图**　恢复与现有 PGM 匹配的 [2026 地图元数据](../../../src/navigation/navi2_bringup/maps/2026/output.yaml)，分辨率 0.05 m，原点 (−5.940, −3.790)。[启动入口](../../../src/navigation/navi2_bringup/launch/navigation_launch.py) 同步两个地图消费者。新图解析失败时保留旧任务，切换成功后撤销旧任务、在途结果、路径与旧投影，保留实时观测。见 [执行器测试](../../../src/navigation/navi2_bringup/test/test_nav_executor.cpp)。
- **搜索和局部引导**　修正同尺寸重载的搜索缓存，统一 ROGMap 格心、插值及边缘。一次搜索固定实时地图快照与变换，窗口外沿用先验图。精确目标、真实首尾连接、对角邻格和局部稀疏化均做通行检查，受阻捷径拆开保留转折。见 [路径回归](../../../src/navigation/minco_planner/test/test_path_geometry.cpp) 和 [格心回归](../../../src/perception/rog_map/test/test_field_centres.cpp)。
- **轨迹和恢复**　[轨迹检查](../../../src/navigation/minco_planner/src/minco_core/components/trajectory_safety_checker.cpp) 覆盖 MINCO 曲线和控制器根据 50 ms 采样重构的三次曲线，包括短末段与末点保持。提交前重验，过期或不安全的旧参考撤销。0.5 s 脱困参考也要通过整段检查。若途中出现障碍，立即停发并撤销，下一次 50 ms 状态机调度即可申请全局搜索，保留脱困冷却和每目标的有限尝试次数。见 [净空](../../../src/navigation/minco_planner/test/test_reference_clearance.cpp) 和 [恢复回归](../../../src/navigation/minco_planner/test/test_planning_budget.cpp)。
- **仿真衔接**　首次等待位姿改用 5 s 单调时钟，避免首条仿真时钟跳过等待窗口。接触记录器兼容两种帧编号。MuJoCo 的 `tests/navigation/route_study/build.bash` 复用原生格心和路线模型，旧版源码沿用补丁。实验库仍包含专用的搜索时间戳，整套实验还开启出洞绕行复查与入口制动。

### 单独比较选路代价

[SMAC](../../../src/navigation/minco_planner/src/smac_search/smac_planner_2d_simple.cpp) 新增启动参数 `planner.smac_2d.route_model`。原配置未指定时仍用 `legacy`。选择 `smooth` 时按 `1 + 2u² + 18u⁸` 预计算可通行栅格的代价表，`u = cost / 252`。相邻软代价 128、129 在双通道测试里不再引发绕路，253、254 和禁用未知区时的 255 仍然禁行。选择 `time` 时按 `cruise_mps` 换算步长与启发式，再按 `passages` 中的轴、中线、横向下界、上界、正向秒数、反向秒数计入过线开销。仅用于选路。方向增量未在实车标定，未写入实车参数。详见 [模型测试](../../../src/navigation/minco_planner/test/test_route_cost.cpp)。

用同一导航安装库和 RMUC 2026 先验图测试。目标固定 (21.049, 9.819)，起点 (4.6, 7.3) 的 x、y 各取 −0.05、0、+0.05 m 偏移，衰减系数 6，膨胀外半径 0.8 m，禁未知，精确到目标格。下表为 0.341 m 静态内半径的格心折线，未叠加实时观测。

| 模型 | 9 个起点的通道 | 中心起点长度 / m | 9 个起点范围 / m |
|---|---|---:|---:|
| legacy | 左下 → 右上 | 34.445 | 34.324–34.495 |
| smooth | 左上 → 右上 | 22.859 | 22.759–22.929 |
| time | 左上 → 右上 | 22.859 | 22.759–22.929 |

本任务中静态路径缩短的收益来自连续评分，未观察到附加时间项进一步缩短路线。另测 0.321 m 内半径时各模型分别保持了原先的通道选择。离线探针和 54 条记录在下述 `iYtpGZ` 批次的 `static_routes.cpp`、`static_routes.csv`。通道编号 1 至 4 按 MuJoCo 的 `timing.yaml` 顺序排列。

### RMUC 2026 长程闭环

起点 (4.6, 7.3, 0.143, 0.04)，目标 (21.049, 9.819)，启动后 49 仿真秒截止。实走里程和终误差来自底盘真值，计时从发出原目标到原目标成功。子任务交接时的取消不算失败。搜索数统计全局搜索输入，包含失败尝试。种子仅控制 rotor，定位、调度和首条可用观测仍有波动。

每行对应 MuJoCo 的 `output/planner-verification-<批次>/<运行名>/route-report.json`。完整记录的 `audit-result.json` 均为 `unchanged=true`。基础组使用原代价和常规隧道协调，实验组使用 `tunnel-time-v1` 整套策略。

| 批次 | 运行名 | 种子 | 原目标 | 成功耗时 / s | 里程 / m | 终误差 / m | 搜索数 |
|---|---|---:|---|---:|---:|---:|---:|
| 65uDWy | baseline | 1 | 失败 | — | 12.892 | 14.360 | 21 |
| 65uDWy | experiment | 1 | 超时 | — | 39.145 | 1.327 | 43 |
| YiJQrF | baseline | 1 | 成功 | 31.603 | 34.017 | 0.051 | 5 |
| YiJQrF | experiment | 1 | 成功 | 25.373 | 23.216 | 0.087 | 9 |
| JPpf0n | baseline | 2 | 成功 | 30.998 | 34.387 | 0.037 | 7 |
| nfXaLc | experiment | 2 | 首帧位姿超时 | — | 0.006 | 16.654 | 0 |
| SM3OVR | experiment | 2 | 失败 | — | 18.515 | 15.524 | 114 |
| iYtpGZ | legacy-1 | 1 | 成功 | 27.455 | 34.039 | 0.023 | 5 |
| iYtpGZ | smooth-1 | 1 | 成功 | 34.542 | 23.724 | 0.049 | 36 |
| iYtpGZ | legacy-2 | 2 | 成功 | 31.714 | 34.213 | 0.025 | 10 |
| iYtpGZ | smooth-2 | 2 | 失败 | — | 18.024 | 15.214 | 101 |
| iYtpGZ | experiment | 2 | 成功 | 35.108 | 24.100 | 0.069 | 62 |
| 3q16Y2 | baseline-1 | 1 | 超时 | — | 32.357 | 2.565 | 34 |
| 3q16Y2 | baseline-2 | 2 | 超时 | — | 32.350 | 2.355 | 53 |
| 3q16Y2 | baseline-3 | 3 | 成功 | 33.043 | 34.371 | 0.023 | 5 |
| 3q16Y2 | experiment-1 | 1 | 成功 | 31.066 | 22.820 | 0.050 | 62 |
| 3q16Y2 | experiment-2 | 2 | 成功 | 27.757 | 22.877 | 0.041 | 32 |
| 3q16Y2 | experiment-3 | 3 | 成功 | 29.399 | 22.612 | 0.046 | 42 |

- `65uDWy` 是脱困检查和精确端点修正前的中间版。`YiJQrF`、`JPpf0n`、`nfXaLc` 使用修正后的导航库 `f7c83b204e93`。`nfXaLc/baseline` 人工中断，未产生完整结果，补跑保存在 `JPpf0n`。首帧修复后 `SM3OVR` 进入了规划流程，仍有 83 次搜尽可达区域，最后约 11 秒停留在 (5.58, 8.56) m 附近，未通过任何隧道。这次失败没有非轮体接触。
- `iYtpGZ` 加入原生代价模型和脱困受阻后重搜，导航库 `b9194f6acb72`，整套实验库 `0d9b586fe249`。原生对照用同一库、开启相同的搜索拒绝记录，按 legacy-2、smooth-2、smooth-1、legacy-1 交错执行。原代价两次均成功。连续评分种子 1 少走 10.315 m，却多耗时 7.087 s。种子 2 在左上入口目标格被拒 47 次，此后改走其他入口，新的路线又需要先通过左上入口，旧的不可用标记一直有效，最终未找到入口。整套实验在同种子也出现 30 次目标格拒绝，最终成功。**目前保留原代价为默认值**。
- 最后一批补上了全局轨迹提交成功后清零连续失败次数，并在仿真实验组增加有条件的入口重试。某方向入口接近失败后，只有前往另一入口的新规划明确经过该方向、子任务已确认取消、车辆在洞外且过洞控制未接管时，才允许再申请一次。每个原目标共享一次机会，通道依赖形成环路时不重新开放。原目标和过洞条件保持不变。对应 MuJoCo 的 `tests/navigation/route_study/recheck.patch` 和 `test_recheck.py`。

**最终复验**　`3q16Y2` 依次运行实验 2、基础 2、基础 1、实验 1、基础 3、实验 3。基础组三次都经左下和右上通道，1 次到达。实验组三次都经左上和右上通道，全部到达，耗时中位数 29.399 s，里程中位数 22.820 m，终误差为 0.041–0.050 m。仅种子 3 两组都完成，实验组少走 11.759 m（34.2%），少用 3.644 s（11.0%），全局搜索从 5 次增至 42 次。超时样本没有成功耗时，不用于计算节时比例。六次均未触发入口重试或出洞绕行复查，入口重试分支由自动化回归覆盖。不能把整套策略的差异归因于该分支。

**仍有停滞**　按种子 1、2、3 排列，基础组前两次出左下通道后最长停留约 8.1、3.4 s，全程分别记录 7、5 次定位 `SUSPECT` 提示。到截止时两车均已出右上通道，距原目标还差 2.565、2.355 m。实验组前两次在接近左上入口时停留约 5.8、3.8 s，第三次最长停留在起点，约 6.5 s。三次均有同一入口格 (245, 268) 不可通行的记录，分别为 38、18、18 次，记录的静态代价均为 131。后续应优先核对定位恢复和斜坡接近入口期间的实时投影、变换与距离场，不降低禁行阈值。

本批目录 `output/planner-verification-3q16Y2/` 下的 `results.csv` 是逐次结果，`plot_routes.py` 从底盘真值重绘 `routes.png`。紫环标注最长停留，按约 0.1 s 采样，计算连续落在该段首点 0.10 m 半径内的时长。该指标包括出发等待和原地转向，不能单独判定卡死。

### 验证范围

- 导航根目录使用 `build/` 和 `install/`，按顺序构建 `minco_planner` 与 `navi2`。工作区 `colcon test` 完成 20 包，34 组 CTest 通过，其中 `rog_map`、`minco_planner`、`navi2` 合计通过 111 个 GTest。历史报告与禁用的性能基准未计入本轮通过数。
- MuJoCo 私有实验库 8 组 CTest 通过，复查脚本 16 项通过，导航检测器 88 项中跳过 2 项，其余通过。12 个启动变体和 Slalom 的 35,200 格、13/21 个途经点及错位反例通过。短程记录 `output/rog-map-follow-1797445992488528604` 到达 (9.90, 4.35)，280 个移动样本、102 个匹配帧，局部地图中心跟随误差 P95 为 0.162 m，峰值 0.202 m。该值描述地图中心跟随，不能用作车辆路径跟踪误差。
- 导航默认碰撞距离 0.20 m、仿真 0.321 m，保留原有未知区策略。检查覆盖平面净空，未认证完整三维车体扫掠。控制器按最近点取参考，当前保守复查整条已发布轨迹，后方地图变化也可能造成撤销。未运行实车。单个任务和少量种子不足以推断成功率或耗时 P95。

---

## 修复前调研记录

下文保留 2026-12-17 的代码、旧行号和当时的建议，用于追溯复现条件。当前行为与验收口径以上文为准。

2026-12-17 · ROS 2 Jazzy · 导航工作树 `develop`，HEAD `0c29c4d8545f` · MuJoCo 工作树 HEAD `583c4f688653`。两边都含未提交改动。本文核对当前文件、安装库和本机历史记录，另做了离线实验。没有启动实车或新一轮仿真闭环。

**建议保留 SMAC 2D、MINCO 和 MPC。第一轮先修地图加载、全局路径末段和轨迹净空。要减少长距离绕行，最值得跟踪的是狭窄通道在搜索时为何被实时投影截断。** 下表按建议的实施顺序排列。

| 优先级 | 直接影响 | 已有证据 | 验收条件 |
|---|---|---|---|
| P0 地图一致性 | 默认入口配置失败，换图可能用到旧状态 | 安装目录下的默认地图元数据无法解析。同尺寸空图重载后首次搜索失败 | 两个地图消费者加载同一版本，重载前后重复搜索一致 |
| P0 全局路径几何 | 可返回跨墙的末段，或从两障碍夹角穿过 | 5 cm 栅格上构造出跨墙的 35 cm 末段 | 目标、末段、对角边、稀疏化后的连接边逐段通过检查 |
| P0 主轨迹整段净空 | 距离场取样偏移，轨迹采样间隙可漏检 | 格心测试导航库通过 0/6、仿真实验库 6/6。格心修正后仍可复现采样间漏检 | 两库都通过格心用例，规划曲线和 MPC 参考都拒绝间隙反例 |
| P1 绕行与重规划 | 同一目标实走约 22.6 m 或 43.4 m | 5 cm 回放中，先验单独连通 175/175 帧，融合后 83/175 帧 | 在无新增接触、无漏检真封堵的前提下，长绕行比例、原目标耗时 P95 下降 |
| P2 弯道与多途经点 | 路线评分与实际通过时间可能不一致 | 代价 128→129 时静态步长倍率从 1.516 跳至 3.683。当前逐个提交途经点 | 用 Slalom 和双向通道分别比较跟踪偏差、无谓停车、换路次数和耗时 |

**出处记法**　`B/` 为 [navi2_bringup](../../../src/navigation/navi2_bringup/)，`P/` 为 [minco_planner/src](../../../src/navigation/minco_planner/src/)，`C/` 为 [minco_controller](../../../src/navigation/minco_controller/)，`G/` 为 [rog_map](../../../src/perception/rog_map/)。`M/` 为用户提供的 MuJoCo 仓库，`R/` 为 `M/tests/navigation/route_study/`，`L/` 为 `M/output/navigation-1797440772480049119/`。`M/output/` 下是本机实验存档。下文给出每项结论的源码位置、输入和实测范围。

## 当前执行链路和对照组

[启动文件](../../../src/navigation/navi2_bringup/launch/navigation_launch.py#L32) 直接启动 `nav_executor`。它在进程内装配先验地图、规划器和控制器。`createPlan()` 提交目标，后台线程执行搜索与优化，控制回调核验并发布 `/opt_path`，MPC 发布 `/cmd_vel_mpc`。底盘状态取 `/chassis/odom`，ROGMap 按 `/aft_mapped_to_init` 和 `/cloud_registered_full` 构建局部地图。沿用 [ADR 0004](../../adr/0004-point-lio-owns-chassis-output/README.md) 的底盘参考点定义。

- **全局路径**　默认 `PRIORMAP` 在 `map` 下搜索。SMAC 使用静态膨胀栅格，在局部窗口内还查询 `camera_init` 下的融合距离场。`allow_unknown=false` 针对静态图，局部未知区另有规则。
- **局部轨迹**　从全局路径取最近点和约 6 m 的前向弧长，按局部地图边界裁切、稀疏化，再做 MINCO 优化。已按剩余路径弧长计算局部终点制动速度。接近全局目标 0.30 m 时可直接生成终点短轨迹。最终成功由执行器检查，默认 XY、航向、平移速度、角速度容差分别为 0.10 m、0.10 rad、0.10 m/s、0.10 rad/s。评测应使用原始任务的成功状态，单看 XY 会把超时算成到达。
- **重规划**　FSM 和净空复查各用 50 ms 墙钟定时器。正常跟踪时每超过 1 s 触发一次局部刷新，过期、不安全或有在途计算时另行处理。新目标及部分局部失败触发全局搜索。`opt_freq: 20` 不能据此解释成每秒求解 20 次。

依据见 `B/src/nav_executor_node.cpp:175-198,238-242,774-799,1022-1041`、[sentry1.yaml](../../../src/navigation/navi2_bringup/params/sentry1.yaml#L90) 第 10–76、90–145、294–303 行、`P/minco_core/minco_planner.cpp:536-576,650-681,805-828,1153-1160,1323-1345,1493-1521,1619-1659`、`P/minco_core/minco_fsm.cpp:44-55,115-128,144-192`、`P/minco_core/components/planner_mode_context.cpp:54-64`、`C/include/minco_controller/goal_checker.hpp:52-76`、`C/src/minco_mpc_controller.cpp:250,848-863`。[术语表](../../../GLOSSARY.md) 中的“位置到达”与本版最终成功条件有差异。

### MuJoCo 实际加载了什么

[仿真入口](../../../start_sim.sh#L100) 转交 `M/run.bash`。不传场景时为 `template`。显式选择 `rmuc-2026` 且阶段为 `full` 时，当前 `experiment.enabled=true` 会启用 `tunnel-time-v1`。启动器检查基础库哈希和动态链接结果。实查导航安装库 SHA-256 前 12 位为 `59f35eb400cf`，匹配 `M/dist/sentry/lib/rmuc-route/base.sha256`，同目录实验库为 `f8c447909eae`。`L/ros-log/nav_executor_264830_1797440793699.log:1-13` 也打印了时间代价、格心修正和搜索时间戳。

| 项目 | 导航默认配置 | MuJoCo RMUC 公共覆盖 | RMUC full 实验额外变化 |
|---|---|---|---|
| 静态膨胀的内半径参数 | 0.200 m | 0.341 m | 同公共覆盖 |
| `collision_dist` / `safe_dist` | 0.200 / 0.350 m | 0.321 / 0.471 m | 同公共覆盖 |
| 备用走廊半径 / 控制死区 | 0.250 m / 0.10 m/s | 0.321 m / 0.02 m/s | 同公共覆盖 |
| 底盘帧参数 / 时间 | `base_link_fake` / 系统时间 | `base_link` / ROS 仿真时间 | 同公共覆盖 |
| 全局搜索与交接 | 分段代价，基础库 | 关闭实验时沿用基础库 | 连续代价、按方向计时、格心修正、搜索时间戳、绕行复查、特定入口制动 |

仿真给出外接半径 0.321 m 的正十六边形。`parseFootprintMinRadius` 取最短顶点距离再加 0.02 m，未计算原点到各边的最短距离。这个标量只描述静态膨胀策略。`safe_dist` 是优化偏好，`collision_dist` 用于搜索和主轨迹检查，`corridor.robot_radius` 服务于备用轨迹。建议依据实际底盘参考点统一轮廓来源，分开标注几何尺寸、硬净空和偏好余量。直接复制仿真半径到实车缺少标定依据。

依据见 `M/native/app/launch.cpp:177,222,248-255`、`M/config/launch.yaml:9-10`、`M/ros/sentry_integration/run.py:135-157`、`M/scripts/build-rmuc-route.bash:11-20`、`R/build.bash:17-25`、`M/ros/navigation.launch.py:132-184`、`M/ros/sentry_sim_runtime/real_robot.py:12-41`、`L/navigation.yaml:20,63,73,91,345-367`、`B/src/nav_executor_node.cpp:27-54,116-125`、`B/params/sentry1.yaml:10-30,46-53,284-303`、`P/minco_core/minco_planner.cpp:376-383,542-567,600-604,1585-1586,2248-2263`、`P/traj_opt/minco_optimizer.cpp:317-338`。

## P0　先让输入与每一段路径可信

### 1. 统一地图加载与换图

[默认入口](../../../start.bash#L114) 引用的 `B/maps/2026/output.yaml` 以 `P5`、`341 497` 图像头开头。直接对安装目录软链接调用 `StaticPriorCostmap::loadFromYaml`，得到 `yaml-cpp: error at line 5, column 386361: unknown escape character`。这条默认入口会在执行器配置阶段失败。MuJoCo 自行生成 `map.yaml` 并同时写入两处参数，因而绕过了问题。

- 启动参数 `map:=` 只覆盖 `prior_map.yaml_filename`。ROGMap 另读 `planner.rog_map.projection.prior_map.yaml_path`。运行时 `handleLoadMap` 更新静态地图，未在该流程中重载 ROGMap 的先验。建议启动时统一解析、核对图像哈希、原点、分辨率和阈值。换图时两处同时换版，旧路径和未提交结果一并失效。任一侧加载失败就保留上一份一致状态。
- 配套的 `B/maps/2026/rmuc2026.yaml` 与 `M/assets/worlds/rmuc-2026/map.yaml` 可加载，均为 583×300、0.05 m/格。按源码的三态阈值逐像素比对，138 格在导航备选图中为占据，在仿真图中为空闲，位于地图第 149–151 行（从 0 起）。未据此替换默认地图，实际场地和原点需要对应的测绘元数据。

依据见 `B/launch/navigation2.launch.py:99-107`、`B/launch/navigation_launch.py:32-42`、`B/params/sentry1.yaml:25-30,201-207`、`B/src/nav_executor_node.cpp:180-195,348-370,388-405`、`P/minco_core/static_prior_costmap.cpp:235-266,286-321`、`P/minco_core/minco_planner.cpp:142-153,196-224,709-716`、`G/include/rog_map_ros/rog_map_ros2.hpp:854-855`、`M/ros/navigation.launch.py:68-73,160,184`。

**同尺寸重载还有独立的缓存问题。** 对 32×24 空图，分辨率 0.05 m，起终格 (2,10)→(22,10)，容差 0.30 m，用同一个 `SmacPlanner2DSimple` 连搜三次都成功。第一次后换成同尺寸新空图，结果变为成功、失败、成功，第二次仅扩展一个节点。单独重设 `setESDFQuery(nullptr)` 或 `setCollisionDistance(0.2)` 也复现。三个 setter 将 `planning_id_` 重置为 0，但尺寸不变时 `visited_` 和 `closed_` 保留旧代次。建议保持代次单调递增，或重置时清空所有关联标记，覆盖同尺寸换图、相同格数不同宽高及计数回绕测试。该现象需要重设接口，不能解释每次普通重规划失败。见 [SMAC 实现](../../../src/navigation/minco_planner/src/smac_search/smac_planner_2d_simple.cpp#L43) 第 43–74、124–143、301–308、422–428、464–487 行。

### 2. 检查搜索边、末段和稀疏化结果

在上述空图上分别放置障碍，直接调用导航安装库的 `SmacPlanner2DSimple::createPath` 和 `GlobalPathSearcher::makePlan`。固定 `allow_unknown=false`，上限 1,000,000 次迭代，使用单元格中心，未接动态查询，障碍直接写成代价 254。下表观察到的是全局引导路径，后续局部优化与复查仍可能拒绝。

| 单独修改 | 离线复现结果 | 建议的回归断言 |
|---|---|---|
| 目标格 (22,10) 占据 | 搜索在 (16,10) 停止，封装层返回成功且末点是占据格 | 保留合法候选与请求目标的区别，精确目标不可达时明确返回原因 |
| 整列 x=19 占据，目标格空闲 | 封装层把末边变为 (15,10)→(22,10)，长 0.35 m，穿过整墙 | 精确接回目标前检查完整连接边，无法连通时禁止拼接 |
| y<10 封 x=13，其余行封 x=12 | 返回 (12,9)→(13,10)，两个正交邻格均被封堵 | 检查对角边相邻格及连续扫掠，覆盖两侧封堵、单侧贴角和合法窄弯 |

原因可以直接定位。SMAC 允许在容差圆内终止，扩展时只检查相邻落点。封装层无条件覆写最后一个点。起点被占时会在最多 50 格的方环内选择第一个静态可通格。建议同时限定起点投影的物理距离和可连接性，记录原始与投影后的起点。`PRIORMAP` 稀疏化的连线检查只使用静态查询，失败分支仍可能补入末点。建议让搜索、起终点连接和稀疏化共用一套边检查，局部窗口内叠加实时占据证据。

出处见 `P/smac_search/smac_planner_2d_simple.cpp:327-377,435-482`、[global_path_searcher.cpp](../../../src/navigation/minco_planner/src/minco_core/components/global_path_searcher.cpp#L768) 第 14–58、582–590、647–690、768–779 行、`P/minco_core/components/planner_mode_context.cpp:54-60`、`P/minco_core/components/local_path_processor.cpp:11-33,225-234`、`P/minco_core/minco_utils.cpp:456-498`。

### 3. 分两步修复距离查询和整段净空

**第一步，统一格心坐标。** ROGMap 将首格中心减半格作为原点。`mapToWorld(i)` 返回 `origin + (i+0.5)×resolution`，但两条插值路径把该位置当作数组坐标 `i+0.5`。5 cm 地图上每轴的采样位置偏移 2.5 cm，距离误差随邻域变化，末行和末列的格心还会被判越界。建议合并两条路径的坐标换算，先检查地图外边界，再减半格并处理边缘梯度。保留真正出图时的失败状态。

本次把 `R/test_field_centres.cpp` 编译一次，用 `ldd` 核实后分别链接两份已安装库。基础库通过 **0/6**，实验库通过 **6/6**。二次插值下，基础库将应为 0.350 m 的中心读成 0.3375 m，将应为 0.300 m 的旁格读成 0.325 m，后者跨过仿真 0.321 m 判定线。可单独迁回 `R/center.patch` 的格心处理与测试。依据见 `G/src/rog_map/rog_map.cpp:464`、[query_adapter.cpp](../../../src/perception/rog_map/src/rog_map/query_adapter.cpp#L310) 第 200–210、301–335 行、`G/src/rog_map/field_layer.cpp:71-114,216-229`、`R/center.patch:7-33,42-81`、`R/test_field_centres.cpp:9-81`。

**第二步，验证采样点之间的扫掠。** 当前检查器按 0.05 s 取点并补终点。3 m/s 时相邻点相距 0.15 m，跨三个 5 cm 栅格。以下反例用了已修格心的实验库、二次插值、0.321 m 阈值。`DynamicLayer` 和 `QueryAdapter` 共用 41×41 网格，原点 (−1.025,−1.025) m，分辨率 0.05 m，只将 (20,20) 置为障碍，无额外膨胀。用 `Trajectory` 构造单段匀速直线 `x(t) = −0.375 + 3t`、`y(t) = 0.317`，时长 0.25 s。

| 时刻 | 0.100 s | 0.125 s | 0.150 s |
|---|---:|---:|---:|
| 查询距离 | 0.325795 m | **0.317000 m** | 0.325703 m |
| `checkPoint` | 通过 | **拒绝** | 通过 |
| `checkTrajectory` 是否访问 | 是 | 否 | 是 |

`checkTrajectory` 返回通过。用解析点距 `hypot(x,y)` 替换距离场，两库仍复现。这个反例验证了检查器的覆盖缺口，未验证求解器会生成该轨迹，也不能据此推断历史接触的原因。见 [trajectory_safety_checker.cpp](../../../src/navigation/minco_planner/src/minco_core/components/trajectory_safety_checker.cpp#L69) 第 35–83 行和 `P/minco_core/minco_planner.cpp:565-567,2065-2134,2158-2199`。

建议沿用[主轨迹整段净空方案](../minco-clearance/README.md)。先用保守包围盒排除远离障碍的区间，在近障区按多项式分段递归细分，用实际轮廓及区间内的平移、旋转界检查扫掠。二次插值的距离值未经保守性证明，不能直接充当区间下界。普通轨迹与终点短轨迹共用检查。MPC 从 P/V/A/J 以三次式重构位置，最后一个片段还可能短于固定采样周期。建议传递真实分段时长并共用求值器，或把控制器重构曲线也纳入验证。单独缩短固定采样周期仍需处理采样间隙。

依据见 `P/minco_core/minco_planner.cpp:1417-1445,1780-1790`、`P/minco_core/minco_utils.cpp:107-145`、`C/src/minco_mpc_controller.cpp:607-665,675-725`、[连续参考研究](../minco-clearance/continuous-reference/README.md)。

## P1　长距离绕行发生在哪一层

### 同一目标，静态偏好和行进中的改道都能改变路线

本次用导航安装库在 `M/assets/worlds/rmuc-2026/map.yaml` 上单独跑静态 SMAC，起点 (4.6,7.3)，目标 (21.049,9.819)，单位 m。调用 `loadFromYaml` 时膨胀外半径 0.80 m，`worldToMap` 转点，`createPath` 容差 0.30 m，禁止未知，未接局部距离场。长度是回溯格心折线到搜索终格的弧长。通道按 `M/config/experiment.yaml:9-16` 的中线与横向范围分类。此实验只隔离参数敏感性。

| 静态半径 | 衰减系数 | 依次经过 | 静态折线长度 |
|---:|---:|---|---:|
| 0.200 m | 6.0 | 左上 → 右上 | 22.093 m |
| 0.321 m | 6.0 | 左下 → 右上 | 33.903 m |
| 0.341 m | 6.0 | 左下 → 右上 | 34.145 m |
| 0.341 m | 10.0 | 左上 → 右上 | 22.317 m |

静态图按 `round(252 × exp(−k × (d−r)))` 生成软代价。令 `u=cost/252`，当前 SMAC 使用 `1+2u²` 或 `1+20u³`，分界在 128。因此相邻代价 128、129 的倍率分别是 1.516、3.683。仿真实验提供连续函数 `1+2u²+18u⁸`，并可在跨过通道中线时加入方向相关时间。当前巡航估值 1.5 m/s，四个通道增量 0.4–1.0 s，反向暂按对称估计。这种分值适合排序，不能直接当作到达时间。见 `P/minco_core/static_prior_costmap.cpp:398-415,461-498`、`P/smac_search/smac_planner_2d_simple.cpp:32-37,250-267,473-482`、`src/navigation/minco_planner/include/smac_search/constants.hpp:101`、`R/continuous.patch:31-41`、`R/time.patch:24-34,102-108,120-130`、`M/config/experiment.yaml:4-16`。

再看同一原始目标的历史闭环。下表按种子 1、2、3 列出仿真耗时，计时从发送原目标到成功。实际里程来自底盘真值，包含局部轨迹、通道接管和重规划。各组均有三条成功记录，样本量不足以估计可靠性。

| 仿真公共参数下的对照 | 耗时（s） | 实走里程（m） | 侧壁事件合计 |
|---|---|---|---:|
| 原代价，k=6 | 27.603 / 32.384 / 30.224 | 34.231 / 34.166 / 34.179 | 0 |
| 原代价，k=10 | 27.009 / 30.263 / 30.311 | 34.037 / 34.263 / 33.988 | 0 |
| 连续代价加时间模型，k=6 | 33.452 / 20.578 / 36.700 | 43.300 / 22.616 / 43.377 | 2 |
| 时间模型加搜索时间戳和绕行复查，k=6 | 19.940 / 28.436 / 21.512 | 22.631 / 23.125 / 22.608 | 0 |

静态 k=10 的短路优势未在上述闭环样本中重现。时间模型的三次运行都先走左上，随后种子 1、3 改走右下，种子 2 经右上。记录到的距离场拒绝格在 1、3 中已足以截断右上口，在 2 中未观察到截断。另一次全套实验的四条记录分别是规划放弃、仿真位姿不可用、成功但有一次侧壁事件、超时。**先定位通道何时失去连通，再比较代价函数。** 保留全部失败记录，零侧壁事件也要核对其他非轮体接触。

来源为 `M/output/route-study/results.csv:2-4,9-16`、`M/output/route-study/connectivity.txt:5-10`、`M/output/route-recheck/results.csv:5-7`、`M/output/tunnel-profile-results.csv:2-5`、`R/measure.py:23-106`、`R/diagnose.py:29-56`。存档 `M/output/tunnel-profile-warm/simulation.csv.run.txt:6-13` 与近期 `L/simulation.csv.run.txt:6-11` 的控制实现标识不同，以上数字仅作历史对照。

### 275 帧同场景回放

本次按 `R/observe.py:31-84`、`R/replay.py:29-80` 和 `R/diagnose.py:12-33`，取驶离左上通道后首次交接搜索前 0.5 s 至后 2 s 的完整观测。保留全局先验可通格及各帧 TF，重建右上口的二次插值距离场，以 0.321 m 判定八邻接连通性。原采样和格心采样的逐帧通断与 `M/output/portal/replay.csv:2-276` 一致。再对同一批帧分离距离场的输入，得到下表。

| 局部栅格 | 观测段 / 帧 | 原采样，融合 | 格心，融合 | 格心，仅投影先验 | 格心，仅实时投影 | 格心，先验加实时障碍类 |
|---|---:|---:|---:|---:|---:|---:|
| 5 cm | 7 / 175 | 83 | 83 | 175 | 83 | 83 |
| 4 cm | 4 / 100 | 38 | 44 | 100 | 44 | 52 |

表内数字为连通帧数。5 cm 组每帧有 12–33 个候选格跨过阈值，但没有一帧的连通性因格心修正而改变。92 个断开帧中，仅把实时投影里地形编码为 `OBSTACLE` 的占据格加回先验，就能复现全部 92 帧断开。4 cm 组格心修正带来的 6 帧变化全部来自 `fine-1`。相邻帧相关，不能把 275 帧当成 275 次独立任务，也不能从这两组推断 4 cm 更优。

这里的实时层是 `layer_->mask()`，可以包含观测到的固定墙体。它不等价于运动物体，也没有证据把断开全部归为误检。应在搜索所用的同一快照中追踪导致截断的具体栅格、柱状高度、地形判据、观测时间、保持状态和 TF，再对照 MuJoCo 碰撞网格判定是实际封堵、定位偏移还是投影误差。上述分层仅用于离线归因，运行时仍应保留障碍约束。

数据定义见 `G/include/rog_map_ros/rog_map_ros2.hpp:437-451,475-501,729-735`、`G/src/rog_map/rog_map.cpp:753-777,820-856`、`G/src/rog_map/projection_layer.cpp:982-1016`、`M/assets/worlds/rmuc-2026/rmuc_2026.xml:5-8`。可视化采样与规划器内部快照并非严格同步，不能用某一帧直接判定当时的规划决策。

### 优先把搜索、提交、撤销串起来

1. **固定一次计算所用的地图和变换。** 当前 SMAC 复制静态栅格，动态查询按格缓存。`QueryAdapter` 的坐标换算、取值、距离查询各取当时的快照，坐标与梯度变换分别查最新 TF。建议给一次搜索、一次优化各绑定不可变快照和同一变换及其逆。提交前核验底盘状态年龄和扫掠区变化，相关变化才重验。保留全局窗口外依靠先验搜索的能力，将窗口内 TF 失败、场未就绪与正常出图区分开。当前 SMAC 在查询失败时跳过该格的距离拒绝和附加代价，而主轨迹检查会拒绝查询失败。见 `P/smac_search/smac_planner_2d_simple.cpp:172-235,315-339`、`P/minco_core/components/map_query_adapters.cpp:125-168,206-221`、`G/src/rog_map/query_adapter.cpp:104-131,184-209,242-250,291-343`。
2. **分开记录新候选和在执行轨迹。** 当前 `pollPlanResult` 检查任务版本、启用状态和计算结束到提交的 100 ms，成功时重打时间戳。新候选返回 `UNSAFE` 也会清掉共享的安全标志。建议分别保存候选拒绝原因与旧轨迹剩余段验证结果。仅当旧段仍有有效净空证据且未过期时允许续用。对局部未知、过期观测单列“证据不足”，先统计对通过率的影响。当前未知格可为 255，检查器只显式拒绝 253、254，正距离本身无法证明已观测空闲。见 `P/minco_core/minco_planner.cpp:1278-1345,2179-2201,2293-2317`、`P/minco_core/minco_fsm.cpp:160-192`、`P/minco_core/components/trajectory_safety_checker.cpp:43-67`、`B/params/sentry1.yaml:201-211`、[地图证据研究](../minco-clearance/map-evidence/README.md)。
3. **给改道决策独立的路线消息。** 在 `L/ros-log/nav_executor_264830_1797440793699.log:27-33`，驶离右下通道后同一目标约 1.05 s 墙钟内触发六次搜索，前五次起点格发生投影，最后任务成功。仅凭该日志无法判定前五次重搜原因。记录原始任务 ID、子目标 ID、搜索序号、原始及投影起点、地图版次、拒绝原因、候选里程与实际提交的轨迹 ID。现有 `/astar_path_vis` 定时重发时会换时间戳，实验补丁保留了搜索时间，时间戳仍不能代替任务关联。见 `L/ros-log/python3_264827_1797440793913.log:9-13`、`P/minco_core/visualizer.cpp:235-255`、`R/search_stamp.patch:7-30,43-53`。
4. **有界复查高代价绕行。** 在上一条路线不可行时立即撤销不安全段。若车辆能在已验证的区域等待，短路刚断开且替代路线显著变长，可比较“等待上限加短路预计用时”和“立即绕行预计用时”。仅在有新观测时复查，持续封堵或预算耗尽则绕行或报告不可达。两条路线都可行时设置切换收益门槛，防止来回换路。`R/recheck.patch:7-8,68-113,122-123` 的四次暂停和绕行阈值可作对照，需独立验证，不宜直接固化为导航默认值。

## P2　用真实通过时间调整规划

- **按方向和地形估计时间。** 默认 `passable_as_free=true` 使可通过格写成 0。全局 SMAC 读取静态代价和融合距离，单改 `slope_cost`、`tunnel_cost` 不会直接改变这条链路的评分。建议用通过方向、进入速度、坡度、转弯和等待耗时标定通道增量，避免对同一段重复计入平路时间。先保留硬约束，再比较原代价、连续代价、增加时间项和增加复查各自的收益。见 `B/params/sentry1.yaml:218-244`、`G/src/rog_map/projection_layer.cpp:995-1010`、`P/smac_search/smac_planner_2d_simple.cpp:469-483`。
- **让局部速度提前考虑下一弯和已验证距离。** 现有速度分配已按稀疏折线转角和加速度传播限速，末段缺少下一个点时会用全局上限，剩余弧长制动主要面向全局目标。建议在局部终点后额外读取一段全局曲率，并按已验证可停车距离裁剪速度。以 3 m/s、2 m/s² 匀减速为例，理想停车需 2.25 m，还要加实际响应延迟和误差余量。用弯中偏差、轮滑和实测制动距离校准。当前速度和加速度是软惩罚，验证器每 0.05 s 按 1.5 倍上限拦截严重违约。见 `P/minco_core/minco_utils.cpp:501-531`、`P/minco_core/minco_planner.cpp:1619-1659,1837-1888,2069-2107`、`P/traj_opt/minco_optimizer.cpp:340-358`。
- **途经点连续通过。** `NavigateThroughPoses` 在进入 0.50 m 范围后才提交下一点。建议提前预览后一至两段路线，用单调弧长跟踪进度，在回头弯限制投影搜索范围。保留 `FollowWaypoints` 逐点到达与最终停车语义。现有 `buildSeedFromHandoff` 有近邻回程歧义检查，可借用其测试。主流程实际调用 `buildSeed`。见 `B/params/sentry1.yaml:14-16`、`B/src/nav_executor_node.cpp:989-1029`、`P/minco_core/minco_planner.cpp:1509-1511`、`P/minco_core/components/local_path_processor.cpp:135-178,248-261`、`src/navigation/minco_planner/test/test_planning_budget.cpp:492-637`。

## 验证次序与成功标准

| 阶段 | 固定条件与变量 | 要看什么 |
|---|---|---|
| 离线回归 | 上述换图、墙后目标、对角夹缝、格心与采样间隙。增加滑窗、TF 跳变、未知区、永久封堵 | 地图一致，非法连接和间隙反例全部拒绝。合法窄弯保留通路，超时不得提交未经验证的轨迹 |
| 普通路段 | `navigation` 阶段，Slalom 13/21 点、直道、回头弯、临时与永久障碍。每次只改一个因素 | 原目标成功率、跟踪偏差 P95、最小扫掠净空、非必要停车、轨迹撤销原因、各阶段耗时 P95/P99 |
| 全流程 | 固定同版底盘实现、场景、地图、有效轮廓、初始位姿、仿真倍率。用相同种子重复、交错 A/B，两方向和邻近目标都测 | 先列拒绝、启动失败、规划失败、超时、非轮体接触和穿透深度，再比较成功任务耗时分布、里程、换路和等待。样本少时列出逐次值 |

`full` 阶段的协调器读取仿真真值及可视化路径，通过阶段会接管速度，此时适配器忽略 MPC。实验的入口制动只用于特定方向，使用真值差分。建议分段统计接管耗时，并用正常里程计再验证可迁移性。物理步长 1 ms，当前仿真每 20 步最多接收一次最新导航速度，控制器墙钟周期约 10 ms，MPC 预测步长 50 ms。首步差分仍按预测步长约束，建议独立记录执行间隔和时延。分开统计解算墙钟、仿真任务时间与命令生效时间，避免误判规划收益。

依据见 `M/ros/navigation.launch.py:161-176,196-205,266-274,300-310`、`M/ros/sentry_sim_runtime/tunnel_navigation.py:90-109,281-321`、`M/ros/sentry_sim_runtime/cmd_vel_adapter.py:34-49,87-104`、`R/entry.patch:40-62`、`M/native/full/session.cpp:162-170,254-260`、`L/simulation.csv.run.txt:6-11`、`B/src/nav_executor_node.cpp:238-242`、`C/src/mpc_solver.cpp:186-216`、`C/src/minco_mpc_controller.cpp:997-1001`、`R/measure.py:53-106`。

### 性能优化的依据

本次对 `L/mpc.csv` 的 5,309 对相邻记录做差，排除 7 对单调时钟间隔大于 100 ms 的记录后，单调时钟间隔 P5/P50/P95 为 9.93/10.00/10.07 ms，ROS 仿真时间为 7/10/14 ms。测量点在控制器调用内，不能用来代替底盘实际接收时间。见 `C/src/minco_mpc_controller.cpp:798-804`。

现有 `test_planning_budget` 的合成微基准各计 100 次，本机单次运行的全局 SMAC、局部 MINCO 耗时 P99 分别为 0.050 ms、0.558 ms。测试使用构造栅格和测试查询，未覆盖实时 TF、地图更新、完整场景及线程调度。当前规划预算 500 ms，控制回调和净空复查各 5 ms，按单调时钟计算。建议先记录请求排队、动态查询、求解、复查、提交各阶段的 P95/P99 及超时率，再决定是否做增量搜索。尤其要把新净空验证的耗时单列。见 `src/navigation/minco_planner/test/test_planning_budget.cpp:1690-1753,1821-1866`、`B/params/sentry1.yaml:91-97,115-121`、`src/navigation/minco_planner/include/minco_core/planning_deadline.hpp:20-40`、`P/minco_core/minco_planner.cpp:650-680,1369-1373,2179-2195`。

## 离线复核

在导航根目录对已有构建执行了以下检查，`M` 指向 MuJoCo 工程根目录。静态先验 2 项、规划 59 项、ROGMap 地形 9 项均通过。Slalom 检查覆盖 35,200 格、出生点、13/21 个途经点及偏移一格的反例，验证范围限于地图和路点。上文另测的格心、跨墙、缓存及采样间隙反例不计入这 70 项。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=OFF ROS_DOMAIN_ID=168
unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
build/minco_planner/test_static_prior_costmap
build/minco_planner/test_planning_budget
build/rog_map/test_rog_map_v2_terrain
python3 -B "$M/tests/navigation/slalom.py" install/navi2/share/navi2/maps/slalom
```

本次另用 `build/minco_planner/CMakeFiles/test_static_prior_costmap.dir/` 中的 `flags.make` 和 `link.txt` 编译临时 C++ 探针，输入参数已在各节列出。使用 `R/test_field_centres.cpp` 比较距离场时，分别把 `install/minco_planner/lib` 和 `M/dist/sentry/lib/rmuc-route` 放在该测试进程的库搜索路径首位。只比较两边接口相同的距离场和检查器，SMAC 类布局在实验补丁中有变化，搜索探针仅链接匹配头文件的导航库。临时文件已清理。

<details>
<summary>复算右上通道分层回放（需保留本机原始存档）</summary>

在 MuJoCo 根目录执行。只读使用已有回放记录的帧时间，重新计算表中每列，逐帧断言前两种采样与存档一致。每行依次输出分辨率、帧数和表中五种连通帧数。

```bash
python3 -B - <<'PY'
from collections import defaultdict
from pathlib import Path
import csv
import re
import sys

import numpy as np
from scipy.ndimage import distance_transform_edt as edt
from scipy.spatial.transform import Rotation

sys.path.insert(0, "tests/navigation/route_study")
from replay import PORTAL, connected, quadratic, static_free

root = Path("output/portal")
with (root / "replay.csv").open(encoding="utf-8-sig") as stream:
    rows = list(csv.DictReader(stream))
totals = defaultdict(lambda: np.zeros(6, dtype=int))
for run in sorted({r["run"] for r in rows}):
    folder = root / run
    after = (folder / "console.log").read_text().partition("Cleared tunnel home_left;")[2]
    t0 = int(re.search(r"Route handoff .*?search_ns=(\d+)", after)[1])
    expected = {float(r["relative_s"]): (int(r["old_open"]), int(r["new_open"]))
                for r in rows if r["run"] == run}
    free = static_free(folder)
    y, x = np.nonzero(free[PORTAL])
    y += PORTAL[0].start
    x += PORTAL[1].start
    xyz = np.column_stack(((x + .5) * .05, (y + .5) * .05, np.zeros_like(x)))
    with np.load(folder.with_suffix(".npz")) as frames:
        for t in sorted({int(k.split("_")[0]) for k in frames.files}):
            dt = round((t - t0) * 1e-9, 4)
            if dt not in expected:
                continue
            tf, info, st, dy, terrain = (frames[f"{t}_{key}"] for key in
                ("tf", "info", "layer_value_static", "layer_value_dynamic", "layer_terrain"))
            res = round(info[2], 6)
            xy = Rotation.from_quat(tf[3:]).inv().apply(xyz - tf[:3])[:, :2]
            pixels = (xy - info[:2]) / res
            st, dy = st == 100, dy == 100

            def is_open(occupied, offset=.5):
                field = res * (edt(~occupied) - edt(occupied))
                candidate = free.copy()
                candidate[y, x] = quadratic(field, *(pixels - offset).T) >= .321
                return int(connected(candidate))

            old, new = is_open(st | dy, 0), is_open(st | dy)
            assert expected.pop(dt) == (old, new)
            totals[res] += [1, old, new, is_open(st), is_open(dy),
                            is_open(st | (dy & (terrain == 100)))]
    assert not expected
for res in sorted(totals):
    print(res, totals[res])
PY
```

本次输出为 `0.04 [100 38 44 100 44 52]` 和 `0.05 [175 83 83 175 83 83]`。

</details>
