# Point-LIO 内置实体底盘状态输出迁移计划

日期：2026-12-03。状态：实现与软件验证完成；记录见第 11 节。

本方案按当前工作区梳理，HEAD 为 `176dac01`，工作区还包含已有未提交修改。
实施比较基线为 `176dac01`，并已单独保存实施前工作区快照，保留其他工作的修改与暂存状态。本文件记录设计
与验收要求；实施工单、讨论和状态仍以 `Wanqiq7/Pldx_ws` 的 GitHub Issues 为准。

对应决策：[ADR-0004](../../adr/0004-point-lio-owns-chassis-output/README.md)。

用户实施补充要求：不新建独立实现文件，沿原来的 TF 链路接入，并使用
`build.bash` 编译。以下目录、配置和验证入口已据此修订。

## 1. 目标与边界

将 `src/navigation/chassis_state` 的生产状态转换功能迁入
`src/perception/Point-LIO`，由现有 `LaserMappingNode` 输出实体底盘状态与 TF。

最终结果：

- Point-LIO 继续生成原始 IMU 状态，并在进程内交给底盘输出模块。
- 底盘输出模块订阅 `/sentry/yaw_joint_state`，保留同期插值和三维解析恢复。
- 公开话题、frame、单位及下游状态语义保持一致。
- 仿真关节反馈适配器归入 `sentry_simulation`。
- 完成替换和验收后，删除独立的 `chassis_state` ROS 包。

本次只迁移状态输出的部署位置。滤波器、点云处理、IMU 偏置处理、雷达与
内置 IMU 外参、硬件标定值、MINCO/MPC 算法与通信仲裁策略均沿用现有实现。
不扩展升降、Pitch 等其他活动机构，不新增控制停止或降级状态机。

## 2. 当前实现与接入位置

| 职责 | 当前代码 | 迁移处理 |
| --- | --- | --- |
| 原始 IMU 里程计生成 | [laserMapping.cpp](../../../src/perception/Point-LIO/src/laserMapping.cpp)，`publish_odometry()` | 完成消息后传入内部模块 |
| 三维底盘恢复 | `chassis_state/chassis_state/kinematics.py`（`176dac01`），`recover()` | 移植为 C++/Eigen 纯计算 |
| 关节测量时间对齐 | `chassis_state/chassis_state/alignment.py`（`176dac01`） | 移植为 C++ 缓存与插值 |
| 底盘 odom、TF、差分验证输出 | `chassis_state/chassis_state/node.py`（`176dac01`） | 迁入 Point-LIO 内部 ROS 适配对象 |
| CAD 初始几何 | `chassis_state/config/cad_initial.yaml`（`176dac01`） | 迁入 Point-LIO 配置，保持数值 |
| 仿真关节反馈 | `chassis_state/chassis_state/simulation_feedback.py`（`176dac01`） | 迁入仿真包，保持反馈契约 |
| 四工况导航与通信回放 | `chassis_state/test/test_ros_replay.py`（`176dac01`） | 改用内部模块测试入口，保留真实消费者 |

接入有两个容易遗漏的细节：

1. `publish_odometry()` 在两种 IMU 模型和按扫描发布路径中均被调用。
   新模块统一挂在这个入口，复用原有传感器时间限频结果，不另写一套采样逻辑。
2. `makeStateSnapshot()` 当前为完整点云处理服务；在 `use_imu_as_input=true`
   时，其角速度来源与原始 odom 的 `angvel_avr` 不同。迁移应从已完成的原始
   odom 复制快照，避免借重构之机改变控制器收到的速度定义。

## 3. 目标目录和模块职责

```text
src/perception/Point-LIO/
├── src/
│   └── laserMapping.cpp       # 在既有文件内实现，复用 publish_odometry 与 broadcaster
├── config/
│   └── mid360.yaml            # 在既有 YAML 中加入 chassis 参数
└── test/
    ├── test_kinematics.py     # 原测试迁移，观察生产输出
    ├── test_alignment.py
    └── test_ros_replay.py

src/nav-simulation/sentry_simulation/
├── sentry_simulation/simulation_feedback.py
└── test/test_sim_feedback.py
```

- `recoverChassisState`：仅依赖 Eigen 和标准库，输入几何、IMU 状态、关节角与
  关节角速度，输出实体底盘状态；不操作 ROS、TF 或全局滤波器。
- `JointBuffer`：仅负责时间索引、角度跨圈和插值，不负责控制策略。
- `ChassisOutput`：由 `LaserMappingNode` 持有，管理关节订阅、状态队列、
  参数、消息与 TF 发布、验证差分。原始状态通过方法调用传入，不订阅自身的
  `/aft_mapped_to_init`。
- `chassis_output_probe`：只在 `BUILD_TESTING=ON` 时，从同一 `laserMapping.cpp`
  编译测试入口，为合成回放将已知 IMU 状态注入同一个生产模块；正常启动不
  包含此入口。测试文件与仿真反馈脚本均从旧包迁移。

CMake 让 `point_lio_component`、`pointlio_mapping` 和测试入口使用同一现有
源文件列表，避免两种生产入口实现不同。数学与时间对齐测试经 ROS 公开
输出验证，预期值由独立前向运动模型给出；不增加头文件、实现文件或几何
配置文件。

## 4. 数据与坐标契约

令 W=`camera_init`，B=`base_link`，Y=`lidar_yaw_mount`，I=`body`。
`body` 继续表示雷达内置 IMU。

```text
Point-LIO 的现有滤波输出
          │
          ├── 原始 Odometry ───────────────► /aft_mapped_to_init
          │
          └── 同一消息的不可变副本
                      │
/sentry/yaw_joint_state ──► 时间对齐 + 三维运动学
                      │
                      ├───────────────────► /chassis/odom
                      ├───────────────────► /chassis/pose_difference
                      └───────────────────► 物理 TF 与导航虚拟参考系
```

核心关系保持为：

```text
R_BY(q) = R_axis * Rz(direction * q + joint_zero)
T_BI(q) = T_BY(q) * T_YI
T_WB    = T_WI * inverse(T_BI(q))

omega_I_W = R_WI * omega_I_I
omega_B_W = omega_I_W - a_W * direction * q_dot
v_B_W     = v_I_W - omega_B_W × r_BO_W - omega_I_W × r_OI_W
```

输出 `/chassis/odom` 的 twist 再由 W 旋转到 B。禁止只减一个 yaw、直接把
倾斜 IMU 的 `angular.z` 当底盘角速度，或遗漏任一杆臂项。

| 接口 | frame 与时间 | 迁移要求 |
| --- | --- | --- |
| `/aft_mapped_to_init` | pose: W/I；twist: I；现有测量 stamp | 原始语义、值和发布节奏保持一致 |
| `/sentry/yaw_joint_state` | B/Y；关节测量 stamp；rad、rad/s | 保留现有消息及订阅 QoS |
| `/chassis/odom` | pose: W/B；twist: B；对应原始 odom stamp | 保留现有话题和发布 QoS |
| `/chassis/pose_difference` | W；相邻位姿时间区间中点 | 只验证，不反馈给控制器 |

原始及底盘里程计当前使用发布深度 20，关节订阅深度 200；迁移不调整可靠性
和历史策略。`ChassisOutput` 只访问已复制的消息，不从发布线程读取正在变化
的滤波器全局状态。底盘输出当前未计算协方差，本次保留该行为，不直接复制
IMU 协方差并将其标记为底盘协方差。

## 5. 时间对齐与线程设计

保留当前同步规则：关节历史 5 秒，待转换原始状态最多 2000 条；按测量时间
插入乱序关节样本，以最短跨圈角度增量插值，并插值同批关节角速度。连续
关节测量的实际角增量须小于 π，保持现有适用前提。

有精确关节样本时直接使用。插值需要前后样本间隔不超过 `chassis.max_joint_gap_ms`
（默认 20 ms）。后样本到达后丢弃跨断流的底盘状态，清空差分历史。缺少后样本时等待，早于可用
历史的状态丢弃，队列满时沿用淘汰最早待处理状态的规则。不外推，不用接收
时间替换测量时间。

线程安排：

1. LIO 估计工作线程只复制已完成原始消息，并短时间加锁入队。锁内不计算
   运动学、不发布 ROS 消息、不查询 TF，也不等待下一条关节反馈。
2. 关节订阅与输出处理使用独立的 mutually-exclusive callback group；关节
   缓存、差分历史和底盘输出顺序由该组串行维护。
3. 采用 1 ms wall timer 取出状态快照并排空可对齐输出；收到关节反馈也触发
   同组处理。timer 只调度工作，所有计算仍使用测量 stamp。这样仿真时间
   暂停时，同一时刻的反馈和输出仍可以完成。
4. 批处理在锁外进行，每次最多处理 64 条状态，避免积压恢复期间长时间占用
   executor。待处理状态总数仍受 2000 条上限约束，不因拆分队列而翻倍。
5. 实例销毁前先停止 LIO 工作线程，再停输出处理并释放 publisher，避免回调
   访问已销毁对象。不要新增无界工作队列或每个样本创建线程。

接入现有 `flg_reset` 路径；原始状态时间倒退超过当前 1 秒门槛、关节时间
倒退超过当前历史窗口时保留相应清理语义。显式 LIO reset 清空待转换状态、
关节历史和差分历史，通过有序 reset 事件/代次标识使回调不再发布旧代次状态。
这些是同步与生命周期处理，不是新增控制失效策略。

计时器和锁竞争的实际开销须在验收中测量；1 ms 是调度周期，不承诺底盘输出
一定在 1 ms 内完成，也不能消除等候后一条关节测量所需的延迟。

## 6. TF 归属与参数

启用内置底盘 TF 后的发布归属：

| Parent → child | 发布者 | 时间 |
| --- | --- | --- |
| `map → camera_init` | 实车重定位，仿真经 `pcd_map` 接入 GICP | 仿真等待收敛 |
| `camera_init → base_link` | Point-LIO 的 `ChassisOutput` | 原始 odom stamp |
| `base_link → lidar_yaw_mount` | 同上 | 同一原始 odom stamp |
| `lidar_yaw_mount → body` | 同上，静态 | 安装几何 |
| `lidar_yaw_mount → yaw_link1 → yaw_link4 → small_pitch` | Point-LIO，按 URDF 串联 | 三轴最新共同测量时间 |
| `small_pitch → vision_gimbal` | Point-LIO，静态 | 机械原点别名 |
| `base_link → base_link_fake` | 同上 | 同一原始 odom stamp |
| `body → livox_frame` | 实车单雷达 launch | 雷达—IMU 外参 |
| `body → mid360`、`body → mid360_imu` | 仿真 launch | 等效 IMU，单位变换 |

`base_link_fake` 与底盘参考点重合，其在 W 中为单位旋转；有地图校正时在 map
中仍随 `map → camera_init` 旋转。导航执行器使用 `base_link` 完成到点航向判断。

模块代码默认 `chassis.enabled=false`，便于仅运行原始 Point-LIO。设置
`chassis.enabled=true` 后启动关节订阅及底盘输出；`chassis.publish_tf` 默认
true，保留隔离比较时只输出 odom 的能力。

底盘转换参数使用 `chassis.*` 前缀，包括
`pivot_xyz`、`axis_rpy`、`joint_zero`、`joint_direction`、`mount_to_imu_xyz`、
`mount_to_imu_rpy`、各 frame、`joint_topic`、`odom_topic` 以及 `vision_joint_topic`。
小云台按 `yaw_joint1/4/5` 独立缓存，支持分轴或整组反馈。任一轴无法对齐时，
不更新小云台链，也不阻塞底盘。将 `vision_frame` 设为空字符串可关闭小云台链。
几何数值、单位和关节零位含义逐项保留。实际生产仍使用 CAD 初值，标定状态
不因迁移升级。

TF 选择在一个位置统一决定：

- `chassis.enabled && chassis.publish_tf` 时，仅发布上述物理链，不执行旧的
  `camera_init → body` 直连广播。
- 其他情况下，原始 TF 仍由现有 `publish.tf_send_en` 决定。
- 内置模块关闭时，不创建其 timer、订阅或底盘 publisher。

生产配置继续显式关闭原始 TF。旧 `fake_vel_transform` 不同时承担上述链。
切换在静止的启动配置层完成；不在运行中热切换 TF 发布者。

## 7. 配置、启动与仿真迁移

### 实车和通用启动

- 将原 CAD 几何值放入既有 `point_lio/config/mid360.yaml` 的 `chassis` 层次，
  适配节点与组件的参数加载。
- `point_lio.launch.py` 与 `livox_pointlio_intra_process.launch.py` 增加
  `chassis_enabled` 参数，加载顺序为既有 LIO 配置、显式启用参数。
  通用入口默认关闭，代码默认同样关闭。
- `single_livox_pointlio_intra_process.launch.py`、
  `mixed_livox_pointlio_intra_process.launch.py` 的本工程实车配置显式启用并
  传递 CAD 参数；允许调用者覆盖。检查 `start.bash` 的真实入口可以传递到位。
- 从 `navi2_bringup/launch/navigation2.launch.py` 删除旧节点的 include。
  导航启动继续消费 `/chassis/odom`，不再拥有底盘状态发布者。
- 更新 `mid360.yaml` 的 TF 注释、Nav2 参数注释和配置文档，不修改原有地图、
  网络地址、控制参数或速度话题。

### 仿真

当前 `simulation.launch.py` 自己创建 Point-LIO 组件，并另起旧状态节点。
切换时在同一启动文件内，把 `chassis.enabled=true` 和
`chassis_geometry(body_to_base, bool(real_profile))` 的结果加上 `chassis.`
前缀，传给既有 `LaserMappingNode` 组件，删除旧状态节点 action。

仿真继续使用等效水平 IMU 几何，不套用实车倾斜 IMU 的 CAD 参数。固定模型
与真实 CAD 模型的两条参数构造路径都要覆盖；不要只更新 `real_profile` 分支。

将 `simulation_feedback.py` 和对应测试迁到 `sentry_simulation`，按该包现有
Python 安装规则注册可执行文件。活动模型继续转发同一 `JointState` 样本的
position、velocity、stamp；锁定模型继续在每条原始 odom 的 stamp 上发布已知
零角、零转速约束。即便锁定模型通过原始话题往返一次反馈，也只等待底盘
输出，不能阻塞生成该原始话题的 LIO。

`sentry_simulation` 已有 `ros_interfaces` 依赖；迁移后移除对 `chassis_state`
的依赖，保留现有 Point-LIO 依赖。

## 8. 实施顺序与每步完成条件

以下是实现顺序，不另行维护与 GitHub 重复的工单状态。

| 阶段 | 交付内容 | 完成条件 |
| --- | --- | --- |
| 1. 核心移植 | Eigen 运动学、关节缓存、单元测试 | 与独立前向模型数值求导一致，跨圈/乱序/重置通过；生产入口未切换 |
| 2. 内部接入 | `ChassisOutput`、实例生命周期、两个构建目标接入、测试 probe | 保持默认关闭；合成四工况及原始输出契约通过；无关节输入时 LIO 继续发布 |
| 3. 启动切换 | 参数、实车启动、Nav2 include、仿真组件与反馈适配器迁移 | 所有入口只有一个底盘/关节 TF 发布者；锁定与活动模型均通过短程运行 |
| 4. 回归与清理 | 完整回放、相关包及工作区测试、删除旧包、更新文档/ADR | 新安装环境不再发现旧包，全部必需测试通过，迁移记录可复现 |

阶段 2 的比较在隔离 ROS 域执行：旧实现与新模块输出到不同话题，候选实现
关闭 TF；数值一致后才切换默认启动。阶段 3 的同一个变更应同时移除旧启动
并启用新启动，避免留下一次中间运行需要两套状态发布者的配置。

阶段 4 才删除旧 ROS 包及其 `setup.py`、launch、resource。测试中的独立前向
运动模型可保留为数学真值；不保留第二份生产恢复实现。历史验收文档中的旧
路径可作为历史证据保留，当前运行文档与工具必须改用新入口。

删除源码后还要处理旧 `build-link/chassis_state`、
`install-link/chassis_state` 的遗留索引，或在全新构建/安装目录验证；仅执行
普通增量 build 不足以证明旧包已消失。保留现有用户工作，不清空整个工作区。
仿真包属于 `src/nav-simulation` 子模块，执行时单独记录其改动及父仓库引用。

## 9. 验收计划

### 数学与时间对齐

覆盖底盘静止、关节扫转；关节锁定、底盘旋转；两者同时旋转；世界方向平移。
包含非零转轴偏移、倾斜 IMU、关节反向、安装零位和 ±π 跨圈。保留“雷达
转 30°而底盘仍为 0°”反例。

采用独立前向传感器位姿在 ±10 μs 数值求导得到速度真值；沿用当前测试的
pose 1e-9、twist 1e-8 数值容差。加测首尾不可插值、精确 stamp、乱序插入、
队列上限及 LIO/reset 生命周期。容差仅用于合成双精度测试，不代表实机噪声。

### ROS 与消费者

- 测试 probe 使用生产 `ChassisOutput`，在测量时间上注入合成原始状态与关节
  反馈；保留真实 planner、MPC 和注入传输的通信桥。
- 状态、TF、差分验证输出沿用 1e-7 的序列化后合成容差；完整 LibXR 指令
  解码后的坐标方向沿用 2e-6 容差。
- 检查发布 stamp、frame、全部 twist 分量、TF 链回乘重建原始 IMU 位姿、
  `base_link_fake` 在 W 中的单位旋转，以及各 TF 的唯一发布者。
- 分别覆盖组件与独立可执行入口；同时覆盖 `use_imu_as_input` 的两种路径和
  按扫描/按更新发布路径，确认快照来自原始消息而非不同含义的全局状态。
- 确认没有关节反馈时原始 odom、点云仍持续，底盘输出等待；反馈补齐后按
  对齐规则恢复；模拟时间回退后不再发布旧代次的底盘状态。

probe 验证输出模块；它不能替代真实 Point-LIO 的接入验证。另用录制的
LiDAR/IMU 数据或现有 Gazebo 管线验证真实 LIO 到内部模块的调用、启动参数
及 reset 路径。`point_lio` 单包测试不依赖仿真包和导航包，跨包回放脚本在相关
包构建后运行，避免形成测试依赖环。

### 运行与构建

- Gazebo 至少覆盖一个关节锁定模型和一个活动大 Yaw 模型，检查状态/TF 连续性，
  完成一段已有短程导航；不将本次重构扩展为整套场地性能调优。
- 比较同场景原始 odom 与点云发布率、处理耗时及排队情况，记录新增内部
  转换开销，不凭进程数量减少宣称性能提高。
- 不操作实车运动，不重新标定。真实安装、关节零位与时间映射的验证责任
  继续沿用现有台架验收要求。

实施使用的编译与验证入口：

```bash
source /opt/ros/jazzy/setup.bash
BUILD_PROFILE=ci \
COLCON_PACKAGES='point_lio minco_controller minco_planner ros2_libxr navi2 sentry_simulation' \
BUILD_JOBS_PER_PACKAGE=1 MAX_PARALLEL_WORKERS=1 ./build.bash
source install/setup.bash
colcon test --build-base build --executor sequential \
    --packages-select point_lio ros_interfaces minco_controller minco_planner ros2_libxr sentry_simulation \
    --event-handlers console_cohesion+
python3 src/perception/Point-LIO/test/test_ros_replay.py
colcon test --build-base build --executor sequential --event-handlers console_cohesion+
colcon test-result --test-result-base build --verbose
```

新增 C++ 按仓库 `.clang-format` 格式化。迁移报告列出实际命令、失败与修复、
启动入口、运行记录和已知限制；不沿用旧验收报告的测试数量充当本次结果。

## 10. 需要同步的文件与完成定义

| 范围 | 计划修改 |
| --- | --- |
| Point-LIO | 在 `laserMapping.cpp` 内实现，迁移既有测试；更新 CMake、package.xml、`mid360.yaml` 与 launch，增加 `ros_interfaces` 等实际使用依赖 |
| navi2 | 移除旧节点 include 与 `chassis_state` 依赖，更新参数注释；保持下游话题和逻辑 |
| 仿真子模块 | 迁移反馈适配器/测试，更新 Python 安装、launch、几何参数注入，移除旧包依赖 |
| 测试工具 | 迁移四工况回放，使用测试 probe；更新当前验证工具中的节点归属检查 |
| 文档 | README、运行/台架指南、ADR-0003 的部署说明与 ADR-0004 状态 |
| 旧包 | 在替代入口和验收全部就绪后删除 |

验收结束时，默认启动中只有现有 Point-LIO 节点负责底盘状态输出，导航目录
不再包含 `chassis_state`，仿真正常提供同契约的关节反馈。原始传感器状态、
实体底盘状态和导航虚拟参考系的含义可分别验证，下游无需为这次目录与节点
调整重新补偿外参。

## 11. 本次软件验证记录

实现最终保留在既有 `laserMapping.cpp`，没有独立的 C++ 实现、头文件或新几何
配置。复用 `publish_odometry()` 已完成的消息及原有 broadcaster；旧 Python
测试和仿真反馈脚本分别迁移到 Point-LIO 与仿真包。实机 CAD 数值逐项比较一致。

- 经 `build.bash` 的单包与相关包构建均成功，相关包构建共 10 包。命令见第 9 节。
- `test_kinematics.py` 的 3 项公开输出测试、`test_alignment.py` 的 3 项同步测试通过。
  队列上限测试逐条确认输入到达，避免把测试传输丢包误当队列行为。
- 四工况回放每工况 35 个样本，经过实际 planner、MPC 与通信编码器；最大状态
  误差为 `3.11e-11`，物理 TF 回乘、虚拟参考系和唯一发布者检查通过。
- 仿真反馈脚本的实测关节与锁定关节两项测试通过。
- `colcon test --build-base build-link --executor sequential --event-handlers console_cohesion+`
  执行 21 个包；`colcon test-result --test-result-base build-link --verbose` 汇总
  186 项测试，0 错误、0 失败、1 跳过。

真实 Point-LIO 独立可执行入口使用锁定模型录制的 LiDAR/IMU/关节数据回放。
`use_imu_as_input` 的 true/false 与按更新/按扫描发布四种组合都持续输出，底盘状态
与同一原始消息推导结果的最大差异小于 `8e-15`。关闭底盘功能仍有原始输出；
启用功能但完全不提供关节时，10 秒回放收到 779 条原始里程计与 32 条完整点云，
底盘输出等待。不同回放的接收数量受 DDS 与进程调度影响，不用跨次样本数差异
推断估计精度或性能改善。

两次独立 Gazebo 域均使用 `home_indoor`、无界面、关闭 ICP：

| 模型与检查 | 结果 |
| --- | --- |
| omni 锁定关节 | 短程导航返回成功；真值最大位置差 4.9 mm；动态 TF 仅 `laserMapping` 发布 |
| real 活动大 Yaw | 折叠/恢复与短程导航均完成；扫转范围 0.79 rad；1561 条原始状态对应 1561 条底盘输出 |
| 同批实时状态对照旧算法 | 748 个样本最大状态差 `9.99e-13` |
| 输出延迟观测 | 活动模型的原始/底盘消息接收时间差中位数 0.66 ms、95 分位 1.06 ms；包括等待反馈及调度，不等同纯计算耗时 |

活动模型扫转期间出现最大约 0.42 m 的瞬态定位误差，TF 连通性正常；同批输入
的新旧恢复结果一致。该现象属于仍需跟踪的 LIO/仿真定位链路，未通过本次搬迁
解决。静态安装值仍是 CAD 初值，本次没有运行实车或完成硬件标定。

原 `build-link/chassis_state` 和 `install-link/chassis_state` 已移出工作区备份，
再次经 wrapper 构建后，安装索引不再发现旧包。仿真和回放进程已停止。
