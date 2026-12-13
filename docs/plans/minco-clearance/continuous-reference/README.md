# 两条参考的整段净空：TDT 走廊能证明到哪里？

研究问题：[对照 tdt-nav-kit，哪些方法能证明两条连续参考的净空？][issue]。按[决策图：MINCO 主轨迹整段净空][scope]的约定，两条参考必须对**同一份有效地图证据**分别成立。记 $K$ 为已证空闲区域，局部未知、图外均不在 $K$；$F$ 为以底盘参考点表达的、[Nav2 当前生效且含 padding 的 footprint][footprint]（含内部），不另设半径。要证的是：每个时刻、每个允许朝向下，整块 $r(t)+R_\theta F$ 都在 $K$ 内并满足规定净空。若规约另定额外净空，以下公式中的 $K$ 应先按该余量缩减，不重复计入已有 padding。这是离线参考证据，不是实车跟踪或未来障碍的保证。

**源码事实与直接推论**

- **TDT 的方框约束节点，不约束整段。** `SfcSquare` 给中间路点生成可收缩的轴对齐方框，自动首尾框退化为点。[方框生成][boxes]；`OSQPCorridor` 的位置行只取首段起点和各段终点，另有拼接连续性；指定节点速度时，该节点位置和速度都固定。[约束矩阵][rows]、[上下界][bounds]。可借鉴碰撞段插中点、收紧邻框再求解；不能推出相邻框相接，更不能推出整条曲线或车体在框内。[修补逻辑][retry]、[TDT 作者说明][tdt-doc]
- **TDT 的 `success` 与 `path` 要分读。** 多点求解每段取 [11 个等时点][chords]，检测至多 10 条中心弦的栅格。非严格是[默认值][tdt-default]：一条弦只要含自由格，可容忍至多两个障碍格；严格模式也只检这条栅格线。无可用图时碰撞回调短路。[逐格判定][raster]、[回调][retry]。先写 `path`，再令 `success = bad.empty() && !path.empty()`；轮次或时限耗尽可返回**非空失败路径**。[单路点分支][single]甚至不查碰撞。所以非空不是成功，成功也不是连续净空。[退出语义][exit]
- **规划参考：验原始五次，不验样本折线。** 普通行驶用 [`MINCO_S3NU`][s3]。第 $k$ 段长 $T_k$，从段首计秒 $s\in[0,T_k]$；若 $C_k$ 是 `Piece` 的降幂系数矩阵，则 XY 是 $p_k(s)=\sum_{j=0}^5(C_k)_{xy,5-j}s^j$。逐段覆盖含接点的闭区间；普通航向取独立的 `yaw_traj`（或常值回退），不假定车头沿切线。[系数装配][coeff]、[求值][piece]、[航向分支][yaw-plan]。现有[安全检查][point-check]按时刻查位置并补查终点，没有给出时刻之间的扫掠界。
- **控制器参考：验左端三次和切换后的点。** 发布端以 $h=0.05\,\mathrm{s}$ 取 $t_i=\min(ih,T)$ 的 XY 位置、速度、加速度、jerk；控制端按自己的 [20 Hz 名义时基][clock]，用[变换后的命令][tf]、投影进度与延迟选时。段内 $0\le u<h$ 实际取 $q_i(u)=P_i+V_i u+A_i u^2/2+J_i u^3/6$，不强制经过 $P_{i+1}$；yaw 按相邻样本[最短角差][yaw-mpc]线性插值，`yaw_dot` 另插，不能当作该角度的导数界。[发布步长][yaw-plan]、[截断取样][sample]、[进度][progress]、[控制器求值与保持][reconstruct]。例如 $T=1.12\,\mathrm{s}$：末样本取自 1.12，末个三次却从名义 1.10 用到 1.15 的左极限，之后保持末样本位置和 yaw、速度及角速度参考置零。故每个三次按闭包 $[0,h]$ 取界，另验切换后的样本与末点；不能假设跨段无跳变。
- **终点姿态是另一条入口，不是静止点。** [进入位置容差即分流][terminal-entry]，不走普通优化：以实测初速度直构一段五次刹到目标，末速度、加速度为零；即使起终 XY 相同，初速度非零也会离开该点。heading 全段恒为当前 yaw 加到目标的最短角差，是设定值，不是转身过程。[终点系数][terminal]。该分支仍有限采样，发 `terminal_pose`；控制器对同一 ID 按经过时间推进，仍用上述三次与保持。[终点复检与采样][terminal-sample]、[进度][progress]、[角反馈][feedback]。推论：即使 XY 不动，只验目标朝向也不能证明底盘转过去时的扫掠。

**两种离线充分条件（推导，不作选型）。** 对两条参考分别按位置段、航向段及切换点分开取界。下表的 $\varepsilon$ 是已界定的几何与数值误差上界（含换基、坐标变换及舍入），不能用任意小常数代替。

| 方向 | 一个子区间 $I$ 凭什么通过 | 何时只能报告「未证」 |
| --- | --- | --- |
| A．凸走廊包含 | 把实际五次或三次等价换成 Bernstein 形式，取全部 6 或 4 个控制点 $B_j$。对已证空闲凸多边形的每个单位外法向面 $n\cdot x\le b$，若 $\max_j n\cdot B_j+\max_{\theta\in\Theta_I,\,f\in F}n\cdot R_\theta f+\varepsilon<b$，则整个中心凸包加上该段所有允许朝向的车体仍在区内。[凸包与 de Casteljau 细分，性质 A1、A5][bernstein] | 必须先证凸区本身空闲、$\Theta_I$ 包住整段朝向。窄弯可能车身能过而单个凸包放不下；可细分换区，包络越界本身不是碰撞见证。 |
| B．距离下界减运动上界 | 在中点 $m$ 求**整块车体** $r(m)+R_{\theta(m)}F$ 到 $K$ 补集的距离下界 $d^-$（朝向有歧义则取最坏值）。从该段位置、朝向导数给出 $L\ge\sup_{t\in I,\,f\in F}\lVert\tfrac{d}{dt}(r(t)+R_{\theta(t)}f)\rVert$。任一车体点离开中点姿态的位移至多 $L\,\Delta t/2$；若 $d^- -L\,\Delta t/2>\varepsilon$，整段通过。[Schwarzer 等，式 (1)–(2) 的距离与运动界原理][distance] | 不要求空闲区凸，但必须有对禁区的距离下界和对**全段**车体运动的上界；中心 ESDF、几个实测速度或配置限速都不能代替。界太松则二分重证。 |

**反例（解析推导，非实测）。** 固定航向，令 $b>0.005\,\mathrm m$ 为 $F$ 向上的实际伸出量；一段曲线的纵坐标为 $y(u)=1-4(u-0.45)^2$ 米（$u\in[0,1]$），墙在 $y=b+0.995$ 米。中心始终不碰墙；TDT 的 11 个点及其连弦最高仅 0.99 米，连这些样本的完整车体都能过。但在 $u=0.45$，车体伸到 $b+1$ 米，已越墙。两种充分条件均不能签发此段。反过来，若以 1 m/s 平行直墙行驶、车身净距 0.02 m，忽略误差时 A 可在一个长凸区证明；B 用 0.05 s 整段的速率界会扣 0.025 m，二分才够。保守拒绝不等于真碰撞。

缺有效地图、有效 $F$ 或可靠数值界，不签发；朝向不明时只有覆盖该 $F$ 的**全部可能朝向**才可通过，否则未证。不要求求解器内部每次试探都可行，也不由此移除现有迭代上限或预算；候选未证或超时不提交。两法耗时、窄弯拒绝率均未测。

[issue]: ../decisions/README.md#curves
[scope]: ../README.md
[footprint]: https://github.com/ros-navigation/navigation2/blob/6be3614013ec586051b86c97b919b293281490fe/nav2_costmap_2d/include/nav2_costmap_2d/costmap_2d_ros.hpp#L271-L282
[boxes]: https://github.com/T-DT-Algorithm-2026/tdt-nav-kit/blob/814d5ce0237acc7faa8c070e5c5e61e2ddc81996/src/MinimumSnapOsqp/sfcSquare.cpp#L90-L120
[rows]: https://github.com/T-DT-Algorithm-2026/tdt-nav-kit/blob/814d5ce0237acc7faa8c070e5c5e61e2ddc81996/src/MinimumSnapOsqp/minimumSnap.cpp#L404-L419
[bounds]: https://github.com/T-DT-Algorithm-2026/tdt-nav-kit/blob/814d5ce0237acc7faa8c070e5c5e61e2ddc81996/src/MinimumSnapOsqp/minimumSnap.cpp#L805-L834
[retry]: https://github.com/T-DT-Algorithm-2026/tdt-nav-kit/blob/814d5ce0237acc7faa8c070e5c5e61e2ddc81996/src/MinimumSnapOsqp/minimumSnap.cpp#L948-L990
[tdt-doc]: https://github.com/T-DT-Algorithm-2026/tdt-nav-kit/blob/814d5ce0237acc7faa8c070e5c5e61e2ddc81996/doc/MinimumSnap.md#L190-L206
[chords]: https://github.com/T-DT-Algorithm-2026/tdt-nav-kit/blob/814d5ce0237acc7faa8c070e5c5e61e2ddc81996/src/MinimumSnapOsqp/minimumSnap.cpp#L564-L582
[tdt-default]: https://github.com/T-DT-Algorithm-2026/tdt-nav-kit/blob/814d5ce0237acc7faa8c070e5c5e61e2ddc81996/src/MinimumSnapOsqp/minimumSnap.hpp#L226-L233
[raster]: https://github.com/T-DT-Algorithm-2026/tdt-nav-kit/blob/814d5ce0237acc7faa8c070e5c5e61e2ddc81996/src/MinimumSnapOsqp/minimumSnap.cpp#L725-L762
[exit]: https://github.com/T-DT-Algorithm-2026/tdt-nav-kit/blob/814d5ce0237acc7faa8c070e5c5e61e2ddc81996/src/MinimumSnapOsqp/minimumSnap.cpp#L135-L169
[single]: https://github.com/T-DT-Algorithm-2026/tdt-nav-kit/blob/814d5ce0237acc7faa8c070e5c5e61e2ddc81996/src/MinimumSnapOsqp/minimumSnap.cpp#L237-L242
[s3]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/minco_planner/include/traj_opt/minco_optimizer.hpp#L55-L65
[coeff]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/minco_planner/src/utils/minco.cpp#L269-L276
[piece]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/minco_planner/src/utils/piece.cpp#L55-L64
[yaw-plan]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/minco_planner/src/minco_core/minco_planner.cpp#L1702-L1734
[point-check]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/minco_planner/src/minco_core/components/trajectory_safety_checker.cpp#L69-L83
[clock]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/minco_controller/include/minco_controller/mpc_types.hpp#L39-L46
[tf]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/minco_controller/src/minco_mpc_controller.cpp#L504-L543
[sample]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/minco_planner/src/minco_core/minco_utils.cpp#L105-L140
[progress]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/minco_controller/src/minco_mpc_controller.cpp#L588-L646
[reconstruct]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/minco_controller/src/minco_mpc_controller.cpp#L656-L706
[yaw-mpc]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/minco_controller/include/minco_controller/minco_mpc_controller.hpp#L86-L94
[terminal-entry]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/minco_planner/src/minco_core/minco_planner.cpp#L769-L782
[terminal]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/minco_planner/src/minco_core/minco_planner.cpp#L1334-L1373
[terminal-sample]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/minco_planner/src/minco_core/minco_planner.cpp#L1375-L1401
[feedback]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/minco_controller/src/minco_mpc_controller.cpp#L1035-L1053
[bernstein]: https://doi.org/10.3390/s22051869
[distance]: https://ai.stanford.edu/~latombe/papers/wafr02/collision.pdf#page=3
