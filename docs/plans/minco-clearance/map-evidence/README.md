# 当前 footprint 与局部已观测空闲：从哪里取证？

研究问题：[当前 footprint 和局部已观测空闲从哪里取证？](../decisions/README.md#inputs)。依据[主库 `176dac0`][ws]和[Nav2 Jazzy 1.3.12][nav]，无运行时遥测。[决策图：MINCO 主轨迹整段净空][decision]要求普通行驶和终点短轨迹的规划曲线与控制器实际 XY 参考均证明**整段轮廓扫掠**安全；不另设外接圆，不接受先验可通但局部未知。

| 取证点 | 固定版本能证明什么 | 判读与选择（推论） |
| --- | --- | --- |
| 启动轮廓 | [`sentry1.yaml`][bringup]：[局部][local]／[全局][global]均为 `robot_radius=0.20 m`、`base_link_fake`，地图系分别为 `camera_init`／`map`。无覆盖时 Jazzy [按半径生成 16 点][pad]，[默认 padding 为 0.01 m][defaults]。 | 基础文件不证明本次启动采用这些数；运行时轮廓也[可被更新][getter]。以生效的顶点及其基座系取证，不用 [`safe_dist`、走廊半径][solver]或其他场景的尺寸代替。 |
| 生效顶点 | [`getRobotFootprint()`][getter] 返回基座系已 padding 顶点，可由 `footprint` 输入更新。[padding 按 x、y 符号分别施加][pad]；[`published_footprint`][topics] 已按[基座 TF 位姿][pose]的 x、y、yaw [变到地图系][publish]，跨节点可[按消息戳还原][inverse]。 | 不重复 padding 或旋转。[规划器的全局实例][planner-map]与[控制器的局部实例][controller-map]独立。**待定**：指定双方共用的来源，或要求归一到同一基座系后两份轮廓一致。 |
| 整段朝向 | [虚拟基座与实体底盘同点但消去旋转][fake]。规划器[独立采样 yaw][plan-yaw]，终点短轨迹是[姿态设点而非切线][terminal]；控制器[重建 XY、另行插值 yaw][mpc]。 | **待定**：用各参考可确认的朝向，或覆盖有依据的朝向区间；不能把当前朝向、恒零或路径切线当作整段朝向。 |
| 局部观空 | 每根 XY 柱[计数 `KNOWN_FREE`、`OCCUPIED`][scan]；[门槛为 2][unknown]。[不足为 `UNKNOWN`，足量且无占据才是原始 `FREE`；`PASSABLE` 可含占据，`confidence` 是计数比例][classify]。快照 [`types`][snap-build] 是经过[保持][hold]和[滤波][filter]的局部分类。 | 地图分类可取同格 `FREE` 且无融合障碍；`PASSABLE` 是否认可需明定。若要求近期射线实测，则需观测来源与测量戳：[初始化可合成 miss][first-miss]，[衰减也写更新时间][decay]。 |
| 代价与先验 | 按基线[未知][unknown]／[可通行][passable]策略，[`(value,mask)`][encoding]：`UNKNOWN=(255,1)`，`FREE`、`PASSABLE` 均为 `(0,1)`。[`isFree()` 比较 `value < 253`][is-free]；[先验只把障碍压成 `(254,0)`][fuse]，未就绪则保留局部结果。 | 二维 ESDF 是[融合 mask][field]上的[距离][edt]。先验可通、局部 `UNKNOWN` 可得正距离，仍须拒绝；局部 `FREE` 也不能抵消先验障碍。需要先验约束时须确认其就绪，不能从无障碍代价倒推。 |
| 同一份图 | [规划器取得][owner]的[通用查询接口][interface]无 `types` 或快照句柄。具体 [`QueryAdapter::snapshot()`][pin] 返回只读共享指针；一份中有[窗口几何、局部类型／置信度、融合值、场戳及有效时的距离][snap-build]。 | 持有同一指针可固定这批数组；[逐点调用各取当时快照][queries]。可视化 [`layer_value*` 发掩码、`layer_type` 发分类][viz]，都[在构造消息时打戳][viz-time]；拼话题不是同图事务。 |
| 地图版本 | [`projection_sequence`][proj-seq] 记扫描或到时清障，[`mask_sequence`][mask-seq] 记融合掩码／窗口变化，[`field_sequence`][field] 记场更新，[`sequence == snapshot_sequence`][snap-build] 记刷新。[`field_age_ms`][age] 有值时是快照戳减场戳。 | 远处变化可换号；`UNKNOWN → FREE` 可不换掩码号。[公开字段][fields]没有逐格实测时刻、变化区域或有效期限。整图序号不能判定旧轨迹剩余段是否受影响。 |
| TF 与提交 | [`PRIORMAP`][frames] 的[动态 ROG 查询][mode]用[最新 `map → camera_init` 变换][tf]；先验取[反方向的 TF][prior-read]并[固定首次成功值][prior-tf]。[快照][fields]和[查询结果][interface]都无 TF 版本；[提交检查规划版本和计算后经过的时间][commit]，不原子绑定地图、TF 与轮廓。 | 提交时核对所用快照、带帧与时刻的变换、有效顶点。地图更新后，按世界位置比对剩余扫掠区依赖的格子与证据时效，或在新证据上重证剩余段。缺证、越界或超时不发新候选；只有剩余段仍有证明才续用旧轨迹。 |

[ws]: https://github.com/Wanqiq7/Pldx_ws/tree/176dac014bc4689e7b170106c521e0a1762cba4d
[nav]: https://github.com/ros-navigation/navigation2/blob/6be3614013ec586051b86c97b919b293281490fe/nav2_costmap_2d/package.xml#L3-L8
[decision]: ../README.md
[bringup]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/navi2_bringup/launch/navigation2.launch.py#L29-L33
[local]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/navi2_bringup/params/sentry1.yaml#L149-L171
[global]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/navi2_bringup/params/sentry1.yaml#L225-L240
[pad]: https://github.com/ros-navigation/navigation2/blob/6be3614013ec586051b86c97b919b293281490fe/nav2_costmap_2d/src/footprint.cpp#L145-L171
[defaults]: https://github.com/ros-navigation/navigation2/blob/6be3614013ec586051b86c97b919b293281490fe/nav2_costmap_2d/src/costmap_2d_ros.cpp#L112-L116
[solver]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/navi2_bringup/params/sentry1.yaml#L587-L603
[getter]: https://github.com/ros-navigation/navigation2/blob/6be3614013ec586051b86c97b919b293281490fe/nav2_costmap_2d/include/nav2_costmap_2d/costmap_2d_ros.hpp#L271-L294
[topics]: https://github.com/ros-navigation/navigation2/blob/6be3614013ec586051b86c97b919b293281490fe/nav2_costmap_2d/src/costmap_2d_ros.cpp#L222-L229
[pose]: https://github.com/ros-navigation/navigation2/blob/6be3614013ec586051b86c97b919b293281490fe/nav2_costmap_2d/src/costmap_2d_ros.cpp#L702-L708
[publish]: https://github.com/ros-navigation/navigation2/blob/6be3614013ec586051b86c97b919b293281490fe/nav2_costmap_2d/src/costmap_2d_ros.cpp#L582-L596
[inverse]: https://github.com/ros-navigation/navigation2/blob/6be3614013ec586051b86c97b919b293281490fe/nav2_costmap_2d/src/footprint_subscriber.cpp#L77-L105
[planner-map]: https://github.com/ros-navigation/navigation2/blob/6be3614013ec586051b86c97b919b293281490fe/nav2_planner/src/planner_server.cpp#L66-L69
[controller-map]: https://github.com/ros-navigation/navigation2/blob/6be3614013ec586051b86c97b919b293281490fe/nav2_controller/src/controller_server.cpp#L70-L73
[fake]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/chassis_state/chassis_state/node.py#L140-L148
[plan-yaw]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/minco_planner/src/minco_core/minco_utils.cpp#L106-L124
[terminal]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/minco_planner/src/minco_core/minco_planner.cpp#L1365-L1372
[mpc]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/minco_controller/src/minco_mpc_controller.cpp#L678-L705
[scan]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/perception/rog_map/src/rog_map/rog_map.cpp#L470-L492
[unknown]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/navi2_bringup/params/sentry1.yaml#L487-L497
[classify]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/perception/rog_map/src/rog_map/projection_layer.cpp#L17-L78
[hold]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/perception/rog_map/src/rog_map/projection_layer.cpp#L365-L402
[filter]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/perception/rog_map/src/rog_map/projection_layer.cpp#L575-L618
[first-miss]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/perception/rog_map/src/rog_map/prob_map.cpp#L396-L409
[decay]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/perception/rog_map/src/rog_map/prob_map.cpp#L807-L834
[passable]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/navi2_bringup/params/sentry1.yaml#L529-L543
[encoding]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/perception/rog_map/src/rog_map/projection_layer.cpp#L295-L319
[is-free]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/perception/rog_map/src/rog_map/query_adapter.cpp#L273-L289
[fuse]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/perception/rog_map/src/rog_map/prior_map.cpp#L528-L555
[field]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/perception/rog_map/src/rog_map/rog_map.cpp#L736-L766
[edt]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/perception/rog_map/src/rog_map/field_layer.cpp#L88-L104
[owner]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/minco_planner/src/minco_core/minco_planner.cpp#L129-L153
[interface]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/perception/rog_map/include/rog_map/map_query_interface.hpp#L23-L71
[pin]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/perception/rog_map/src/rog_map/query_adapter.cpp#L120-L132
[snap-build]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/perception/rog_map/src/rog_map/rog_map.cpp#L828-L876
[queries]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/perception/rog_map/src/rog_map/query_adapter.cpp#L291-L316
[viz]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/perception/rog_map/include/rog_map_ros/rog_map_ros2.hpp#L329-L367
[viz-time]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/perception/rog_map/include/rog_map_ros/rog_map_ros2.hpp#L574-L597
[proj-seq]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/perception/rog_map/src/rog_map/rog_map.cpp#L568-L580
[mask-seq]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/perception/rog_map/src/rog_map/rog_map.cpp#L624-L639
[age]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/perception/rog_map/src/rog_map/query_adapter.cpp#L104-L115
[fields]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/perception/rog_map/include/rog_map/query_adapter.hpp#L12-L36
[frames]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/navi2_bringup/params/sentry1.yaml#L333-L343
[mode]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/minco_planner/src/minco_core/components/planner_mode_context.cpp#L49-L66
[tf]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/minco_planner/src/minco_core/components/map_query_adapters.cpp#L269-L291
[prior-read]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/perception/rog_map/include/rog_map_ros/rog_map_ros2.hpp#L78-L101
[prior-tf]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/perception/rog_map/src/rog_map/prior_map.cpp#L383-L403
[commit]: https://github.com/Wanqiq7/Pldx_ws/blob/176dac014bc4689e7b170106c521e0a1762cba4d/src/navigation/minco_planner/src/minco_core/minco_planner.cpp#L1233-L1262
