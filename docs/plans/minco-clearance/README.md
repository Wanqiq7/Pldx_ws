# 决策图：MINCO 主轨迹整段净空

这是原决策图的本地恢复副本。两项研究已完成，四项设计问题尚未全部定案；见[六项问题的正文与依赖](decisions/README.md)。在[净空证明的输入约定](decisions/README.md#input-contract)中，地形分类、轮廓来源和转向时的净空规则都已确认，只剩局部观测有效期尚待决定。

## Destination

形成一份可交给实现者的首版规约：保留 MINCO，仅当普通行驶与终点短轨迹的规划曲线、控制器实际使用的 XY 参考都能证明满足主轨迹整段净空时，才允许发布。证明针对同一份有效地图证据，不要求求解器内部每一步可行。

## Notes

- 立图约定（维护者已确认）：车体按当前生效的 Nav2 `footprint` 判定，不另设外接圆；不能从求解器的 `safe_dist` 或备用走廊半径推断车体外形。见[领域术语](../../../GLOSSARY.md#local-trajectory-safety)。
- 首版不把未观测区域当作空闲，先验可通不能代替局部观测。无法证明或超时，不提交该候选。
- 新候选被拒后可续用旧轨迹，但必须有仍有效的剩余段证明。无关地图更新不强制停车，相关变化无法重验则沿用已有撤销流程。
- 用 `grilling` 和 `domain-modeling` 处理设计取舍，`research` 查一手证据，`prototype` 做可供人判断的离线反例。以[工程基线](https://github.com/Wanqiq7/Pldx_ws/tree/176dac014bc4689e7b170106c521e0a1762cba4d)和[参考库基线](https://github.com/T-DT-Algorithm-2026/tdt-nav-kit/tree/814d5ce0237acc7faa8c070e5c5e61e2ddc81996)作为可复核的起点。现有时限只做比较基线，不把未经测量的实时性写成结论。

## Decisions so far

- [对照 tdt-nav-kit，哪些方法能证明两条连续参考的净空？](decisions/README.md#curves)：路点框不能证明整段；两条连续参考各需包住当前车体扫掠，可比较凸区包含与净距/运动界。
- [当前 footprint 和局部已观测空闲从哪里取证？](decisions/README.md#inputs)：采用生效轮廓与局部观测分类；正 ESDF 不能排除未知，整图序号不能判定剩余扫掠区未变。

## Not yet specified

- 窄弯被保守拒绝、局部地图频繁刷新造成反复等待时，哪种失败会真正限制可用性；待离线反例揭示之后再定是否值得单列改进。

## Out of scope

- 不要求优化器的内部试探都可行；不直接迁移 OSQP 或替换 MINCO。
- 不承诺车辆零跟踪误差或未来动态障碍可预测；备用停车轨迹、恢复状态机、实车标定与上线不属本轮规约。
