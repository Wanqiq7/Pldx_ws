# Sentry Navigation Control

Terms for navigation arrival, chassis yaw arbitration, and tunnel passage preparation.

## Language

**位置到达**:
The robot is within the 0.3 m XY tolerance and its planar translational speed is at or below 0.3 m/s. Final goal yaw and zero angular velocity are not required for normal navigation success.

**普通导航角速度**:
The chassis yaw rate requested by normal navigation, used when no higher-priority strategy owns chassis yaw.

**小陀螺模式**:
A strategy-controlled chassis rotation that may continue after the navigation task succeeds; the chassis controller determines the physical rotation rate.

**隧道对齐**:
Preparing the chassis orientation for passage through a tunnel, with priority over small-gyro rotation and normal navigation yaw control.

**tunnel_ready**:
The tunnel-entry readiness state indicating that both chassis alignment and the required lifter posture are ready for passage.

**隧道准备减速**:
Reducing both planar velocity components to 15% while tunnel preparation is active and passage is not ready. This includes escape motion and preserves its direction.

## Yaw Feedback

**大 Yaw 关节角**:
大 Yaw 转动端相对实体底盘的转角，以电机标定零位为参考。
_Avoid_: 大 Yaw 世界航向、底盘 IMU 航向

**大 Yaw 关节角速度**:
大 Yaw 转动端相对实体底盘的转角变化率。
_Avoid_: 雷达对世界的角速度、底盘角速度

**底盘参考点**:
导航跟踪的实体底盘上的固定点，是底盘位置与平移速度的共同参考点。该点与大 Yaw 转轴的位置关系由安装标定确定。

**导航虚拟参考系**:
原点跟随底盘参考点、平面朝向在局部里程计参考系中保持固定的导航坐标系。


## Local Trajectory Endpoints

**局部终点（Local endpoint）**:
本次局部规划覆盖的路径末点，可以是通往全局目标的途中点。

**全局目标（Global goal）**:
当前导航任务要求最终到达的位置。

**局部路径长度（Local path length）**:
本次局部路径从首点到局部终点的沿路距离。

**剩余路径弧长（Remaining path arc length）**:
从局部终点继续沿全局路径走到全局目标的距离。
_Avoid_: 用“到目标距离”同时指代该距离和直线距离

**轨迹末速度（Terminal speed）**:
规划轨迹在局部终点处的速度大小；局部终点是途中点时，末速度可以非零。

## Local Trajectory Safety

**当前车体轮廓（footprint）**:
本次导航实际采用的车体平面占地外形，以**底盘参考点**为基准。判断车体净空时使用这个外形，而不是另设一个近似半径。

**主轨迹整段净空**:
相对于同一版有效地图，规划曲线和控制器实际使用的位置参考从起点到**局部终点**（含两端）的每一时刻都为**当前车体轮廓**留出规定的净空。仅在若干采样点满足净空，不等于整段满足净空。

## Behavior Tree Monitoring

**运行树**:
仿真或实车上的运行进程实际加载并执行的行为树，不是编辑器中打开的待编辑树。

**实时监控**:
只读查看运行树及其节点状态，不改变节点输入、状态或执行过程。
