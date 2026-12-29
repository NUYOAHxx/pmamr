# site31 剩余 15 条失败的离线复核

依据 fab_map_true 的 site31/tours.csv，剔除 3 批先导，48 批首轮中有 16 批用同项目键复测覆盖。按最新结果，384 站中通过 314、失败 15、未执行 55。已执行通过率 314/329，计划完成率 314/384。未把未执行站计入失败或成功。站号采用历史路线定义，不能按新 V 标定重新解释。

[失败明细](failures.csv) 的 routes_row、tours_row 从表头第 1 行起计。trace 相对 /tmp/mrp-stage31，sha256 与 result_sha256 分别对应原轨迹和同名 .result。逐项核对项目键、模型、插件读回、上站退站交接、判据、末帧和失败原因。[轨迹摘录](samples.csv) 用 routes_row 关联，index 为原数组零基下标，每半秒取首帧，另取起止、观察窗起点、最后非零及下一帧、动作返回至制动完成段。判定使用全量帧。x、y 为控制原点米坐标，yaw 为弧度。gate_mm 是控制原点到导航目标，center_mm 是车体中心到最终工位，差速中心沿车身偏移 −120 mm。两者不能混用。

|routes 行|批次 / 站|末帧距导航目标 mm|直接证据|
|---:|---|---:|---|
|62|mecanum-latticeback-1 B1|2533.91|105 守卫保持 689 次，输出时龄 31 ms|
|130|differential-smacrev C3|46.60|104 航向差 42.39°，无守卫限速|
|155|dual_steer-forward-1 A2|1783.05|105 守卫保持 1059 次，输出时龄 10 ms|
|238|mecanum-forward-1 B3|3726.64|105 监控后输出过期 11.68 s|
|270|mecanum-graceback-1 B1|2260.56|104 航向差 127.17°，无守卫限速|
|287|mecanum-rev A3|13.73|动作成功，停稳超出航向窗 0.001229807 rad|
|333|mecanum-smacback-1 B3|6125.58|105 监控后输出过期 11.40 s|
|358|orthogonal_omni-dwbrev B1|3126.05|105 监控后输出过期 11.02 s|
|406|orthogonal_omni-rev3 B1|22.79|动作成功，停稳超出航向窗 0.000014608 rad|
|422|dual_steer-dwb B3|3525.04|105 监控后输出过期 16.88 s|
|429|dual_steer-dwbrev B3|4124.11|105 守卫保持 1052 次，输出时龄 29 ms|
|438|dual_steer-retrydwb B3|3612.17|105 守卫保持 1007 次，输出时龄 15 ms|
|445|dual_steer-retrydwbrev B3|4124.35|105 守卫保持 1065 次，输出时龄 35 ms|
|453|dual_steer-reverse-1 B3|5557.02|105 守卫保持 1036 次，输出时龄 24 ms|
|470|mecanum-dwbrev B1|3123.51|105 监控后输出过期 11.38 s|

## 如何定位失败层

- 11 条 DWB FollowPath 105 均在 SimpleProgressChecker 的 12 或 18 s 窗内失去进展。控制原点包围盒对角线 0.70–8.64 mm，小于 10 mm 进展半径。末秒每帧导航和平滑层均有非零分量，车体速度均为零。其中 6 条监控后仍有新鲜非零输出，NavigationGuard 有保持记录。另 5 条 held 为零，监控后输出归零且过期，最后事件为 FootprintApproach 动作 3，读回链路 cmd_vel_smoothed → cmd_vel。支持定位到监控输出段，事件和累计计数无法唯一证明触发障碍或每帧拒绝原因。输出时龄与仿真心跳是两个时钟。
- 2 条 FollowPath 104 的 failure_tolerance 为 1 s，守卫 limited 和 brakes 均为零。第 130、270 行导航 checker 分别为 30 mm 与 0.08 rad、0.005 mm 与 0.00004 rad。有效控制等待超时，轨迹未记录插件内部候选拒绝详情，不能断定是碰撞或某个评分器。
- 2 条 MPPI 的 Nav2 动作返回时满足 50 mm、0.08 rad，角速度仍为 0.03511、0.03812 rad/s。第 287 行从 0.079906755 转到 0.081229807 rad，第 406 行从 0.077065799 转到 0.080014608 rad。制动后分别静止 0.50011、0.51694 s，平台复验航向失败。动作返回时刻、首次越界采样和制动时长见 return_s、crossing_s、settle_s。
- 15 条均未进入精停或主动接管。静态设置 0.100 m，最大心跳间隔 98.931 ms，逐帧不超过 250 ms。保留精停 0.01 mm、0.01°、连续 0.5 s，导航静止观察不能代替精停验证。

在 production 下执行 `PYTHONPATH=$PWD "$HOME/.mrp/studio-venv/bin/python" -B docs/studio/site32/diagnosis/verify.py`。默认只读重算并逐字节比较两表。地图摘要取 site31/parity/summary.json。历史判据可查 site31/check.py、tools/nav2_planar.py 的 at_success 与停稳检查、tools/planar_guard.py 的 NavigationGuard.step、vehicle_core/nav_config.py 的 progress_checker 与 FootprintApproach、studio/planar_evidence.py 的 project_verdict。未启动 ROS，未改历史结果。
