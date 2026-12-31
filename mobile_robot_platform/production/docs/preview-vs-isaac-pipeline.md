# Studio 预演与 Isaac Sim 执行链路

## 目的

Studio 预演和 Isaac Sim 使用同一份车辆、地图、导航参数与到达安全约束。仿真运行可以执行平台连续末段收敛、平台精停、工位切入和退站。正式签收继续单独记录这些运行特征，不能把带平台动作的结果标记成纯原生 Nav2 直达。

## 两条链路

| 阶段 | Studio 预演 | Isaac Sim 运行 |
| --- | --- | --- |
| 输入 | `Draft`、`nav_parameters(case)`、二维地图 | Studio 导出的 `case.json`、`nav2.yaml`、`replan.xml`、USD |
| 导航 | `tools/nav2_planar.py` 通过 NavigateToPose/NavigateThroughPoses 驱动隔离的 Jazzy 接口 | `mrp_bringup/trial.py` 通过 NavigateToPose 驱动 Isaac Sim ROS 接口 |
| 末段 | `terminal_range_m` 或 RPP center budget，跟踪车身中心 | 对应 FollowPath 插件和 `terminal_tracking_pose`。平台末段只在 200 mm 捕获范围内接管 |
| 精停 | `precision_trial()`，比较 `model.center(base_pose)` 与目标车身中心 | `PrecisionApproach`，以同一车身参考和 `0.01 mm/0.01°` 标准收敛 |
| 工位 | 导航到 entry gate，精停、insert、settle、depart/exit | 同样的 case entry plan 和 trial 阶段，保留碰撞、净距、速度和退站规划保护 |
| 验收 | 预演结果仅作预演证据 | 记录 `controller_plugin`、`terminal_active`、`fine_exit`，再按正式证据规则判断 |

两条链路共同保持静态净距至少 100 mm、停稳至少 0.5 s、心跳 250 ms 和末段捕获上限 200 mm。开启精停时最终位置和航向仍须分别达到 0.01 mm 和 0.01°。关闭精停时连续末段最终按 1 mm 和 1° 判定。

## 关键修正

Isaac Sim 旧流程在 `precise_stop()` 之前要求导航已经达到原生 0.01 mm/0.01°，这会在 200 mm 交接区直接抛出 `capture_missed`。现在仿真运行携带 `runtime.precision_stop`，导航只需停稳并进入 200 mm 捕获范围，随后由 `PrecisionApproach` 完成严格精停。连续末段仍保留其跟踪证据和安全检查。

旧代码还把 `model.center(got)` 与 `nav_goal` 直接比较，混用了车身中心和基准位姿。现在比较 `model.center(got)` 与 `model.center(nav_goal)`，精停阶段继续使用基准位姿转换，工位 entry/exit 的几何含义保持不变。

`execution_blockers(..., for_acceptance=False)` 只阻止输入缺失和安全无效项。连续末段、平台精停、车队精停、工位切入退站可以进入仿真。默认的 `for_acceptance=True` 仍产生签收标签，明确这些能力需要独立正式证据，不能伪装成纯原生 Nav2 直达。
