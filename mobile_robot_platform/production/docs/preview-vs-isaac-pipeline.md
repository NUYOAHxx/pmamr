# Studio 预演、Isaac Sim 和正式生产签收共享同一条执行链路。三者使用同一份
# Draft 编译出的 case.json、nav2.yaml、replan.xml、运动控制器和验收判据。

## 统一流程

1. 使用 `fab_map_true` 和同一份任务快照编译地图、车辆模型、Nav2 参数与行为树。
2. Nav2 将车辆安全地驶入交接区，平台连续末段或平台精停在不超过 200 mm 的捕获范围内接管。
3. 车辆按目标类型收敛。开启精停时中心误差不超过 0.01 mm、航向误差不超过 0.01°。关闭精停时连续末段结果不超过 1 mm 和 1°。
4. 统一检查静态净距至少 100 mm、连续停稳至少 0.5 s、心跳不超过 250 ms、参数读回一致，以及碰撞和扫掠安全。
5. 预演、Isaac Sim 和正式签收都根据同一运行结果判定 `platform_passed` 和正式验收结果。`controller_plugin`、`terminal_active`、`fine_exit` 等字段只记录实际执行证据。

纯原生 Nav2 直达率可以作为对比统计指标。它不是正式通过的必要条件。平台连续末段、平台精停和 `mrp_terminal` 插件属于统一正式流程的一部分。

## 两条执行载体

| 阶段 | Studio 预演 | Isaac Sim 与现场运行 |
| --- | --- | --- |
| 输入 | `Draft` 与同一套 `nav_parameters(case)` | 同一 Draft 导出的 `case.json`、`nav2.yaml`、`replan.xml` 与现场资产 |
| 导航 | `tools/nav2_planar.py` 通过 NavigateToPose 或 NavigateThroughPoses | `mrp_bringup/trial.py` 通过 NavigateToPose |
| 末段 | `terminal_range_m` 或 RPP center budget，跟踪车身中心 | 对应 FollowPath 插件和 `terminal_tracking_pose` |
| 精停 | `precision_trial()` | `PrecisionApproach` |
| 验收 | 记录完整运行证据并应用统一判据 | 记录完整运行证据并应用同一判据 |

## 统一安全底线

所有载体都保持静态净距至少 100 mm、停稳至少 0.5 s、心跳上限 250 ms 和末段捕获上限 200 mm。碰撞、扫掠、速度和心跳保护始终有效。现场 USD、授权和真实物料回执属于独立环境前提。缺失时记录为环境条件未满足，不改变运动验收判据。

## 坐标与交接

`case.nav_goal` 使用车身中心目标口径。Nav2 末段、平台接管和精停都围绕同一车身中心目标工作。工位 entry/exit 计划仍保留其几何约束，接管只能发生在安全捕获区内。
