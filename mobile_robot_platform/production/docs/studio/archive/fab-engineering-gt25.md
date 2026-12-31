# FAB 工位空间与 Nav2 参数验证

本文保留工位几何、载荷和早期控制器对照。当前单控制器的直道策略、DWB 旋转采样、112 项节点核对和带载复测见 [通道直行与到站复核](aisle-facing-gt25.md)。

本轮验证采用二维 GT、25 mm 全局与局部栅格、100 mm 静态净距。保留模拟激光、Collision Monitor、车辆运动学与加速度限制，以及 250 ms 心跳保护。最终验收取车身几何中心位置误差 ≤ 0.01 mm、航向误差 ≤ 0.01°、连续停稳 ≥ 0.5 s。GT 的数值收敛不能用来承诺实车定位精度。

## 工位如何跟随车辆变化

在「设计工作台 → 场景与任务」选中机台工位。需要自动切入和离站时先勾选「自动切入工位」，再点「核对全部机台工位」。应用建议只更新草稿。改变合成开口会移动机台及绑定工位，起点、临时终点、禁行区仍在原坐标。应用后重新核对，选择任务中的工位并预演。只创建工位时，当前任务仍可能是原来的临时终点。

`scenes/FAB/layout.json` 的 `front_gap_mm=120` 表示车体包络到机台停靠面的目标间距，等于 12 cm。与相邻机台的布局间距 `machine_spacing_mm=1200` 分开配置。`vehicle_core/workbench.py` 按停靠面、法向、车体包络和指定间距重算停车中心。轮组、载荷和外置传感器可能把包络撑大。双舵轮示例的名义宽度是 510 mm，实际包络宽度约 557.5 mm。修改车型不自动移动设备或改标定值。

原开口 60°，间距 120 mm。25 mm 栅格下，P01A 至 P06A 在差速车停车姿态下可外扩约 86.65、86.30、86.33、86.38、86.25、87.35 mm。栅格表示占用单元，斜边附近的可用空间会减少。六站在到达控制前就达不到 100 mm，自动切入还要留 3 mm 跟踪余量。不能把这组失败归到规划器或控制器。

|车身长 × 宽 mm|差速车建议|麦克纳姆、正交全向、双舵轮建议|
|---|---|---|
|840 × 510|65°，140 mm|60°，140 mm|
|1040 × 510|65°，140 mm|65°，140 mm|
|840 × 950|70°，按站 185 或 190 mm|70°，按站 135 或 140 mm|
|1800 × 1650|六个原停靠位姿均与设备干涉|每种底盘六个原停靠位姿均与设备干涉|

[几何核对明细](../fab-envelope-gt25.csv) 包含四种车型、四种尺寸、六个工位共 96 行。仅第一组尺寸做了下文的动态验证。候选间距在原间距 ±100 mm 内按 5 mm 递进，优先保留原布局。对允许移动的合成机台再尝试增加 5° 或 10° 开口。带标定接口的工位保留原间距，不建议改布局。

- 实体干涉表示指定停车位姿的包络与已知二维设备几何相交。先检查尺寸、工位和设备位置。
- 栅格净距不足表示地图上没有要求的安全空间。应检查占用栅格、未知区域、禁行区和边界。
- 通道核对使用带净距包络的内切圆和宽松的八连通条件。若这个必要条件都不满足，阻止该预演启动。通过仅表示还需实际规划。超过 1600 万格时跳过这项连通判断，仍检查起终点。
- 未搜到切入、转向、倒退方案，只代表此次有限的动作候选失败。仅核对停车位时不验证出站。通道连通也不能保证完整车体可以转弯。

## 六站实跑

起点为 (7.485 m, 1.6 m, 90°)。切入距离偏好为 250 mm。首轮各车型采用上表第一组尺寸对应的合成布局，未改原场景。独立任务每站从起点开始，巡回继承上一段离站末位姿和舵角，末站停留。

|组合|独立到站|连续巡回|离站交接|
|---|---:|---:|---:|
|差速 NavFn + RPP|6/6|6/6|5/5|
|麦克纳姆 NavFn + MPPI|6/6|6/6|5/5|
|正交全向 NavFn + MPPI|5/6|6/6|5/5|
|双舵轮 NavFn + MPPI|5/6|6/6|5/5|
|差速 Smac Hybrid + Graceful 补测|6/6|6/6|5/5|

[工位运行明细](../fab-station-fit-gt25.csv) 保留首轮 48 段、两次串行复测、Graceful 补测 12 段。正交全向和双舵轮独立 P06A 均出现 `navigate_to_pose: 0 status=6 no Nav2 error detail`。两次串行重测通过。根因待定位，不能据此推断并发无故障。工位任务中 Nav2 先到切入接管点，后续由平台完成切入和停稳。导航阶段相对接管点的误差与最终工位误差有不同目标。

旧版「直行优先」由平台在前进配置 `FollowPath` 和允许倒车横移的 `Maneuver` 之间切换。路径弯曲、前方障碍或路径落在车后都可以触发机动。切换不修改 MPPI 权重。麦克纳姆和正交全向的可选 `OmniController` 执行三轴比例控制，`terminal_damping > 0` 时按车体系实测速度加入阻尼。默认值 0。双舵轮 NMPC 和差速非线性控制另有实现。普通 MPPI 预设并不自动开启这段三轴控制。

## 单点对照和参数边界

[Smac Hybrid + Graceful 单点明细](../fab-hybrid-graceful-gt25.csv) 保留 35 次对照，含不同开口、缓存、转弯半径及重跑，关闭追加精停。`open` 与 `near` 分别为 (5, 2.5, 120°) 和 (6.6, 3.6, 120°)，`turn`、`acute`、`extra` 为同空旷点的 97°、60°、148°。官方控制前沿原折线按需补采样，保留原终点。失败行记录中断时误差。0.65 m 组共 15 次通过，含页面复测和相同目标重复。最大中心误差约 0.00322 mm，最大航向误差约 0.000844°。这组数据支持二维预设，未对未见场景作保证。

Smac 搜索启发式查找表按格数和航向分区限制预计算量。Jazzy 在表外可能只使用障碍启发式，改变查找表大小会影响规划行为。207 也可能由达到最大迭代次数触发。把 3.25 m 表恢复到 6.5 m 后同一 65° 草稿能规划，但 1.3 m 半径仍出现跟踪失败。0.65 m 是本次二维预设的规划偏好，车辆实际运动约束另行执行。正式运行 YAML 保持原口径。参考 [Jazzy 搜索异常分支](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_smac_planner/src/smac_planner_hybrid.cpp) 和 [距离启发式实现](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_smac_planner/src/node_hybrid.cpp)。

[注册项与节点读回对照](../nav2-field-readback-gt25.csv) 提供每个注册项一个通过的定向配置，列出请求、生成、读回、适用组合。7 组定向配置覆盖 110 项，另有 49 种工位预设通过节点配置检查。此处统计的是配置和类型。节点未激活，不能推出对应运动通过，也没有对所有插件原厂默认值和有效域逐条签核。实际预演仍需查看「诊断与证据」中本次运行的读回，尤其是实际栅格分辨率和控制器。

Studio 现在提供 Lattice 的倒车、非直线、旋转和转向变化惩罚，以及 DWB 的 `RotateToGoal.lookahead_time`。倒车惩罚只在启用倒车展开时显示。Smac 启发式缓存、解析扩展参数、MPPI 模型时间步长、部分控制器频率、切换防抖与通道判定仍由生成器或代码管理。项目静态净距和安全验收保持独立。

## 复核方法

在已加载 ROS 2 Jazzy 和项目工作空间的容器工程根运行配置核对。用空闲 ROS 域和新输出路径。

```bash
ROS_DOMAIN_ID=83 python3 -B -m tools.check_studio_nav --stations \
  --output /tmp/field-audit.jsonl --csv /tmp/field-audit.csv
```

从宿主机生产目录运行动态对照。`--check` 只编译预检。每次复测使用新目录，保留旧失败记录。

```bash
export MRP_PLANAR_CONTAINER=nav-jazzy-check-01 MRP_PLANAR_ROOT=/check
~/.mrp/studio-venv/bin/python -B -m studio.station_matrix --domain 81 --opening 60 --gap 120 \
  --case differential/navfn/rpp --check --out /tmp/fab-original-check
~/.mrp/studio-venv/bin/python -B -m studio.station_matrix --domain 81 --opening 65 --gap 140 \
  --case differential/navfn/rpp differential/smac/graceful --out /tmp/fab-diff-confirm
~/.mrp/studio-venv/bin/python -B -m studio.station_matrix --domain 81 --opening 60 --gap 140 \
  --case mecanum/navfn/mppi orthogonal_omni/navfn/mppi dual_steer/navfn/mppi --out /tmp/fab-omni-confirm
~/.mrp/studio-venv/bin/python -B -m studio.point_matrix --domain 81 --planner smac --controller graceful \
  --mode direct --site open near --out /tmp/fab-direct-confirm
```
