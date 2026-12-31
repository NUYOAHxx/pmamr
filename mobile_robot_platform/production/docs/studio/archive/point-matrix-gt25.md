# FAB 四底盘二维单点实测（历史基线）

这批记录生成于全底盘切换官方 State Lattice 之前。旧版非差速规划器会修正路径终点，当时的三轴控制仅含比例项。当前版本的工位测试与配置差异见 [六工位验证](station-matrix-gt25.md)。

本表记录 ROS 2 Jazzy 二维 GT 预演，包含调参、失败与复跑。原始逐次摘要见 [point-matrix-gt25.csv](../point-matrix-gt25.csv)。结论限于这里的车型、几何和目标，不适用于实车、工位插入或车队调度。

## 测试条件

- 车身 840 × 510 × 612 mm，速度上限 1.2 m/s。静态和局部地图均为 25 mm/格。项目要求车身外扩 100 mm，保留运动约束、模拟扫描、防碰撞及 250 ms 心跳保护。
- 车身中心起点为 `(7.485, 1.6, 90°)`。空旷点 `open` 为 `(5, 2.5, 120°)`，近障碍点 `near` 为 `(6.6, 3.6, 120°)`。另选部分组合加测 `turn`，目标为 `(5, 2.5, 97°)`。
- 最终车身中心误差 ≤ 0.01 mm，航向误差 ≤ 0.01°，连续停稳 ≥ 0.5 秒。Nav2 交接位置使用底盘参考点。车身中心和航向独立验收。追加精停用连续坐标 GT 进行低速修正，耗时为模拟运动时间。

## 结果

按当前配置，每个组合取两个主目标各自最后一次记录，只有两个目标都通过才计入组合数。不同组合运行次数不同，每个组合的独立重复次数有限。

| 底盘 | 直达对照 | 完整预设 | 两点均通过的直达对照组合 |
|---|---:|---:|---|
| 差速轮 | 2/16 | 16/16 | Smac Hybrid、NavFn 分别配 Graceful |
| 麦克纳姆轮 | 4/10 | 10/10 | 四种规划器分别配 Graceful |
| 正交全向轮 | 4/10 | 10/10 | 四种规划器分别配 Graceful |
| 双舵轮 | 7/13 | 13/13 | 四种规划器分别配 Graceful，另有 NavFn、Smac 2D、Lattice 配 NMPC |

`direct` 关闭追加精停并移除 `terminal_*` 可选控制。Graceful 仅前进，禁横移，沿原路径补采样。非差速 Lattice 保留平台规划适配。NMPC 自身含平台低速对正。直达对照通过不代表原样使用官方全链路。`native_target_passed` 还排除了路径补采样、平台规划适配和自研控制器。

`strategy` 使用二维单点预设。在 49 个组合中，14 个通过 Graceful 直达，3 个使用双舵轮 NMPC，2 个通过全向 Lattice + MPPI 巡航及平台连续三轴 P 收敛，30 个需要追加精停。后者包括 13 个 DWB、11 个 MPPI、4 个 RPP，以及差速轮的 Smac 2D 和 Lattice 配 Graceful。两处目标的这 60 条最终预设记录均有实际精停修正。全向车型若需要横移，应评估支持横移的组合。Carter 依赖外部标定资产，未计入本次测试。

- 两个主目标使用当前配置的预设运行合计 104/112 通过，最早记录通过 91/98，最后记录通过 98/98。8 次失败包括 7 次心跳中断、1 次交接参考点混用造成的历史复核误判。保留原结果，修复后重新运行。最后记录用于核对覆盖情况，不能据此推算通过率。
- 同口径直达对照合计 36/106 通过，最后记录通过 34/98。失败包括 57 次无进展、3 次控制超时、4 次停稳位姿超差和 6 次心跳中断。DWB、MPPI、RPP 在这些配置下没有直达通过记录。
- 97° 是补充测试。当前配置的 13 个预设各有一次通过，另有一次双舵轮 Smac Hybrid + Graceful 的直达对照通过。此处不计入两个主目标的分母。
- 差速轮 Lattice 的 56 个航向中，最接近 120° 的是约 119.745°。当前场景的差速 Smac 2D 规划终点偏离请求的底盘位置约 15.5 mm。仅提高控制器跟踪精度不能消除这两类终点误差。

## 核对记录

CSV 共 345 行试验摘要，覆盖正式矩阵及其复测批次，未纳入探索脚本及 Studio 手动预演。`batch` 与 `trace` 合起来标识一次运行。`parameter_match` 表示项目快照键、覆盖值、精停请求以及适用的 Lattice 倒车开关与本次最终配置一致，且有轨迹可核对。它不代表代码版本完全相同。`latest_in_group` 按车型、规划器、控制器、模式与目标分组。筛选这两列为 True，再选 `site` 为 `open`、`near` 即得最后记录。统计复跑时去掉 `latest_in_group` 限制。`nav_mm`、`nav_deg` 为导航停稳或失败末帧误差，`final_mm`、`final_deg` 优先记录精停结果。无轨迹时相关列留空。`smac` 在差速轮或 Graceful 下表示 Smac Hybrid，在其余组合下表示 Smac 2D。`smac2d` 始终表示 Smac 2D。

## 复现

在 production 目录中使用已安装 Studio 依赖的 Python，确保容器内 `/check` 与当前工作区一致，并已编译 `mrp_terminal`。选择空闲 ROS 域，使用新的输出目录。批量运行建议串行，以降低调度抖动。第二条命令会实际启动全部试验，存在失败时程序返回非零退出码，保留逐次 JSON、日志及 `results.jsonl`。

```sh
export MRP_PLANAR_CONTAINER=nav-jazzy-check-01 MRP_PLANAR_ROOT=/check
python -m studio.point_matrix --out /tmp/fab-preflight --domain 85 --mode direct strategy --check
python -m studio.point_matrix --out /tmp/fab-points --domain 85 --mode direct strategy --site open near
python -m studio.point_matrix --out /tmp/fab-steer --domain 85 --model dual_steer --controller graceful --planner smac --site turn open near --repeat 3
```

Studio 中先选普通单点任务，再到「导航预演 → 其他组合」应用具体预设。检查局部栅格和「到站精停」开关，项目明确关闭精停时按界面提示决定是否开启。切换组合保留已有地图、雷达和安全参数。正式运行、已有保存项目和工位任务不会自动改成上述预设。
