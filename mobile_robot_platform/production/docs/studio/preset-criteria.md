# fab_map_true 的 49 组导航预设与到位判据

基线 `afa6b00`，路径均相对 `mobile_robot_platform/production/`，行号按此基线标注。只核查 25 mm 的 `fab_map_true`、模板车身和原有 site29 记录。全程离线，没有启动 ROS、改控制器、改目标或按工位调参。

**关键结论**　四底盘的工位、单点目录各有同一组 49 个组合。两类目录中，46 个组合的 FollowPath 主插件来自 Nav2，另 3 个是平台双舵轮 NMPC。两类目录均没有默认启用通用三轴 P 或 PD。基础目录有 24 个组合，其中麦克纳姆和正交全向的 Lattice + MPPI 才默认启用三轴 P。开启“到站精停”也不会自动启用三轴插件。

**YAML 文本统计**　[逐项核对 93 条容差](site31/presets-yaml-tolerances.csv)。54 条 XY 来自 39 条 goal_checker 和 15 条 DWB FollowPath，39 条 yaw 都来自 goal_checker。

**回读范围**　site29 的 392 个预期样本有 387 份可核验节点回读，覆盖全部 49 组，5 份缺轨迹。全部 387 份与逐站复位配置匹配。带入口的工位与逐站复位有 **11 组**检查器阈值不同。这里只计配置匹配，包含运动失败的记录，不据此推断通过率、实车精度或纯原生导航成功。

- [49 行 CSV](site31/presets.csv) 按 `model,planner,controller` 唯一定位。数值用 m、rad、s，布尔值为 0/1，空白表示未写入或不适用，零则是明确数值。
- [逐组合 JSON 证据](site31/presets-evidence.json) 含地图及课程 SHA-256、计数、各模式调参、最终检查器、所有生成的 `terminal_*`、实读字段、草稿及轨迹摘要、冻结任务键和缺失站号。
- [生成器](../../studio/preset_criteria.py) 直接调用预设目录、`Draft.planar_options` 和 `nav_parameters`。不打开用户项目库，不读历史统计表。调参随任务类型解析，单点统一采用现场模板目标航向 0 rad。

**本轮修正后的统计规则**　下文配置及历史判定保留基线含义。工位 49 组均默认追加精停，单点 35 组默认开、14 组默认关。新现场任务使用 `platform_passed` 独立统计。原目标车身中心 ≤ 0.01 mm、航向 ≤ 0.01°、停稳 ≥ 0.5 s、静态净距 ≥ 100 mm、心跳 ≤ 250 ms，须同时有读回和轨迹证据。关闭精停的 3 mm / 3° 只记普通对照。缺证的历史行保留旧值，不补发平台签收。参见 [逐行异常](site31/history/README.md) 和 [本轮复测](site31/README.md)。

## 一、预设数量与 YAML 容差条目

| 底盘 | 工位 / 单点各自组合 | 基础目录 | 独立 YAML | 工位推荐 | 单点推荐 | 基础推荐 |
|---|---:|---:|---:|---|---|---|
| 差速 differential | 16 | 10 | 9 | NavFn + RPP | Hybrid + Graceful | Lattice + MPPI |
| 麦克纳姆 mecanum | 10 | 6 | 6 | NavFn + MPPI | NavFn + MPPI | Lattice + MPPI |
| 正交全向 orthogonal_omni | 10 | 6 | 6 | NavFn + MPPI | NavFn + MPPI | Lattice + MPPI |
| 双舵轮 dual_steer | 13 | 2 | 9 | NavFn + MPPI | NavFn + NMPC | Lattice + NMPC |
| 四底盘小计 | **49** | **24** | **30** | | | |

**39 份独立 YAML** 由上述 30 份加 Carter 9 份组成。Carter 只参加导出清点，未列入四底盘矩阵。导出器遍历 `navfn/smac/lattice` 和受底盘约束的 DWB、MPPI、RPP、NMPC，不导出 Graceful 或独立 `smac2d`。49 行中有 16 个 Graceful 和 3 个其他 `smac2d` 组合没有独立 YAML。导出时优先取基础目录调参，缺项用空调参，去掉局部栅格覆盖。已逐份对比生成内容和磁盘文件。

### grep 的 54 条 XY 和 39 条 yaw

**54 = 39 + 15，39 = 39 + 0。** 下表统计 `configs/nav2/*/*.yaml` 中的文本命中行。每个文件的 `goal_checker` 各有一条 XY 和一条 yaw。15 份 DWB 配置的 `FollowPath` 又各写一次 XY，所以同一份 DWB 文件能搜到两条位置容差。它们属于两个参数命名空间，不能累计成 54 个到位检查器。详见 [全部 93 条原文与行号](site31/presets-yaml-tolerances.csv)。

| 节点中的完整参数路径 | 插件 | 原文字面值 | 四底盘 | Carter | 合计 |
|---|---|---|---:|---:|---:|
| `controller_server.goal_checker.xy_goal_tolerance` | nav2_controller::StoppedGoalChecker | `1.0e-05` m | 30 | 9 | 39 |
| `controller_server.FollowPath.xy_goal_tolerance` | dwb_core::DWBLocalPlanner | `1.0e-05` m | 12 | 3 | 15 |
| `controller_server.goal_checker.yaw_goal_tolerance` | nav2_controller::StoppedGoalChecker | `0.00017453292519943296` rad | 30 | 9 | 39 |
| `controller_server.FollowPath.yaw_goal_tolerance` | 未单独写入 | — | 0 | 0 | 0 |

以 [差速 NavFn + DWB](../../configs/nav2/differential/navfn_dwb.yaml) 为例，32–35 行的检查器判定位置与朝向。39–40 行选择 DWB，62 行再向局部控制器提供同一位置半径。前者用于到位判定，后者是控制器内部的 XY 参数。每个底盘的 NavFn、Smac、Lattice 各有一份 DWB 导出，共 5 × 3 = 15。所有 XY 字面值换算为 0.01 mm，所有 yaw 字面值换算为 0.01°。独立 YAML 的文本统计与 Studio 按任务生成的动态阈值分列。

生成源见 `vehicle_core/nav_config.py:1213–1228,1272–1280`。检查器和 DWB 都取扣除预留后的 `arrival['goal_xy_m']`，yaw 只写入检查器。审计器 `studio/preset_criteria.py:270–293` 在导出器与磁盘内容一致后逐行定位所属插件。可独立统计原文。

```sh
grep -hE '^[[:space:]]+(xy|yaw)_goal_tolerance:' configs/nav2/*/*.yaml | sort | uniq -c
```

目录来源见 `vehicle_core/nav_config.py:61–77,90–180,187–275,278–324`、`vehicle_core/export_nav2.py:15–49`、`studio/tests/test_site_map.py:46–53`。全向底盘的 `smac` 通常是 Smac 2D，配 Graceful 时改用 Hybrid。差速的 `smac` 是 Hybrid。`smac2d` 始终是 2D。Lattice 的差速与双舵轮用 diff 基元，另两车用 omni 基元，见 `vehicle_core/nav_config.py:42–58,646–714`。

## 二、49 行速查

下表为生成后的 **goal_checker 位置 mm / 航向 rad**，与 CSV 的位置单位相差 1000 倍。为便于阅读，表内用 **严** 表示 0.01 mm / 0.01°（约 0.000174533 rad），**点** 表示 3 mm / 3°（约 0.052359878 rad）。两种记号在本表只说明检查器的数值。最后的车身中心验收另见第五节。

- **工位** 对应 `station_*`。工位预设、精停开、存在入口，统一给定 `entry_mm=250` 触发入口预算。此处只算参数，不声称实际切入距离或路径可行。机器工位 `station=True` 不允许 200 mm 主动取消。
- **复位** 对应 `reset_*`。site29 通过脚本显式应用工位预设，八个独立 `goal_center_map`，精停开，无路线、无入口、`station=False`。表内是生成值，`observed_*` 是独立核对的同组实读。末列为匹配数 / 8。
- **单点** 对应 `point_*`，按目录建议的精停开关计算。35 组建议开，14 组建议关。另列 `point_on_*` 和 `point_off_*` 供切换对比。界面应用组合会保留当前精停开关，不会强制改成目录建议。
- **基础** 对应 `base_*`，取 `strategy_catalog` 在现场栅格下的调参，不叠加二维任务默认值。空缺用 — 表示。`bare_*` 是对同一组合不给调参时生成的值，不能据此补造基础预设。`base_strategies` 另指四个 Graceful 模板。
- **原生与平台分栏**　`station/point/base` 各有互斥的 `*_nav2_main_plugin` 和 `*_platform_main_plugin`。下表把工位和单点共用的主插件分栏，Nav2 列只列官方主插件，平台列只列自研主插件。备用 MPPI 单列在 `*_cruise_plugin`，平台评分器另列在 `*_axis_critic`，均不重复计作主插件。
- **基础末段** 列示基础目录的自研末段模式。关表示未装载平台末段主插件，仍可能有平台直道评分器或追加精停。P 专指 `OmniController` 三轴比例控制。表内各项按程序生成，完整插件名、停速值、预留及附加开关在 CSV。

| 底盘 | 规划器 | Nav2 主控 | 平台主控 | 工位 | 复位 | 单点 | 精停建议 | 基础 | 基础末段 | 回读 |
|---|---|---|---|---:|---:|---:|:---:|---:|---|---:|
| 差速 | lattice | dwb | — | 50 / 0.009 | 50 / 0.08 | 100 / 0.15 | 开 | — | — | 8/8 |
| 差速 | lattice | graceful | — | 50 / 0.009 | 严 | 80 / 0.12 | 开 | — | — | 8/8 |
| 差速 | lattice | mppi | — | 50 / 0.08 | 50 / 0.08 | 100 / 0.15 | 开 | 严 | 关 | 8/8 |
| 差速 | lattice | rpp | — | 50 / 0.08 | 50 / 0.08 | 100 / 0.15 | 开 | — | — | 8/8 |
| 差速 | navfn | dwb | — | 50 / 0.08 | 50 / 0.08 | 100 / 0.15 | 开 | 严 | 关 | 8/8 |
| 差速 | navfn | graceful | — | 0.005 / 0.00001 | 0.005 / 0.00001 | 0.005 / 0.00001 | 关 | — | — | 8/8 |
| 差速 | navfn | mppi | — | 50 / 0.08 | 50 / 0.08 | 100 / 0.15 | 开 | 严 | 关 | 8/8 |
| 差速 | navfn | rpp | — | 50 / 0.08 | 50 / 0.08 | 100 / 0.15 | 开 | 严 | 关 | 8/8 |
| 差速 | smac | dwb | — | 50 / 0.08 | 50 / 0.08 | 100 / 0.15 | 开 | 严 | 关 | 8/8 |
| 差速 | smac | graceful | — | 0.005 / 0.00004 | 0.005 / 0.00004 | 0.005 / 0.00004 | 关 | 0.005 / 0.00004 | 关 | 8/8 |
| 差速 | smac | mppi | — | 50 / 0.08 | 50 / 0.08 | 100 / 0.15 | 开 | 严 | 关 | 8/8 |
| 差速 | smac | rpp | — | 50 / 0.08 | 50 / 0.08 | 100 / 0.15 | 开 | 严 | 关 | 8/8 |
| 差速 | smac2d | dwb | — | 14 / 0.08 | 50 / 0.08 | 100 / 0.15 | 开 | — | — | 8/8 |
| 差速 | smac2d | graceful | — | 14 / 0.08 | 严 | 44 / 0.12 | 开 | — | — | 8/8 |
| 差速 | smac2d | mppi | — | 50 / 0.08 | 50 / 0.08 | 100 / 0.15 | 开 | 严 | 关 | 7/8 |
| 差速 | smac2d | rpp | — | 30 / 0.08 | 30 / 0.08 | 100 / 0.15 | 开 | 严 | 关 | 8/8 |
| 麦克纳姆 | lattice | dwb | — | 50 / 0.08 | 50 / 0.08 | 80 / 0.12 | 开 | — | — | 8/8 |
| 麦克纳姆 | lattice | graceful | — | 50 / 0.08 | 严 | 80 / 0.12 | 开 | — | — | 7/8 |
| 麦克纳姆 | lattice | mppi | — | 50 / 0.05 | 50 / 0.05 | 80 / 0.12 | 开 | 严 | P | 6/8 |
| 麦克纳姆 | navfn | dwb | — | 50 / 0.08 | 50 / 0.08 | 80 / 0.12 | 开 | 严 | 关 | 8/8 |
| 麦克纳姆 | navfn | graceful | — | 0.005 / 0.00004 | 0.005 / 0.00004 | 0.005 / 0.00004 | 关 | — | — | 8/8 |
| 麦克纳姆 | navfn | mppi | — | 50 / 0.08 | 50 / 0.08 | 80 / 0.12 | 开 | 严 | 关 | 8/8 |
| 麦克纳姆 | smac | dwb | — | 14 / 0.08 | 50 / 0.08 | 44 / 0.12 | 开 | 严 | 关 | 8/8 |
| 麦克纳姆 | smac | graceful | — | 0.005 / 0.00004 | 0.005 / 0.00004 | 0.005 / 0.00004 | 关 | 0.005 / 0.00004 | 关 | 8/8 |
| 麦克纳姆 | smac | mppi | — | 50 / 0.08 | 50 / 0.08 | 80 / 0.12 | 开 | 严 | 关 | 8/8 |
| 麦克纳姆 | smac2d | graceful | — | 0.005 / 0.00004 | 0.005 / 0.00004 | 0.005 / 0.00004 | 关 | — | — | 8/8 |
| 正交全向 | lattice | dwb | — | 50 / 0.08 | 50 / 0.08 | 80 / 0.12 | 开 | — | — | 8/8 |
| 正交全向 | lattice | graceful | — | 50 / 0.08 | 严 | 80 / 0.12 | 开 | — | — | 8/8 |
| 正交全向 | lattice | mppi | — | 50 / 0.05 | 50 / 0.05 | 80 / 0.12 | 开 | 严 | P | 8/8 |
| 正交全向 | navfn | dwb | — | 50 / 0.08 | 50 / 0.08 | 80 / 0.12 | 开 | 严 | 关 | 8/8 |
| 正交全向 | navfn | graceful | — | 0.005 / 0.00004 | 0.005 / 0.00004 | 0.005 / 0.00004 | 关 | — | — | 8/8 |
| 正交全向 | navfn | mppi | — | 50 / 0.08 | 50 / 0.08 | 80 / 0.12 | 开 | 严 | 关 | 8/8 |
| 正交全向 | smac | dwb | — | 14 / 0.08 | 50 / 0.08 | 44 / 0.12 | 开 | 严 | 关 | 8/8 |
| 正交全向 | smac | graceful | — | 0.005 / 0.00004 | 0.005 / 0.00004 | 0.005 / 0.00004 | 关 | 0.005 / 0.00004 | 关 | 8/8 |
| 正交全向 | smac | mppi | — | 50 / 0.08 | 50 / 0.08 | 80 / 0.12 | 开 | 严 | 关 | 8/8 |
| 正交全向 | smac2d | graceful | — | 0.005 / 0.00004 | 0.005 / 0.00004 | 0.005 / 0.00004 | 关 | — | — | 8/8 |
| 双舵轮 | lattice | dwb | — | 50 / 0.009 | 50 / 0.08 | 80 / 0.12 | 开 | — | — | 8/8 |
| 双舵轮 | lattice | graceful | — | 50 / 0.009 | 严 | 80 / 0.12 | 开 | — | — | 8/8 |
| 双舵轮 | lattice | mppi | — | 50 / 0.08 | 50 / 0.08 | 80 / 0.12 | 开 | — | — | 8/8 |
| 双舵轮 | lattice | — | NMPC | 点 | 点 | 点 | 关 | 严 | NMPC | 8/8 |
| 双舵轮 | navfn | dwb | — | 50 / 0.08 | 50 / 0.08 | 80 / 0.12 | 开 | — | — | 8/8 |
| 双舵轮 | navfn | graceful | — | 0.005 / 0.00004 | 0.005 / 0.00004 | 0.005 / 0.00004 | 关 | — | — | 8/8 |
| 双舵轮 | navfn | mppi | — | 50 / 0.08 | 50 / 0.08 | 80 / 0.12 | 开 | — | — | 7/8 |
| 双舵轮 | navfn | — | NMPC | 点 | 点 | 点 | 关 | — | — | 8/8 |
| 双舵轮 | smac | dwb | — | 14 / 0.08 | 50 / 0.08 | 44 / 0.12 | 开 | — | — | 8/8 |
| 双舵轮 | smac | graceful | — | 0.005 / 0.00004 | 0.005 / 0.00004 | 0.005 / 0.00004 | 关 | 0.005 / 0.00004 | 关 | 8/8 |
| 双舵轮 | smac | mppi | — | 50 / 0.08 | 50 / 0.08 | 80 / 0.12 | 开 | — | — | 8/8 |
| 双舵轮 | smac | — | NMPC | 点 | 点 | 点 | 关 | — | — | 8/8 |
| 双舵轮 | smac2d | graceful | — | 0.005 / 0.00004 | 0.005 / 0.00004 | 0.005 / 0.00004 | 关 | — | — | 8/8 |

界面选择顺序见 `studio/frontend/src/Workspace.tsx:77–99,239–241,270–290,396–430`。单车有站点且不处于独立单点时，显式入口、巡回或绑定机器才选工位目录。巡回指多站、回家或多周期。仅有一批自由停车点时自动选择可能落到基础目录。site29 脚本直接调用工位目录，见 `studio/site_matrix.py:28–63`、`studio/scenes.py:186–207`、`studio/rehearsal.py:213–261`。没有显式精停开关时，普通分段按机器工位或入口自动决定，Graceful 在编译时另按是否有入口决定，见 `studio/planar.py:294–301`、`studio/rehearsal.py:203–212`。

## 三、谁在控制，哪些参数真的有效

结合 `FollowPath.plugin`、`cruise_plugin`、`critics` 和执行分支判别。只看参数面板标题、配置字段存在与否或类的父接口都会误判。

| 层次 | 来源及默认行为 | 实现依据 |
|---|---|---|
| 全局规划 | Nav2 的 NavFn、Smac Hybrid、Smac 2D、Smac Lattice。平台负责选择插件、运动基元和调参 | `vehicle_core/nav_config.py:646–714` |
| 局部主插件 | DWB、MPPI、RPP、Graceful 为 Nav2 官方控制器。Graceful 在此平台只供二维预演。三种 `mrp_terminal::` 控制器均由平台实现，接入 `nav2_core::Controller` | `vehicle_core/nav_config.py:477–488,898–946,1044–1051,1218–1228`、`vehicle_core/course.py:625–630` |
| 直道评分 | 工位和单点各有 21 组启用自研评分。9 个 DWB 用 MrpAxis，9 个 MPPI 和 3 个 NMPC 的备用 MPPI 用 MrpAxisCritic。NMPC 主求解器单独用直道方向修正参考航向 | `vehicle_core/nav_config.py:608–616,1290–1311`、`ros2_ws/src/mrp_terminal/axis_critics.cpp:6–69`、`controller.cpp:361–379` |
| 连续末段 | 显式 `terminal_range_m>0` 可包装原巡航插件。差速选 Controller，全向选 OmniController，双舵轮选 NmpcController。独立选择 NMPC 也会直接生成自研插件 | `vehicle_core/nav_config.py:1087–1105,1338–1370` |
| 到位检查 | Nav2 的 `nav2_controller::StoppedGoalChecker` 按生成阈值判路径末端。平台在动作返回、停稳、交接和最终中心验收时另检查 | `vehicle_core/nav_config.py:1213–1218,1272–1280`、`tools/planar_matrix.py:264–372` |
| 追加精停 | 平台二维独立控制阶段，使用车身与轮组模型、接近或插入动作、静态净距和停稳检查 | `tools/planar_field.py:147–179,260–320`、`vehicle_core/drive.py:218–255,469–478` |

**插件归属的直接证据。** 以下 C++、XML 路径均在 `ros2_ws/src/mrp_terminal/`。`package.xml:3–15` 标为 MRP 维护、Proprietary。`CMakeLists.txt:10–23` 编译本地共享库并导出插件说明，`plugins.xml:1–11` 注册三个控制器，`controller.cpp:398–400` 导出三个类。`dwb_critics.xml`、`mppi_critics.xml` 将评分器映射到本地实现。可确认平台实现归属，不能据此认定具体个人作者。

### 通用末段与三轴

- `terminal_range_m` 通用默认值为 0，纵向、横向、航向增益分别为 0.8、0.8、4，横速编辑默认 0.5 m/s，阻尼为 0。仅填写增益不会启用末段。显式开启要求停速检查、范围大于 XY 阈值、NavFn 不改用路径末段航向，禁止叠加路径预留。Graceful 禁止该包装，双舵轮 NMPC 禁止禁横移模式。生成时横向增益可跟随纵向增益，横速受底盘上限约束。字段定义和来源见 `vehicle_core/nav_config.py:499–521,568–575,1124–1133,1338–1370`。
- 差速 `Controller` 仅在距离 ≤ 范围、目标坐标系纵向余量 d > 0、横偏绝对值 ≤ d、航向差绝对值 < π/2、前进速度 v ≥ 0 且 v²/(2a) + 0.1v < d 时接管。否则继续巡航。接管后跟踪非线性横偏参考。见 `controller.cpp:118–185`。
- 三轴要求 `OmniController` **且** `terminal_lateral=true`。距路径尾点 ≤ 0.85 m 时两组基础推荐从 MPPI 切入。车体系纵向、横向与航向分别按 `clamp(kp × 误差 − kd × 实测速度)` 限幅，距离 ≤ 一半 `terminal_band` 后不再给平移。阻尼 0 对应 P，正阻尼才有速度反馈。见 `controller.cpp:90–99,140–165,186`、`control_utils.hpp:10–13`。单点目录主动清空全向 Lattice + MPPI 的基础末段包，工位目录从单点派生，见 `vehicle_core/nav_config.py:85–95,202–206,278–284`。直道评分中的 axis 与这里的三轴位姿控制含义不同。

### 双舵轮 NMPC

**全程求解，满足两个条件才精调。** 三种规划器均生成 `mrp_terminal::NmpcController`，即使调参中没有 `terminal_range_m`。生成值 `terminal_range=0.85 m` 由基类读取，子类覆盖了速度计算，实际切换不使用该范围。路径投影弧长进度加前视距离 ≥ 总弧长，且到末端距离 **严格小于** `terminal_fine_switch=0.25 m` 时进入低速精调。恰好 250 mm 仍走求解分支。见 `control_utils.hpp:57–89`、`controller.cpp:263–309,323–356`。

| 参数或行为 | 生成及执行值 |
|---|---|
| `terminal_nmpc_lookahead`、`terminal_fine_switch` | 平台写入 0.45 m、0.25 m。C++ 缺参回退为 0.65 m、0.08 m。site29 三组均实读前一对 |
| 预测及舵轮 | 30 步 × 0.05 s，每轮 96 样本，2 轮。舵轮位置、转角、角速率、轮径及轮速限制由车模生成。求解器见 `nmpc.hpp:43–82,113–175` |
| `terminal_band` | 跟随生成后检查器 XY。工位、复位、单点均 0.003 m，基础 Lattice + NMPC 为 0.00001 m。精调在距离大于 max(1e−6, band) 且角速率绝对值 ≤ 1e−6 时平移。进入带内、平移速度 ≤ 1e−6 且航向差绝对值 > max(1e−5, band/2) 时转向。此内部判断与检查器 yaw 分开 |
| 横移和阻尼 | NMPC 能横移。基类声明 `terminal_damping=0`，实读存在，生成参数未写该项。NMPC 覆写分支不用通用三轴增益、阻尼或 `terminal_lateral_speed`，使用 `terminal_lateral_limit` 等约束 |
| 备用控制 | 主控制候选未通过运动检查时尝试官方 MPPI，重新限速并检查。实测速度的制动检查失败不会触发这个回退。见 `controller.cpp:389–394`、`control_utils.hpp:29–44` |

生成依据为 `vehicle_core/nav_config.py:875–895,932–945,1366–1370`。字段启用说明见 `studio/nav_review.py:91–103`、`studio/nav_inventory.py:65–76`。site29 的 24 份 NMPC 回读中，按 `tools/planar_matrix.py:251–258` 统计有效遥测，模式 0 求解 11,494 帧，模式 1 精调 2,493 帧，模式 2 备用控制 763 帧。帧数不能换算成任务数。

**原生成功另行判定。** `follow_owner=Nav2` 只标明主插件来源。按 `tools/planar_matrix.py:183–217`，`native_target_passed` 还要求插件匹配、动作自然成功、导航与停稳及中心验收通过，无接管、入口、追加精停、平台评分、补线、改航向、末段采样、制动干预、限速、驱动扰动或绕行等。即使主插件来自 Nav2，site29 的追加精停结果也不能标作原生到达。

## 四、检查器到底使用什么值

**三个位置各有判据。** FollowPath 检查的是路径末端对应的底盘参考点。动作自然成功时，平台还对原始导航目标或入口的底盘参考点复核。精停结束再按未修改的最终目标检查车身中心。差速车中心相对底盘参考点偏移 −0.12 m，原地转向也可能改变中心位置。

1. 先按 `Draft.arrival_defaults` 注入任务值，再由项目显式值覆盖，最后处理单点精停和进场实验。没有任何覆盖时，生成器默认 0.00001 m / 0.01°。所有 49 组均启用 StoppedGoalChecker，`stateful=false`。通常停速阈值为 0.03 m/s、0.05 rad/s，Graceful 为 0.000001 m/s、0.05 rad/s，工位与单点中的差速 MPPI 为 0.01 m/s、0.02 rad/s。关闭 `goal_stopped` 才会保留 SimpleGoalChecker 和 `stateful=true`。停速阈值不能代替连续零速验收。
2. 以十进制分别扣除 `path_xy_reserve_m`、`path_yaw_reserve_rad`。工位差速 Smac 2D + RPP 从 50 mm 扣 20 mm，节点实用 **30 mm / 0.08 rad**。两种固定轮全向 Lattice + MPPI 从 0.08 rad 扣 0.03 rad，节点实用 **50 mm / 0.05 rad**。这些预留在复位时也存在。DWB 同步写 `FollowPath.xy_goal_tolerance`。空白的 `follow_yaw_rad` 表示没有单独写这个键，实际 yaw 见 `checker_yaw_rad`。全局规划器的 `GridBased.tolerance` 属于另一层。
3. 带入口时，符合条件的 Graceful 和 DWB 会自动预留。Smac 2D 按 25 mm 栅格对角线向上取整为 36 mm，50 mm 剩 14 mm，单点 80 mm 剩 44 mm。非单点 Lattice 取最大相邻航向间距的一半向上取整到毫弧度，diff 基元预留 0.071 rad，剩 0.009 rad。只有预留小于请求值减 0.001 且未显式给出相应预留才写入。单点 Lattice 按目标航向与最近基元的差值计算，统一模板航向 0 时为零。未进入 `handoff_budget` 的分支不自动扣除。
4. **RPP 默认不折半**。只有选 RPP 且显式 `rpp_center_budget=1`、启用停速检查、中心偏移量 r 非零时，取 h = 请求 XY / 2，节点 XY = h，yaw = min(请求 yaw, floor(h / r × 10⁶) / 10⁶)。不能与路径预留叠加。差速 3 mm / 3° 试算得到 1.5 mm / 0.0125 rad。`NATIVE_RPP_TURN` 试验从 0.01 mm / 0.01° 得到 **0.005 mm / 0.000041 rad**，单列在 `optional_rpp_turn_*`，没有应用于默认组合。它是平台对原生插件的预算分配。
5. 自然成功时，动作返回帧和停稳末帧均核对原目标。每轴有路径预留时用扣减前请求值，其他情况取请求和实际检查器的较小值。NMPC、显式末段控制及开启中心预算的 RPP 还要检查车身中心和航向。精停不能替自然成功路径补救已越界的交接。

可追溯到 `studio/projects.py:189–270,314–320`、`vehicle_core/nav_config.py:438–451,522–535,1118–1133,1215–1228,1272–1280,1321–1337`、`tools/planar_matrix.py:264–344`。CSV 的 `requested_*` 已包含任务默认值，`reserve_*` 为扣减量，`checker_*` 为节点最终值。生成器的编辑默认值与任务最终值在 JSON 中分开。

## 五、15 mm、200 mm 与最终验收

### 15 mm / 0.025 rad 是显式进场实验

限单车、单点、差速、`smac + graceful`，无路线或既有入口，不与 `align_before_goal` 或 `link_grid_goal` 叠加。原配置须为 360 个航向分区、前进模式和最终原地转向均为 1、XY 为 0.000005 m、yaw 为 0.00004 rad，且无路径预留、平台末段或 RPP 中心预算。**同时开启精停** 后才有以下两种 15 mm 交接。

- `hybrid_approach=handoff` 保持目标朝向，底盘参考点 XY ≤ 15 mm 且航向误差绝对值 ≤ 0.025 rad（约 1.432°）。生成 `strict_handoff=true`，禁用 200 mm 主动取消。
- `hybrid_approach=turn` 必须先找到扫掠可行的 `turn-v1` 入口，上述两项检查用于该入口。此入口不在主动取消白名单。精停再回到原始目的位姿。

精停开启的 `corridor` 使用默认交接预算，差速 Hybrid 为 100 mm / 0.15 rad。精停关闭的 `turn` 或 `corridor` 采用 1 mm / 0.001 rad，关闭时 `handoff` 会被拒绝。`reserve` 是关闭精停时的另一试验。未选实验的原装单点 Hybrid + Graceful 在开启精停、除地图和安全字段外调参完整匹配预设时，自动改用 3 mm / 3° 交接，最终仍按精停标准。见 `studio/projects.py:255–312`、`studio/rehearsal.py:177–188,271–280,318–345`、`studio/point_goals.py:219–223`。

### 200 mm 只是允许尝试主动取消的捕获范围

常规路径是 FollowPath 自然成功并停稳。另一条路径要求下列条件全部成立。CSV 的 `near_eligible` 只表示具备静态资格，不能推断实际取消。工位列按机器工位计算，逐站复位和普通单点列按自由目标计算。

1. 地图项目的最终目标段，执行方式 `planner_controller`、验收契约 `independent-v1`，运行精停且冻结的 `precision_stop` 明确为 true，无 `strict_handoff`、无普通单点到达档。若有车队预约，必须为协议 2、已获最后目标路线且保持占用。要求 `station is False`，没有入口或入口为 `normal/point_axis`，控制器为 Graceful、DWB、MPPI 或 RPP，未设正的 `terminal_range_m`，未开 RPP 中心预算。绑定机台、NMPC、turn-v1、corridor-v1 都不满足。
2. 动作正在执行，当前段三路速度链都有新数据，无监控拦截，探测间隔至少 0.05 s。跟踪已达 1.6 s，车身中心到本段目标中心 ≤ 200 mm，且底盘位置和航向尚未同时进入检查器范围。最近 0.25 s 采样有效，指令年龄在 [0,0.2) s 且来自本段，平移速度 ≤ 0.12 m/s、角速率绝对值 ≤ 0.3 rad/s。
3. 两个连续 0.8 s 窗口比较中心、底盘和航向的最佳误差。正常收敛时不取消。进展阈值取旧误差的 2%，位置下限 1 μm、上限 1 mm，航向下限 0.00001 rad、上限 0.5°。若两个位置误差均恶化超过 1 mm 且较 0.25 s 前继续增大，只可走末端越过分支。已在 XY 带内且航向改善超过 0.5° 也不打断。
4. 路径至少两点，末端距目标 XY ≤ 50 mm。投影已前进 ≥ 20 mm，余长 ≤ 200 mm，通常偏离 ≤ 50 mm。仅当已投影到终点、处于停滞或越过状态、偏离和底盘距目标均 ≤ 200 mm，才允许扩大偏离范围。停滞要求最近窗口速度 ≤ 0.002 m/s、角速率绝对值 ≤ 0.02 rad/s。起步点距路径起点 ≤ 80 mm，实际路程 ≥ max(20 mm, 投影进度的 80%)，净位移 ≥ 20 mm。
5. 通过制动扫掠和后续接近可达性检查后，只取消同一执行中目标。样本距请求 ≤ 0.250 s，须在原期限和取消后 2 s 内取得匹配目标 ID 的确认、状态 5 和错误码 0。自然成功抢先返回则回到普通检查。停车后中心仍须在 200 mm 内，连续静止 ≥ 0.5 s，再从实停姿态预演精停、核对扫掠和原目标收敛，峰值距离不超过起始距离加 0.01 mm。主动取消记录的 `nav2_action_succeeded` 与 `navigation_passed` 均为 false。

源码见 `vehicle_core/course.py:21–25`、`tools/nav2_planar.py:54–94,1023–1065,1144–1152,1191–1218`、`tools/planar_handoff.py:15–19,27–127,130–192,195–303`、`tools/planar_matrix.py:294–344`。自动入口选择还会把 200 mm 用于筛除过短的导航段，见 `studio/point_goals.py:282–302`。这个距离与 NMPC 的 250 mm 内部精调开关、工位首选入口长度分别判断。

### 最终目标不变

| 任务 | 最终车身中心及航向 | 额外条件 |
|---|---|---|
| 二维普通单点，精停关闭 | ≤ 3 mm、≤ 3° | 仅 `point-3mm-v1`，单车、无路线、独立目标或无站点，不能有入口或机器工位。仍须通过实际检查器 |
| 二维精停、切入或工位 | **≤ 0.01 mm、≤ 0.01°** | 独立验原目标。精停的 60 Hz 静止窗口含首尾共 31 帧。必要时先到入口再插入 |
| fab_map_true 正式运行 | **≤ 0.01 mm、≤ 0.01°** | 不能继承二维普通单点档、追加精停、近点取消或 Graceful 实验 |

固定静态净距及局部、全局代价地图外扩均为 **0.100 m**。二维项目连续停稳 **0.5 s**，心跳间隔上限 **0.250 s**。生成与核验未降低任何门槛。参见 `vehicle_core/nav_config.py:11–17,463–474`、`vehicle_core/course.py:597,625–652`、`tools/planar_field.py:8–11,147–179,193–197,260–320`、`tools/nav2_planar.py:414–415,1215–1219,1360–1362`、`tools/planar_matrix.py:347–372`。

## 六、回读证据与复现

`/tmp/mrp-site29/matrix/` 中每组的 `<model>-<planner>-<controller>-draft.json` 对应 A1、A2、A3、B1、B3、C1、C2、C3。生成器按八个原始目标、车辆配置、站点标记、压缩地图和导航指纹重建冻结任务键，核对每个 `.result`、现存轨迹的目标和身份。读取 `navigation_readback.observed`，用 `generated_keys` 重建实际节点参数指纹，比对检查器、所有生成键、插件及运动基元。还检查了额外声明的末段字段。二维执行未启动的 BT、行为及路径平滑服务器不在实读范围内。参见 `studio/preset_criteria.py:168–260`、`studio/planar_evidence.py:13–43`、`vehicle_core/nav_config.py:949–975`、`ros2_ws/src/mrp_bringup/mrp_bringup/nav_audit.py:6–44`。

| 底盘 | 匹配 / 预期 | 缺失轨迹，仅有失败记录 | 记录中 near_handoff.passed 为真 |
|---|---:|---|---:|
| 差速 | 127 / 128 | smac2d + mppi 的 A2 | 12 |
| 麦克纳姆 | 77 / 80 | lattice + graceful 的 A3，lattice + mppi 的 A2、B1 | 6 |
| 正交全向 | 80 / 80 | 无 | 6 |
| 双舵轮 | 103 / 104 | navfn + mppi 的 A2 | 24 |
| 合计 | **387 / 392** | **5 份未补值** | **48** |

另按原轨迹分栏统计，`site29_native_target_recorded` 计 `native_target_passed=true`，合计 **0**。这里的任务明确启用了追加精停，因此不能据此评价原生插件单独运行的能力。`site29_platform_precision_recorded` 计平台精停阶段 `precision.passed=true`，合计 **263**。这两列是既有记录中的标记数，不能当作重新执行的统一验收结果。48 是原轨迹中的交接标记计数。本审计核验配置回读和来源，没有重跑运动、重判所有交接轨迹或把该标记视为最终验收通过。普通单点、带入口的工位和基础目录均为离线生成值，site29 回读只对应复位列。

在 production 根目录复现。未提供原始矩阵时，第一条命令仍可独立输出 49 行配置，不会填充回读列。完整复核要求保留原始矩阵。将 `--check` 换为 `--write` 只会重建同目录的三份 presets 证据文件。

```sh
export PYTHONPATH="$PWD" TMPDIR=/tmp/mrp-stage31/presets
mkdir -p "$TMPDIR"
"$HOME/.mrp/studio-venv/bin/python" -B -m studio.preset_criteria > "$TMPDIR/generated.csv"
"$HOME/.mrp/studio-venv/bin/python" -B -m studio.preset_criteria --matrix /tmp/mrp-site29/matrix --check
"$HOME/.mrp/studio-venv/bin/python" -B -m vehicle_core.export_nav2 --check
"$HOME/.mrp/studio-venv/bin/python" -B -m unittest -v \
  studio.tests.test_preset_criteria \
  studio.tests.test_planar_evidence.PlanarEvidence.test_handoff_uses_base_but_final_acceptance_requires_centre \
  studio.tests.test_planar_evidence.PlanarEvidence.test_project_cannot_relax_final_limits_or_omit_nmpc_mode_evidence \
  studio.tests.test_planar_evidence.PlanarEvidence.test_precision_stage_cannot_use_relaxed_project_tolerance
```

[新增测试](../../studio/tests/test_preset_criteria.py) 覆盖枚举和导出、93 条 YAML 命中归属、原生与平台主插件分栏、插件归属、三轴开关、入口预留、RPP 分配、最终精度、15 mm 交接条件、200 mm 资格、回读篡改和已发布证据一致性。上述 12 项加 3 项已有验收测试均通过。共享工作区的相关依赖另按 `afa6b00` 原文在内存中复核，两份 CSV 和 JSON 与交付内容逐字节一致。
