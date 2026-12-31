# production 项目开发主文档

> 维护规则
>
> 这是 production 的唯一长期开发入口。每次有意义的代码、配置、运动契约或交付流程变更，都必须同步更新本文档的当前契约、进度、未闭环和关键基线，并在提交信息中说明文档同步。每次会话开始或上下文压缩后，先读本文档，再阅读专项文档。历史报告只用于追溯，判据以当前代码和本文档为准。

## 1. 项目现状

production 提供以 `fab_map_true` 为正式地图的移动机器人二维预演、Isaac Sim 执行、Nav2 参数编译、平台末段控制和多车验收工具。当前主流程已经把 Studio 预演、Isaac Sim 运行和正式生产签收收敛为同一条运动链路与同一套最终验收规则。

当前交付提交是本轮文档结构修正生成的最新 fast-forward 提交。远端分支是 `release/production-single-course`。本轮文档结构修正以基线 `bfb01f3` 生成，包内记录源码 target，包目录为 `dist/delta-bfb01f3-to-<target>-docs`。

## 2. 目录速查

| 目的 | 入口 |
| --- | --- |
| Studio 后端与页面 | `studio/` |
| Studio 前端 | `studio/frontend/` |
| Studio 5174 服务 | `studio/server.py`、`studio/frontend/`，启动脚本按本机环境配置 |
| 二维预演 | `tools/nav2_planar.py`、`studio/planar.py`、`studio/rehearsal.py` |
| Isaac Sim 运行 | `ros2_ws/src/mrp_bringup/mrp_bringup/trial.py` |
| 车辆模型 | `vehicle_core/model.py`、`vehicle_core/vehicle.py`、`vehicle_core/slot.py` |
| 课程与安全检查 | `vehicle_core/course.py`、`vehicle_core/routes.py` |
| Nav2 参数 | `vehicle_core/nav_config.py`、`configs/nav2/` |
| 平台末段插件 | `ros2_ws/src/mrp_terminal/` |
| 评估和证据 | `evaluation/verify.py`、`studio/planar_evidence.py`、`studio/precision_report.py` |
| 增量包 | `tools/pack_delta.py`、`docs/pack_delta.md` |
| 正式地图 | `maps/fab_map_true.yaml`、`maps/fab_map_true.pgm` |
| 正式课程 | `configs/fab-site.course.json` |
| 回归测试 | `tests/`、`studio/tests/` |

## 3. 文档入口

`docs/preview-vs-isaac-pipeline.md` 是运动流程和签收判据的专项说明。它与本文档共同构成当前规则入口。本文档记录全局状态、维护纪律、目录和基线。专项文档记录流程细节。代码是参数名称和执行顺序的最终事实源。

常用专项文档如下。

- `README.md` 负责首次使用、运行入口和正式输入说明。
- `GUIDE.md` 负责新手操作和内网迁移。
- `DEPLOY_NAV.md` 负责离线部署和 Nav2 试验场准备。
- `WORKBENCH.md` 负责 Full Kit 工作台和现场尺寸预筛。
- `DESIGN.md` 负责底盘装配与 CAD 交接。
- `SIM_TO_REAL.md` 负责仿真与实车差距分析。
- `SITE_SEARCH.md` 负责现场尺寸搜索和复核。
- `docs/pack_delta.md` 负责增量包的生成、检查、应用和回滚。
- `docs/studio/navigation-maintenance.md` 负责导航实现的日常维护边界。
- `docs/studio/preset-criteria.md` 负责预设、控制器和容差字段的解释。
- `docs/studio/readiness-review.md` 负责发布前就绪度复核。

## 4. 当前统一运动契约

### 4.1 三个载体共用一条流程

Studio 预演、Isaac Sim 运行和正式生产签收必须使用同一份任务快照、车辆模型、地图、Nav2 参数、行为树、平台控制器和最终检查。二维预演不是独立的宽松签收模式，Isaac Sim 也不是另一套到达定义。

统一流程依次执行以下阶段。

1. 固定 `fab_map_true`、车辆、起点、目标和工位计划。
2. 编译 `case.json`、Nav2 YAML、行为树和平台运行参数。
3. Nav2 负责把车辆安全送入平台交接区。
4. 平台连续末段或平台精停在捕获范围内接管。
5. 以车身中心目标和目标航向完成最终收敛。
6. 复核最终误差、停稳、净距、心跳、参数读回、碰撞和扫掠。
7. 以同一运行结果生成 `platform_passed` 和正式验收结果。

`controller_plugin`、`terminal_active`、`fine_exit`、`navigation_outcome` 和停稳窗口是证据字段。使用平台插件、连续末段或精停不会单独否决正式签收。纯原生 Nav2 直达率可以作为对比统计指标，不能作为正式通过的必要条件。

### 4.2 硬判据

| 项目 | 当前规则 |
| --- | --- |
| 精停开启时的位置误差 | 车身中心不超过 0.01 mm |
| 精停开启时的航向误差 | 不超过 0.01° |
| 精停关闭时的位置误差 | 连续末段不超过 1 mm |
| 精停关闭时的航向误差 | 连续末段不超过 1° |
| 静态净距 | 至少 100 mm |
| 平台捕获上限 | 200 mm |
| 连续停稳 | 至少 0.5 s |
| 心跳 | 不超过 250 ms |
| 安全 | 碰撞、扫掠、速度、反馈和时间回跳检查必须通过 |
| 参数 | 生成参数和运行读回必须一致 |

这些阈值由 `vehicle_core.nav_config`、`vehicle_core.course`、`trial.py` 和统一证据检查共同实现。修改其中一处时必须检查其他载体和测试。

### 4.3 精停和连续末段适用范围

工位切入和退站任务应开启精停。工位 entry、insert、settle、depart 和 exit 计划必须随任务快照传递，不能只存在于 Studio 界面状态。

连续末段只用于普通自由点的到站收敛。当前实现会根据目标类型、控制器、`arrival_profile`、`platform_continuous` 和精停开关生成选项。工位动作、车队调度和巡回任务不能通过伪造普通自由点来绕过工位安全检查。

平台交接只允许发生在 200 mm 捕获范围内。精停任务允许 Nav2 在该范围内停稳后交接，再由 `PrecisionApproach` 完成 0.01 mm 和 0.01° 判定。普通点关闭精停时，连续末段完成 1 mm 和 1° 判定。

### 4.4 坐标口径

最终目标以车身中心为统一比较口径。Nav2 的 base 参考轴、车辆控制原点和车身中心可能存在偏置，不能把未转换的 base 位姿直接与车身中心结果比较。差速车型尤其要注意控制轴与车身中心约 120 mm 的几何偏置。

精停、平台接管、预演证据和 Isaac Sim 的最终复核必须使用同一目标转换规则。目标比较、entry 几何和退站几何的字段含义需要分别保留，不能用一个字段代替全部坐标。

## 5. 参数和行为树规则

`vehicle_core.nav_config.py` 集中生成控制器、规划器、末段范围和终点检查器参数。`CAPTURE_M` 是 0.2 m。`terminal_range_m` 表示进入平台控制器的范围。`terminal_band` 表示平台接管后的精调范围，并受目标检查器容差约束。两者语义不同，修改一个时必须检查 `mrp_terminal/controller.cpp` 和对应 YAML。

`navigation_tree(settings)` 选择行为树。Graceful、RPP center budget 和平台连续末段使用各自的正式树分支。Studio 记录行为树摘要或哈希，正式参数生成必须使用同一 `formal_tree`。

`runtime.precision_stop` 只表达运行时精停意图，使 Nav2 可以在捕获区交接。它不能降低最终签收阈值，也不能绕过静态净距、停稳、心跳、碰撞或扫掠检查。

## 6. 已完成工作

截至 `bfb01f3`，已完成以下长期能力。

- Studio、Isaac Sim 和正式签收的运动契约统一。
- 车身中心目标比较统一。
- 精停任务在 200 mm 捕获区内交接，再执行平台精停。
- 普通自由点关闭精停时使用连续末段并按 1 mm/1° 验收。
- 运行参数、精停意图、entry/exit、行为树和控制器证据传递到执行快照。
- 预演参数和正式参数完成多车型、多规划器、多控制器组合对照。
- site33 到 site37 的报告、预设和历史实验数据已保留在 `docs/studio/site32–site37/` 或对应数据目录。
- 真实 Jazzy Nav2 差速 DWB 已验证开启和关闭精停的最小链路。
- 核心回归最近一次为 568 项，通过 567 项并跳过 1 项环境相关用例。
- Studio 相关回归此前为 554 项，通过 553 项并跳过 1 项环境相关用例。
- 源码和增量包已按同一提交纪律完成多次离线检查。

这些结果证明二维链路和接口契约可运行。它们不等于完整现场 USD、真实物料信号和全部物理工位的交付签收。

## 7. 已知未闭环事项

### 7.1 物理环境依赖

完整 Isaac Sim 物理场景仍需现场 USD、碰撞体、配准、真实物料回执和目标机 ROS 环境。缺少这些条件时应记录为环境条件未满足，不能改写为运动契约失败，也不能声称完成真实现场验收。

### 7.2 实验报告中的失败项

site33 到 site37 的实验记录仍包含贴近工位精停失败、部分 DWB 或 RPP 路线碰撞和局部通道限制。历史报告中出现过 186/392 和 104 等失败计数。它们是对应实验批次的结果，不能直接当作当前所有组合的全局通过率。复核时必须打开对应 `siteXX` 数据目录，确认地图、车型、控制器、参数哈希和运行版本后再引用。

### 7.3 正式运行证据

多车联合制动、每车参数读回、现场心跳域和真实物料回执仍需要目标机证据。二维自动通道记录可以作为规划证据，不能替代正式现场交通调度记录。

### 7.4 内网补丁

历史 `mrp-patch.py` 的 Base85/LZMA 载荷曾在跨机复制后损坏。当前没有可靠的完整 30 文件补丁内容，因此没有伪造恢复，也没有把未知补丁合入生产树。若重新获得补丁，先运行脚本自校验并确认文件清单，再决定是否合并。

## 8. 已踩过的坑和防回归清单

1. 不要恢复 3 mm/3° 作为当前正式判据。它属于旧报告和旧合成场流程。
2. 不要要求 Nav2 原生直接达到 0.01 mm/0.01° 才能进入精停。正确流程是在 200 mm 内停稳交接，再由精停收敛。
3. 不要用 `capture_missed` 在精停入口拦截合法的 200 mm 交接。
4. 不要把平台精停、连续末段或 `mrp_terminal` 插件作为正式签收否决理由。
5. 不要把 base 参考轴和车身中心混为同一坐标。
6. 不要把 `terminal_range` 和 `terminal_band` 当作同一参数。
7. 不要让 `site_matrix` 写死 `precision_stop=True`，结果必须来自任务快照。
8. 不要只修改 Studio 生成路径而遗漏 `rehearsal.py`、`advanced.py`、车队和工位路径。
9. 不要把工位 entry/exit 计划留在界面内存中，必须写入 case 快照。
10. 不要把 `dist` 放入增量包自身的源码差异计算中。使用 `pack_delta.py --exclude dist`。
11. 源码和对应增量包必须在同一个提交中，提交后运行 `check`、`verify-base`、`apply` 和 `verify-target`。
12. 不要触碰主工作区 `/Volumes/Eric2/Code-programs/pm` 的暂存文件或 5174 服务。
13. 不要把 `.gitignore`、Isaac Runtime 现场文件和 `.site36-*` 工作树证据意外加入交付提交。
14. 不要在补丁载荷损坏时依据猜测恢复文件。
15. 不要把旧三机台合成场当作 `fab_map_true` 现场结论。

## 9. 验证流程

代码修改后先运行语法检查和 `git diff --check`。运动契约修改至少运行 `tests/test_sim_pipeline_contract.py`、相关 `studio/tests` 和核心测试。参数生成修改需要检查差速、麦轮、正交全向和双舵，以及支持的 DWB、MPPI、RPP 和精停开关组合。

预演与 Isaac Sim 交接修改需要检查以下字段。

- 目标车身中心和航向
- `runtime.precision_stop`
- `terminal_range_m`
- `terminal_band`
- `navigation_tree`
- `entry_plan`
- `depart` 和 `precision_stop`
- `controller_plugin`
- `terminal_active`
- `fine_exit`
- 停稳窗口和心跳
- 碰撞、扫掠和静态净距

交付前运行以下命令序列。

```sh
python3 -m py_compile <changed-python-files>
git diff --check
python3 tools/pack_delta.py --exclude dist ...
(cd dist/<package> && python3 -I 00-index.txt check)
(cd dist/<package> && python3 -I 00-index.txt verify-base <base-tree>)
(cd dist/<package> && python3 -I 00-index.txt apply <base-tree> <output>)
(cd dist/<package> && python3 -I 00-index.txt verify-target <output>)
```

## 10. 关键基线和增量包

内网已知状态是已应用 d13ae56 的两片包，代码对应到 d788cc1。远端生产分支当前是本轮文档结构修正提交。下一次增量包的默认起点是实际接收端已经验证的提交，而不是聊天中记忆的提交。若内网仍在 d788cc1，先生成并应用从 d788cc1 到目标提交的包。若内网已经应用到 `1a8893d`，使用对应的 `delta-1a8893d-to-96a3e7b-src` 包，并确认最终源码树与包内目标树一致。若内网已应用到 `bfb01f3`，使用本轮 `delta-bfb01f3-to-<target>-docs` 包，并以包内 target 为准核对源码树。

包内 target 可以是排除新 dist 后的源码临时提交。最终提交加入包文件后，必须在说明中写明临时 target 与最终提交的 production tree 关系，并完成目标树验证。禁止 amend、force push 和改写已推送历史。

## 11. 会话交接清单

新会话或上下文压缩后按以下顺序恢复工作。

1. 读取本文档。
2. 运行 `git status --short` 和 `git rev-parse HEAD`。
3. 检查远端分支是否为本文档记录的基线。
4. 阅读 `docs/preview-vs-isaac-pipeline.md`。
5. 根据任务范围阅读相关代码和测试，不从历史报告推导当前判据。
6. 先运行最小回归，再扩大到 Studio 全量回归。
7. 更新本文档的当前状态和基线。
8. 检查提交只包含授权路径，并验证增量包。

## 12. 归档说明

根目录历史报告和早期 Studio 过程报告已移动到 `archive/docs-history/` 或 `docs/studio/archive/`。归档文件保留实验背景和 Git 历史，部分判据已经过时。引用归档时必须先核对当前代码和本文档。实验数据目录、CSV、JSON、图片和现场复核资料保留原位置，避免破坏脚本和报告链接。
