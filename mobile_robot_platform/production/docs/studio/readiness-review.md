# 多车与系统就绪度专项审计

2026-12-28 20:30（上海）· `production/` · 分支 `release/production-single-course` · 基线 `4006e14`

**二维预演能运行，尚不满足现场验收。** 新图末轮双车交叉和四车预设混跑通过，另外两批有车辆未到位。[现场图补丁、实测和发布核验](site-map-review.md)列出了明确的测试范围和证据。下文保留合成场历史基线，便于区分版本变化。

历史 25 辆次的冻结配置用当前生成器重建，25 辆次都会在启动前被配置一致性检查拦截。正式路径还拒绝了历史四车型混跑中使用的 Graceful 控制器。

初审依据为打包前工作树，包含基线后的未提交修改。多人并行编辑，行号作定位提示，以函数名和文中条件为准。正式预检修复及复测见 P1-1 和第 6 节。新图结论与历史记录分别统计。

**分级**　P0 阻断对应的发布或验收结论，包含缺实测证据的情况。P1 表示可导致错误预检、误判或任务中断的缺口。P2 表示操作与诊断限制。下文列出放行条件，末节汇总本次已执行的核验。

## 1. 先区分三条运行路径

| 路径 | 实际执行与适用边界 | 代码入口 |
|---|---|---|
| 全队二维预演 | 每车独立命名空间和 Nav2 节点，共用时钟和世界步进。调用 ComputePathToPose、FollowPath，执行速度链、合成扫描、同伴包络与轮组运动学。map 到 odom 为恒等变换。 | `studio/rehearsal.py:50–99`、`tools/planar_fleet.py:69–175`、`tools/check_nav2_jazzy.py:82–166`、`tools/nav2_planar.py::participant` |
| 正式车队与巡回 | Studio 可准备 2–9 车，点到点、分轮 mission、异步 patrol 按配置分流。Kit 挂载后由 station 调度 ROS，正式导航走 NavigateToPose 和行为树。运行中有交通区、退让、扫掠和制动检查。9 是输入上限，未证明九车吞吐量。 | `studio/advanced.py::Fleet`、`vehicle_core/routes.py:63–92,125–154`、`vehicle_core/station.py::dispatch`、`isaac_runtime/run.py:400–466`、`ros2_ws/src/mrp_bringup/mrp_bringup/trial.py:115–139,249–333` |
| Isaac 运动学与物理驱动 | 运动学分支设置车轮和车体位姿。物理分支写关节目标、回读刚体和轮速。能打开 USD、能播放画面、通过动力学台架，均不能单独证明 Nav2 联合闭环。 | `vehicle_core/physics.py:9–10`、`isaac_runtime/run.py:104–127,215–244`、`studio/preflight.py::inspect_run`、`studio/bridge.py::KitBridge.command` |

## 2. 历史 fleet-audit 复核

核对了[原报告](archive/fleet-audit.md)、[逐车 CSV](fleet-audit-gt25.csv)、[证据 ZIP](../../dist/fleet-evidence-gt25.zip)及其摘要。ZIP 的 SHA-256 为 `ba04dbf5a7f368cf5348186bd946241e445eb31d7afeec9ecc4bef723ad0b171`，40 个条目 CRC 无误。10 批各有草稿、冻结项目、联合轨迹和退出码，均为协议 2。按冻结项目重算有 9 个不同的 `project_key`，09、10 同输入，10 是重复验证。

| 核查项 | 复核结果及限制 |
|---|---|
| 样本与失败 | 合成 FAB、25 mm 栅格、静态净距 100 mm、车间净距 50 mm，25 辆次均未注入扫描扰动。整批 9/10 通过，逐车 23/25 通过。01 退出码 1，robot02 报 FollowPath 105、status 6，robot01 联动中止。其余九批退出码 0。 |
| 开关与精度 | 开启全队精停 8 批 21/21，13 次修正、8 次只确认停稳，共 5,126 帧。关闭时 01 失败，03 两车通过。01 到 02 的 DWB 判据同时从 0.01 mm / 0.01° 变为 100 mm / 8.594367°，02 两车导航停稳中心误差约 98.27、99.16 mm。不能把全部改善归因于同一判据下的精停开关。 |
| 判据与原生性 | 全队按每辆车最终中心 ≤ 0.01 mm、航向 ≤ 0.01°、停稳 ≥ 0.5 s 核验。通过行最大值 0.00999279 mm、0.00997948°，最长采样间隔 76.851 ms，低于 250 ms 上限。25 条均为 `planner_controller`，其中 10 条 `strict_navigation_passed` 为真，均有末段采样，**纯原生直达标志 `native_target_passed` 为真的有 0 条**。真实节点与平台辅助可同时存在。判定见 `tools/planar_matrix.py::runtime_evidence`。 |
| 路权与制动 | 04 车 2 在 17.2158 s 到位释放，车 1 在 17.2159 s 起步。05 含退让共三次放行。06 实际路径 437、439 点，车 1 等待 23.62 s。08 第三车约 13.96 s 到位，车 1 约 23.41 s 获准起步。十批 `peer_brakes` 合计 0，实际触发制动的证据来自 `tests/test_planar_routes.py::TestRoutes.test_world_brakes_before_contact_with_parked_peer` 的独立世界步进测试。 |
| 缺失轨迹 | 本机 `~/.mrp/verification/fleet-gt25-20261228/development.zip` 中 basic-1、crossing-1、mixed-combo-1 均有 `other.blocks` 迭代 TypeError。现代码用 `other.chunks`。basic-detour-1 只存草稿，无退出日志。将该草稿车 2 起点代入 06 的冻结栅格，`footprint_free` 为假，仅作交叉印证。四次均未计入十批，不能据此估算全流程成功率。 |

另按[历史单车表](arrival-audit-gt25.csv)统计，98 条记录中关闭精停 19/49、开启 49/49，后者 42 次修正。这里只统计 CSV，未复跑单车。这组近障碍目标、单车普通单点关闭时的 3 mm / 3°，均不能替代全队或正式验收。

## 3. 发布与正式运行的阻断项

### P0-1　历史数据可复算，当前导航参数已改变

- **证据**　按 `tools/planar_fleet.py:115–130` 合并冻结项目和成员，用 `configure_travel → nav_parameters → check_navigation_identity` 重建。25/25 仅报 `controller_server` 差异。历史读回的 `failure_tolerance` 全为 0.3 s，当前 `vehicle_core/nav_config.py::nav_parameters` 为 4.0 s。仅在内存把该字段换回 0.3，25 份成员标识全部吻合。按 `nav_audit.targets/compare` 归一运行命名空间，4,093 个预期参数值全部匹配原读回。该对照解释了冻结输入差异，未修改任何记录或配置。
- **影响**　重新编译草稿还需核对预设。10 条 Graceful 历史记录的进度超时为 15 s、末段旋转为 0，当前 `graceful_profile` 为 90 s、1，显式旧值可能保留。不能把控制器容错时间当作制动反应时间。
- **并行修订复查**　最新读取的 `tools/nav2_planar.py::participant` 已移除审计初期的 `handoff_capture` 旁路，精停前调用 `acceptance_failure(..., before_precision=True)`，离线侧见 `tools/planar_matrix.py::handoff_failures`。对 02 车 1 的内存副本把 checker 收紧到 50 mm，复核返回 `settled pose outside tolerance`。
- **验收**　固定候选源码、参数生成器、基元和插件版本。重编译历史九种输入并重复四车 Studio 路径，每车宿主与 worker 的配置标识一致、节点参数完整匹配。留存未放行、控制器无有效输出、停稳超差和中止样本，证明超差不进入精停、旧 key 被拒绝、失败不被后次覆盖。按开关分别报告每批与每车结果。

### P0-2　正式运行拒绝 Graceful，须独立验收到位精度

- **证据**　`studio/projects.py::FleetDraft.precision_stop` 仅用于预演。正式 `studio/advanced.py::Fleet.prepare` 传递各车导航、路线与交通配置，`vehicle_core/course.py::freeze` 明确拒绝 Graceful，并要求 USD。历史 03、04、05、07、09、10 均含 Graceful。正式直达按 `direct_arrival` 与 `evaluation/verify.py:395–410` 检查导航停稳帧及最终窗口，禁止用后续运动补救。当前版本中心 0.01 mm、航向 0.01° 是仿真验收门槛，无实车精度推论。
- **证据边界**　此次检查的 `production/runs/` 下未见 `fleet.json`、`ros_trial.json` 或 `isaac_result.json`。现有筛选输出不构成联合运行证据。标准验收 `studio/validation.py:54–69` 的异步、共享、交通三项都是双车。`evaluation/acceptance.py:84–96` 要求恰为 robot01、robot02。即使标准轮通过也未覆盖正式四车混跑。
- **验收**　对正式支持的同一组合从单车到双车，再到目标规模单独建 RUN。选择替代控制器时显示参数差异并重新预演。保留每车 manifest、case、nav2.yaml、行为树、`isaac_preflight.json`、`ros_trial.json`、`raw_gt.jsonl`、`isaac_result.json` 与全队评价。核对地图摘要、TF、插件、全队时钟、零碰撞、净距和到位窗口。物理组另核对实测关节与车体反馈。每车及 `evaluation/fleet.py::recompute_fleet` 均通过。标准轮按 `studio/acceptance.py:136–163` 完成控制检查、七项复核和十五项人工记录，分开报告目标规模专项。

### P0-3　分发包校验（打包前历史快照）

- **仅适用于初审时的旧包**　`dist/production-files.csv` 的 35 项摘要、分片 ZIP 的 29 个条目与磁盘分片、部署 ZIP 内 558 项摘要均一致。被核包 `production-offline.zip` 的 SHA-256 为 `ffc8cb85b378fdda5294af878fb5722065b35f359a1b6f7f913d1508cf36844b`。其中 540 个 Git 跟踪文件逐一匹配 `4006e14`，另 18 项为预构建网页。该包未包含当时工作树中的导航和 Studio 补丁及 `maps/`。本次预检修复未重打包，后续产物需按各自清单独立验收。
- **验收**　在同一候选版本重建网页、重新打包并核对 ZIP、整份 TXT、分片还原后的同一清单。按[部署说明](../../DEPLOY_NAV.md)在干净目标目录验证离线依赖、Jazzy、插件及资源。分别留存宿主和 worker 的源码比对、构建产物版本、实际节点读回以及回退演练结果。`tools/check_planar.py:17–38` 只比选定源码与基元，不能验证已安装的动态库、网页或现场资产。

## 4. 关键缺口与验收方法

本节前端文件均位于 `studio/frontend/src/`，ROS 的 `trial.py` 和 `nav_audit.py` 位于 `ros2_ws/src/mrp_bringup/mrp_bringup/`。

### P1-1　正式预检插件漏项已修复，域核对保留旧版兼容

**已修复并做离线回归。** 初审时只按规划器和主控制器选包，下表三例缺包仍能通过。现在 `studio/preflight.py::_navigation_packages` 按车型、导航选项、末段距离和行驶策略补齐依赖，对应 `vehicle_core/nav_config.py::alternative_controller` 和 `nav_parameters`。`inspect_run` 汇总单车、通过预筛的批次成员、车队全员和巡回后续车辆。巡回按车辆配置整项覆盖公共配置，继承时核对公共文件摘要。`check_navigation` 在准备挂载和播放前报告缺包及受影响车号。

| 输入 | 生成的 FollowPath 或评分器 | 已补入预检的包 |
|---|---|---|
| 差速 NavFn + DWB，末段 0.85 m、启用停速检查、关闭 NavFn 末端朝向推断 | `mrp_terminal::Controller` 包装 DWB | `mrp_terminal` |
| 双舵轮 NavFn + NMPC | `mrp_terminal::NmpcController` 配置 MPPI 巡航 | `nav2_mppi_controller` |
| 麦克纳姆 Lattice + MPPI，travel_mode=0 | `MrpAxisCritic` | `mrp_terminal` |

**域判断。** `vehicle_core/station.py::heartbeat` 和 `studio/bridge.py::KitBridge.status` 上报显式 `ros_domain_id`。`bridge.station` 先核对共享路径、Jazzy、心跳时差小于 6 秒和包列表。Studio 与 Kit 各自用本进程环境对照站点心跳，Kit 在实际挂载和播放前重查。两端均明确提供数字域才比较，显式 0 有效。异域标 `mismatch` 并列出两值，格式错误标 `invalid`，均阻止正式操作。旧心跳无域或本进程未设域时保留原有在线判断，标 `unknown`，原因和操作日志提示“未核验 ROS_DOMAIN_ID”。不以脚本默认值补域。动力学台架无需 ROS。

**残余风险与现场验收。** `matched` 只覆盖执行该次比较的进程与站点。旧 Kit 未必执行复查，网页也可能只显示在线。现场需核实 Studio、Kit 与站点三方显式域和版本，不能用 `unknown` 签收同域。包名存在仍需验证插件能加载。按同一 runs 绝对路径执行缺包、异域及正常组，分别留存挂载与播放结果、节点激活、TF 和 `trial.py` 参数读回。预检按配置推导依赖，不重写冻结文件。生成器新增插件时须同步检查选包规则。此次未联调真实站点或 Isaac。

### P1-2　多车读回已加强，联合制动计数与正式读回仍需补证

**修复后**　`studio/planar_evidence.py::verify_fleet_readback` 按协议 2 的 generated_keys 和 observed 重建启动节点的参数指纹，核对每车冻结值、调参与 checker。删键、改值、计数不符和重复项均被拒绝。原 25 辆次 CSV 重算字节一致。测试见 `studio/tests/test_site_map.py`。

**修复前。** 对 02 的 robot01 只在内存逐项构造反例，每次从原始数据重新加载。保留 `matched` 状态但删去 `observed.controller_server.failure_tolerance`，或单独将 checker 的位置阈值从 0.1 改成 0.777 m，或单独给 `peer_brakes` 加 1，`studio/planar.py::fleet_rows` 仍返回该车通过。清空全部 observed 则返回失败。原档逐值核对通过，反例只说明验证器覆盖不足。

`studio/planar.py:129–191` 会重算运动、路权和停稳，`tools/planar_matrix.py:179–214` 着重核对插件及读回状态。联合制动计数只检查非负整数，逐帧重算制动空间不能反推出尝试制动的次数。正式侧 `evaluation/verify.py::recompute` 复核输入摘要、地图及 GT，未独立逐项重比 `ros_trial.json` 的导航读回。

**验收**　按证据版本冻结生成参数集合，核对 generated_keys、checked、observed、checker 和实际值，缺键或漂移判证据无效。可复用 `studio/precision_report.py::verify_readback` 的完整性检查。对联合制动另留时间、车号和原指令与制动指令，能重算次数，否则标明计数来自运行端。原档仍须可按原版本复核。

### P1-3　整段路权和故障恢复有明确边界

`studio/rehearsal.py::compile_fleet` 和 `tools/planar_fleet.py:74–76` 限 2–4 车点到点，拒绝自动通道、交通区、补料及巡回。单向约束、驱动建速扰动和车载双扫描器闭环也有限制。`vehicle_core/reservations.py:32–51` 只解决预设双车退让。`tools/planar_routes.py:11–111` 用车体最大半径包络实际折线，整段持有，可能串行等待。互锁、超时或参与者异常可终止全批，未见通用分段重规划或单车隔离续跑。正式 `vehicle_core/recovery.py::Retreat` 有退让恢复和 45 仿真秒超时，不能移作二维验证结果。

**验收**　在独立测试场景覆盖交叉、双车交换有无退让位、三车环锁、四车混跑、先到驻车、运动同伴逼近和单车掉线。逐项比对申请、阻塞、放行、释放、共同帧及制动扫掠。危险动作不得部分提交，无法恢复须有界停止并留失败原因。至少一例在真实节点闭环触发联合制动并留证。超出支持范围的输入明确拒绝，禁止静默删任务。

### P1-4　网页与后端可能同 API 版本、不同构建

**本轮变更**　网页、后端和 Linux 用户服务健康检查已升至版本 32，服务还要确认首模板为现场图。已修正冻结时的 Graceful 提示。版本号不能确认同版本的两个补丁是否一致，仍需对发布清单和 worker 做比对。

**打包前历史快照。** `studio/server.py` 挂载 `frontend/dist`，前端 `main.tsx` 的兼容判断只检查 API 版本 31。初审时 `studio/frontend/src/SceneEditor.tsx` 已含“全项目共用，同时开启到站精停”，当时本地与上述旧包的预构建 JS 均未包含该文案。另见 `main.tsx:551–574,874,1248–1257` 和 `Advanced.tsx:236–284`，跳转 Isaac 验证和准备车队并未逐车预先排除 Graceful。冻结阶段才拒绝，错误提示还称其仅供二维单车，和现有全队支持不符。

**验收**　前后端展示同一构建标识，旧静态资源配新后端时提示更新。用含 Graceful 的混编草稿验证逐车提示、切换前后参数差异及重编译，不能静默替换。校验单车与全队开关隔离、版本变更返回 409、仅车结果不计全队、任一车失败不显示整批通过。

### P2　监控、演示和人工回执需分清

- `tools/nav2_planar.py::participant` 在有预约时关闭 stream_plan，实时成员传空 plan。`PlanarLab.tsx:839–850,1511–1547,2284–2306` 显示行驶轨迹、精停轨迹、预设顺序及事后路权详情。验收时区分预排和实际放行，实时计划缺失明确标识。断线重连后核对成员、时间戳、等待对象和末帧，早到车一直保留到最后一车停稳。
- `studio/frontend/scripts/check-preview.mjs:62–106,175–197` 的车队检查保留预演编译，模拟运行、实时状态与轨迹。页面里的制动次数不能计入历史实测。验收时增加不拦截请求的浏览器测试，按同一 job 对齐实时、历史接口与原轨迹。
- `docs/studio/MRP_STUDIO.html` 是设计原型。正式 `vehicle_core/supply.py:60–119` 有双车补料状态机，清场依据实测，其余回执来自操作员。验收应覆盖缺回执、重复或乱序、待命位占用和未清场禁止恢复。若声明自动物料交接，还须设备回执及物料状态证据。

## 5. 部署与运行检查（打包前历史快照）

| 项目 | 已定位的限制 | 验收条件 |
|---|---|---|
| P1 启动环境 | `DEPLOY_NAV.md` 的二维示例使用虚拟环境和端口 8765。`start_studio.sh:14–36,44–75` 使用 8603、用户 systemd、系统 Python、桌面 DISPLAY、字体和指定 Kit 路径。已有服务检查接口 32 与现场首模板后复用。 | 明确选用的入口、解释器、依赖、端口和源码版本。旧服务健康不能代替新版本确认。断网从空目录启动后，浏览器、Studio、容器和 Kit 均能识别同一候选版本。 |
| P1 外部依赖 | 部署 ZIP 不含 wheels、仿真器、站点镜像、已编译工作区或现场 USD。检查时 `configs/fab-site.course.json` 所指 USD 在本工作树缺失，`ros2_ws/` 仅有 src。`start_kit.sh` 的环境路径兜底与正式项目引用需分别核实。`start_station.sh` 会终止同 runs 旧站点。 | 目标端核验 USD 及引用、字体、Jazzy 版本、插件、挂载路径和用户权限。缺资产或域不匹配须阻止正式放行。启动脚本不作只读探针。 |
| P1 运行故障与队列 | `studio/bridge.py:467–545` 有控制令牌和任务归属检查，目标间暂停限批次。`studio/scheduler.py:69–111` 在前项通过后安排挂载。二维 `tools/planar_worker.py::main` 取消或超时可返回 124，`studio/planar.py::Lab.run` 可能没有完整轨迹。 | 断线、过期令牌、重复播放、成员故障、超时、主动中止分别演练。检查终止、资源回收、未完成标记及部分日志。失败不得接续，后项挂载后仍需确认播放，旧 RUN 不覆盖。 |

## 6. 核验记录

### 正式预检修复后复测

- **57/57 通过**，其中新增 `studio/tests/test_site_preflight.py` 9 项，既有桥接、验收、API 和站点回归 48 项。使用 FAB 临时冻结输入、模拟包索引和 Kit，核对末段包装、NMPC 巡航、两种直道评分器及普通配置，覆盖批次、混合车队、巡回继承、显式域 0、异域、缺域和过期心跳。单车挂载及播放预检前后，临时冻结文件逐字节相同。
- **历史归档复核通过。** 用 `studio.fleet_audit.records` 从原证据 ZIP 重算 10 批 25 辆次，逐车 23 条通过。内存输出与 `fleet-audit-gt25.csv` 逐字节相同，ZIP 和 CSV 复核前后 SHA-256 均未变。未重跑轨迹，未修改历史数据。

以下命令可在 `production/` 下复查本轮回归。

```sh
PYTHONPATH=tests "$HOME/.mrp/studio-venv/bin/python" -B -m unittest \
  studio.tests.test_site_preflight studio.tests.test_bridge studio.tests.test_acceptance \
  studio.tests.test_api.ApiTests.test_check_all_chassis_before_attach \
  studio.tests.test_api.ApiTests.test_play_rechecks_attached_state_before_rpc \
  studio.tests.test_api.ApiTests.test_station_heartbeat_must_match_time_path_distro \
  studio.tests.test_api.ApiTests.test_async_patrol_keeps_each_vehicle_and_frozen_visits \
  studio.tests.test_api.ApiTests.test_patrol \
  studio.tests.test_api.ApiTests.test_planar_history_loads_only_the_selected_snapshot \
  studio.tests.test_api.ApiTests.test_validation_runs_are_fresh_and_never_auto_start \
  studio.tests.test_api.ApiTests.test_selection_snapshot \
  test_station.RvizControl.test_heartbeat_reads_next_trial_setting_each_tick
```

### 打包前历史快照

以下摘要和检查结果仅定位初审时的工作树，早于 P1-1 修复。SHA-256 前 12 位分别为 `tools/nav2_planar.py` 的 `683e91958ca4`、`tools/planar_matrix.py` 的 `d01a54410127`、`vehicle_core/nav_config.py` 的 `40b8fcd4abed`、`studio/planar.py` 的 `c2f4d721fbe7`、`studio/preflight.py` 的 `3a336db21c67` 和 `studio/frontend/src/SceneEditor.tsx` 的 `36e2e95242bf`。

- 在本目录使用 `$HOME/.mrp/studio-venv/bin/python -B`。调用 `studio.fleet_audit.records` 和项目 `fleet_rows` 复核逻辑，只把临时读写换为内存对象。按原列序和 LF 输出到内存，与 CSV **逐字节相同**，SHA-256 为 `277e9ce1891104b16ed347d6cbac47c12e9b69dce954c8a930f71f5fe70599bf`。本机历史检查中的 check、deployed、report 三份 CSV 也相同。此处重算的是冻结项目，未重新编译每份草稿或启动 ROS。
- 独立专项 **75/75 通过**。其中相对制动 15、实际路线 4、交通队列与恢复 9、车队转向及通行与发车 23、静态制动保护 9、驱动响应 3、导航参数 9、里程计 3。未执行会写入工作目录或启动站点的集成套件。
- 前端本地 `tsc --noEmit --incremental false` 退出码 0。三个启动脚本 `bash -n` 语法检查通过。未构建网页、未启动浏览器联调、未更改服务或容器、未做 Isaac、实车或新地图实跑。

在 `production/` 下可独立复查以下项目。历史复核程序通常会使用临时目录，完整命令见[历史报告的复核说明](archive/fleet-audit.md#复核与文件范围)。

```sh
(cd dist && shasum -a 256 -c fleet-evidence-gt25.zip.sha256)
PYTHONPATH=tests "$HOME/.mrp/studio-venv/bin/python" -B -m unittest \
  test_planar_peer_guard test_planar_routes test_traffic_queue \
  test_fleet.TerminalTurns test_fleet.Traffic test_fleet.Departures \
  test_planar_guard test_drive_response test_nav_editor test_odometry
(cd studio/frontend && ./node_modules/.bin/tsc --noEmit --incremental false)
```
