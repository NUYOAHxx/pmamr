# fab_map_true 默认地图迁移与补丁复核

2026-12-29 更新见[原位巡回、正式运行差异和多车复核](site30/README.md)与[逐站交互报告](site30/index.html)。原任务与随后改道、另测分开计数。

后续验证见 [2026-12-29 八工位、49 组合与多车巡回](site29/README.md)。下文保留迁移当日的实测条件和结论。

2026-12-28 · 基线 `4006e14` · Studio API 32 · ROS 2 Jazzy / Nav2 实际节点，二维理想真值反馈

**结论**　新图可以直接用于二维预演。四车预设混跑、双车交叉和差速 RPP 六站自由点巡回各跑通一次。默认双车任务在本轮开、关精停时都没跑完。不能据此签收稳定性、真实机台对接或内网联合部署。[系统验收清单](readiness-review.md)列出了分项条件。

## 实测与失败

[逐车 CSV](site-fleet-gt25.csv) 和 [联合轨迹 ZIP](../../dist/fleet-evidence-site25.zip) 按 case 对应。末轮仅取 `03-final-` 前缀，四批均开启全队精停。运行实际 Nav2 规划与跟踪节点，使用计算出的扫描与轮组运动学。未启用雷达扰动。两全队通过、两全队失败。逐车 8/12 通过，其中 6 次发生精停修正，2 次仅确认停稳。通过者中心误差最大 0.00974045 mm，航向误差最大 0.00996745°，均连续停稳至少 0.5 秒。十二车的参数读回全部匹配，最长采样间隔 123.64 ms。

| 任务 | 车辆通过 | 证据与解释 |
|---|---:|---|
| catalog 四车平台预设 | 4/4 | 差速、麦克纳姆、正交全向用 Lattice + MPPI，中心误差依次为 0.003607、0.009296、0.009107 mm。双舵轮 Lattice + NMPC 为 0.009740 mm。四车在通道的不同区段分别直行 2 m，不能代表四车争抢同一路口。 |
| crossing 双车交叉 | 2/2 | 差速 NavFn + DWB 与麦克纳姆 NavFn + MPPI。第二车因第一车占用实际路径等待约 22.47 s，获准后到位。 |
| mixed 四车混搭 | 2/4 | 起终点和车型与 catalog 相同。两辆全向车 NavFn + MPPI 通过。差速 NavFn + DWB 报 FollowPath 105，双舵轮 NavFn + DWB 被联动中止。 |
| parallel 双车平行 | 0/2 | 采用新建项目的两个任务，显式开精停。差速 NavFn + DWB 报 105，麦克纳姆 Smac + MPPI 未获放行。车道轴线相隔 1.15 m，整段保守外接圆预约仍可能要求等待。 |

两次 105 的差速轮轴离接管点最近分别为 108.88 和 106.29 mm，均未进 100 mm 导航交接范围，没有调用追加精停。车身中心末帧误差另为 116.42 和 115.58 mm。以上可由各组 `fleet.json` 中的 `samples` 对 `goal` 计算。接下来应查近点速度评分、转向与制动余量，不宜靠放宽精停验收消除失败。

**默认设置的独立实跑**　另在空白 Studio home 用真实 HTTP 接口提交 `/api/start` 首模板的 `new_fleet`，全队精停保持默认关闭。两车读回匹配，差速 DWB 跟踪 110 s 超时，第二车仍在等待。两车分别收到 1,272 和 1 个不同的实时位姿，历史和联合回放均对应同一个项目键。任务状态 finished 表示执行结束，逐车判定均失败。关精停时两车的 Nav2 门槛为 0.01 mm / 0.01°。开精停后两车分别交接于 100 mm / 0.15 rad 和 80 mm / 0.12 rad 以内，最终仍要求 0.01 mm / 0.01° 和停稳 0.5 s。不能将这两次按仅增加精停动作的单变量对照解读。[原始 API 证据](../../dist/fleet-api-site25.zip)含 project、fleet、summary 和轮询计数，独立于命令行四批，不合计。

**保留开发记录**　同一 CSV 的 `01-dev-`、`02-audit-` 共 20 辆次是开发中间版本。当时分别记录 6/8 和 10/12 通过，缺少独立的控制终点字段。新版按现有证据重审时对原先 16 条通过记录给出“缺少规划或跟踪路径终点”，不纳入末轮结果。其余记录包括第一次混搭的 105 和第二次混搭第 1,222 步的 515.3 ms 心跳超限，阈值为 250 ms。长停顿根因尚未确定，未用后次成功覆盖。旧合成场的 [25 辆次](fleet-audit-gt25.csv) 使用更早的证据格式，独立复核与原表逐字节一致，也不并入新图。

**连续六站**　[逐站 CSV](site-stations-gt25.csv) 和 [原始巡回轨迹](../../dist/station-evidence-site25.zip) 含两组原始尝试和跳过标记。起点 (1.5, 6)，以 0° 朝向连续访问同一直线上 P01–P06，终点横坐标依次为 5、9、13、17、21、25 m。工位参数预设下，差速 NavFn + RPP 六站都通过，自动切入均为 80 mm，中心误差 0.004888–0.005027 mm。前五站均有 departure_plan 和退站成功记录，后五段均有 used_preplan，末站未退站。NavFn + MPPI 在 P01 跟踪报 105，轮轴最近 63.21 mm，未进入 50 mm 交接范围，P02–P06 未执行。这里没有真实机台几何或机台面标识。

## 补丁逐项处理

用户补丁相对基线覆盖 39 份 YAML、8 个代码或测试文件和 2 个地图文件。补丁文本摘要为 `d1aeafb9b924fe69e2de7fe4e0f0856598920013fc3cec2378734eda59f61be3`。下表同时记录了审查后的修改。

| 文件 | 风险、处理及核验 |
|---|---|
| `tools/nav2_planar.py`、`tools/planar_matrix.py` | 原补丁可在中心进入 200 mm 后绕过失败或停车超差。现要求导航成功、完整速度链、接管位置与航向达标、连续停稳 0.5 s 才允许精停。200 mm 只作几何与动作范围，不能覆盖错误。运行与复核共用判据。 |
| 同上，路径终点 | 原补丁覆盖多类规划终点航向。现在保留原规划路径和实际控制终点。量化修正限定为单车 Smac Hybrid + Graceful、360 分区、末端旋转已启用且误差在半档内，禁止借此移动终点或替换车队避让目标。预规划核对站序、目标、实测出口和舵角。见 `tests/test_patch_navigation.py`。 |
| `vehicle_core/nav_config.py`、`configs/nav2/*/*.yaml` | 保留补丁的 failure_tolerance 4 s，仅影响无有效控制输出时的重试。Graceful 预设为 1 mm 进展距离、90 s 窗口、30 s 规划上限并启用末端转向。调整跟踪预算以免被旧的 110 s 上限提前中断，仍受整段期限约束。停滞报告可能更晚，心跳、制动与最终误差独立。39 个导出文件均使用 25 mm 全局和局部栅格、100 mm 足迹外扩。 |
| `studio/projects.py`、`studio/rehearsal.py` | 区分连续巡回、独立复位、普通单点、机台和回家。普通单点没有强制 250 mm 步骤。自由点巡回自动从 80 mm 起按 10 mm 搜索，上限 250 mm。显式首选允许缩短，找不到安全方案会拒绝。 |
| `tools/planar_field.py`、`vehicle_core/slot.py` | 原补丁检查了候选点，但可能跨过中间障碍或重复转换轮轴偏置。现在按车身中心计算，检查切入、完整倒车、转向、离开、停放车及舵轮可达性。中途站先规划下一段，再退到可转向处。见 `studio/tests/test_free_gate.py`。 |
| `vehicle_core/workbench.py` | 撤回自由中心坐标混入机台 side、gap 的宽松输入。自由点明确启用自适应切入时从目标航向取得轴线，机台按表面法向与间隙计算。 |
| `studio/frontend/src/SceneEditor.tsx`、`Engineering.tsx`、`Workspace.tsx`、`PlanarLab.tsx` | 添加自由点不会再弹出旧的清空切入距离提示。展示自动与手动行为，分开历史合成预设成绩和当前场景。 |
| `studio/tests/test_api.py` 及新增专项 | 更新末端旋转断言，补充反例、读回完整性、自由点扫掠、预规划、正式预检与地图端到端用例。 |
| `maps/fab_map_true.yaml`、`maps/fab_map_true.pgm` | 保留原图。25 mm，1502 × 974，原点 (−6.475, −6.475, 0)，自由 1,176,483 格，占用 286,465 格，未知 0。按 YAML 注释切片高度带 0.05–1.0 m，未独立重新切片。低矮物和高载荷遮挡仍需与 USD 对照。 |

## 默认地图与历史边界

- `configs/fab-site.course.json` 指向随包 YAML 与 PGM。原终点 (4.28, 8.86, −2.5307274) 对默认车身只能外扩约 1.47 mm，保留原起点和 100 mm 静态净距，改用已有 `configs/nmpc-smoke.batch.json` 的 (5, 6, 0)。新任务示例是栅格测试点，实际设备位置要独立测量。双车净距要求仍为 50 mm。
- `configs/*.example.json`、`vehicle_core/batch.py`、`vehicle_core/export_nav2.py`、`studio/{projects,server,validation,acceptance}.py` 使用现场配置。局部栅格缺省跟随地图，显式覆盖有效。新建比较文件沿用同目录已有的 warehouse.json，否则指向现场模板。五车示例需另配 Carter 资产，机台扫描仍需审核过的目标与路径。
- `studio/{point_matrix,precision_matrix,station_matrix,direction_matrix,navigation_tuning,precision_report,precision_view}.py` 分离现场和历史配置、点位及报告。预设排序沿用标注来源的旧样本。没有全新 49 组合的现场通过率。原合成场 `scenes/FAB/`、Carter 专用对照、单元测试夹具、标准解析工况、历史验收轮和冻结证据保留。没有静默迁移用户项目。源标识包含安装路径及配置摘要，旧路径或旧现场配置需保留原件，在新模板重新校验任务。
- 标准七项的输入编译、预检和缺 USD 拦截见 `studio/tests/test_site_validation.py`。仅在临时目录使用解析用占位文件测试编译。实际项目缺少 `assets/pm_demo_ze_v6_mrp.usd` 和现场机台根路径，不能签收配准、机台及物理闭环。二维预演通过不能替代正式冻结。真实节点加载、包依赖和 ROS 域仍需在目标机核实。
- 本轮本机核心 479 项通过，Studio 393 项通过、1 项缺少可选 FAB-p01 历史样本跳过。39 份 YAML 校验通过。前端类型检查、构建、多车界面和 5 档宽度预设恢复通过。浏览器脚本使用真实编译接口，模拟车队实时和回放数据。实跑数据另见上面的 HTTP 和命令行记录。内网分片及其他文件的字节数、摘要以 [分发清单](../../dist/production-files.csv) 为准。验收用原始 ZIP 单独发布，不增加内网复制量。

## 复核与重跑

下列命令从源码仓库 production 运行，需要开发依赖。带 ROS 的命令只在隔离环境、空闲域执行。四组车队有失败时命令会返回非零，仍会保留各组证据。

```sh
python3 -B -m vehicle_core.export_nav2 --check
python3 -B -m unittest discover -s tests -q
python3 -B -m unittest discover -s studio/tests -q
(cd dist && shasum -a 256 -c fleet-evidence-site25.zip.sha256 station-evidence-site25.zip.sha256 fleet-api-site25.zip.sha256)
python3 -B -m studio.fleet_audit dist/fleet-evidence-site25.zip > /tmp/site-recheck.csv
cmp /tmp/site-recheck.csv docs/studio/site-fleet-gt25.csv

# 设置 MRP_PLANAR_CONTAINER 和 MRP_PLANAR_ROOT 后执行
python3 -B -m tools.check_planar --sources-only
python3 -B -m studio.site_fleet --domain 76 --out /tmp/new-site-fleet
python3 -B -m studio.station_matrix --case differential/navfn/mppi differential/navfn/rpp --mode route --domain 77 --out /tmp/new-site-tour
```
