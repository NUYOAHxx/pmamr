# 移动机器人单车与多车导航验收

**默认地图**　[现场配置](configs/fab-site.course.json)使用 [fab_map_true.yaml](maps/fab_map_true.yaml) 和 [配套 PGM](maps/fab_map_true.pgm)，1502 × 974 格，25 mm/格。新建单车从 (1.5, 6) 前往 (5, 6)，双车从 [fleet.example.json](configs/fleet.example.json) 读取。现场 USD 另配，未安装时仍可二维预演。正式试验须核实 USD、碰撞体和配准。旧三机台场景保留为可选历史示例。

**本次核验**　[地图迁移与补丁审查](docs/studio/site-map-review.md) · [新图逐车数据](docs/studio/site-fleet-gt25.csv) · [多车原始证据](dist/fleet-evidence-site25.zip) · [系统缺口和验收条件](docs/studio/readiness-review.md)

**当前内网发布**　[安装与校验](DEPLOY_NAV.md) · [分片复制包](dist/production-parts.zip) · [总索引](dist/production-parts/00-index.txt) · [部署 ZIP](dist/production-offline.zip) · [整份 TXT](dist/production-copy.txt) · [历史合成场多车实测与复核](docs/studio/fleet-audit.md) · [逐车数据](docs/studio/fleet-audit-gt25.csv) · [历史单车组合对照](docs/studio/navigation-audit.md)

**内网只能粘贴文本时**，发送端下载 [production-parts.zip](dist/production-parts.zip) 并[核对 SHA-256](dist/production-parts.zip.sha256)，解压后打开 offline_copy.html，选择同目录的索引及全部分片。默认每次最多复制 512 KiB 数据。内网只需保存两份文本。

1. 先复制索引为 `00-index.txt`，用 `sha256sum 00-index.txt` 核对[发布清单](dist/production-parts/SHA256SUMS)。
2. 将页面复制的带编号数据块逐次追加到同目录的 `inbox.txt`。运行 `python3 -I 00-index.txt --check`，缺片或坏片可以补贴。
3. 运行 `python3 -I 00-index.txt ./production`，然后执行 `cd production && sha256sum -c SHA256SUMS`。使用新的目标目录。

当前分片目录为 dist/production-parts。[发布文件清单](dist/production-files.csv)列出每个分片、索引、复制页及各个包的字节数和摘要。旧版补丁和带日期的子目录保留供历史比对。部署包内不嵌套 dist 目录。

**系统架构与工程实践报告**（基线 `3f6dffc`）　[详细系统说明](docs/architecture/README.md) · [可编辑汇报稿 PPTX](docs/architecture/MRP-Studio-Briefing.pptx) · [传阅版 PDF](docs/architecture/MRP-Studio-Briefing.pdf) · [试验数据摘录](docs/architecture/trial-summary.csv)

**MRP Studio 1.0**　[启动与操作说明](studio/README.md) · [现场 USD](docs/studio/studio-usd.png) · [车辆结构设计](docs/studio/studio-mechanics.png) · [载荷](docs/studio/studio-load.png) · [三维布局](docs/studio/studio-scene.png) · [地图配准](docs/studio/studio-fit.png) · [工位设计](docs/studio/studio-station.png)。可用 OpenUSD 读取可信根场景，编辑参数化 FAB 和四种自研车辆，导入厂商外观和产品规格，准备单点、重复工位、车型矩阵和车队试验。`MRP_STUDIO=1` 时暂停两个旧窗口，由 Web 发起单车、批次、车队与 PhysX 挂载，提供监控和结果回放，Kit 执行仿真。旧模式仍可恢复。三维预览和准备完成均不等于物理仿真通过。

**开发周报与七篇日报**　[PDF 正式汇报](docs/PRODUCTION_WEEKLY.pdf) · [HTML 离线图文版](docs/PRODUCTION_WEEKLY.html) · [Markdown 可编辑版](docs/PRODUCTION_WEEKLY.md)。单文件迁移包仅附文字版，PDF 和 HTML 请从仓库 `docs/` 目录单独下载。

**四底盘设计与控制**　[为什么选差速、麦克纳姆、正交全向和双舵轮；轮组计算、参数影响、选型调试与内网补丁选择](CHASSIS_DESIGN_AND_CONTROL.md)。

**底盘控制更新**　[双舵轮连续转舵、差速与 Carter 末端纠偏、批测诊断和内网增量合并](docs/plans/2026-12-16-chassis-control-design.md)。已有内网启动补丁时请先在副本中合并，勿覆盖现场版本。

**项目总览**　[production 项目总览与达成情况：目标、已实现功能、成果证据与未达标事项](PROJECT_REPORT.md)。

**开发思路汇报**　[开发思路、功能推进与设计依据：为什么这样实现](DEVELOPMENT_REPORT.md)。

**今晚开发汇报**　[2026-12-16 工作总结：已完成功能、成果证据、未完成项与目标机验收顺序](TONIGHT_REPORT.md)。

[Full Kit 工作台操作手册](WORKBENCH.md) · 任务编辑、连续测试恢复、三维筛选和选型报告。

**现场尺寸搜索**　请先读 [内网搜索、细筛、闭环复核与重测](SITE_SEARCH.md)。可直接引用已有仓库配置和九点文件，也可填写 [现场模板](configs/site-scan.example.json)。下方 FAB 仅用于离线示例。

**FAB 三机台尺寸测试**　Full Kit 打开 [FAB.usda](scenes/FAB/FAB.usda)。车头垂直于目标杆侧面，四周静态净距至少 100 mm，车头目标 120 mm。按车型搜索预停位，停靠后退回、转 90°，再沿杆倒出一个包络车长。可选 [外杆六点](scenes/FAB/six.json)、[全部十二个停靠位](scenes/FAB/faces.json) 或 [四底盘 × 三尺寸 × 十二点](scenes/FAB/sizes.json)。查看 [外杆示意图](scenes/FAB/plan.svg)、[中杆示意图](scenes/FAB/middle.svg)、[尺寸余量表](scenes/FAB/fit.csv) 和 [运行与改尺寸](GUIDE.md#fab)。尺寸为合成试验假设。

**查看三维装配**　在本目录运行 `python3 -B -m vehicle_core.design --out design-review`，用浏览器打开生成的 `design-review/index.html`。支持旋转、分解、去外壳、底盘和正侧底视图。[参数化建模与 CAD 交接](DESIGN.md)说明了 GLB、DXF、FreeCAD 宏、尺寸表及其验证边界。

选型与评审请读 [参数化 AMR 仿真与实车差距分析及验证方案](SIM_TO_REAL.md)，包含四款底盘误差对比、3 mm 停靠算例、低 RTF 排查和现场验证表。

MRP 是 Mobile Robot Platform（移动机器人平台）的缩写。命令中的 `$MRP` 指向本版 production 目录。

第一次使用请读 [新手与内网迁移手册](GUIDE.md)，其中包含架构图、文件索引、多车配置、资源不足时的排查方法和分阶段验收步骤。

**内网使用 Full Kit 扩展。** 宿主配置 `MRP_USD` 和 `MRP_RUNS`，从 `production/exts` 启用 `mrp.fullkit`。同机容器启动新版 [station 服务](GUIDE.md#station)，共享相同绝对路径。按[分页工作台说明](WORKBENCH.md)选任务：Prepare + Attach 自动创建新目录，按 Play 发车；Stop 后 Repeat RUN 重测，Report 看图。手动模式请取消 Auto ROS。内网不用运行 `python.sh -m isaac_runtime.run`。

发布端运行 `python3 -B tools/pack_offline.py --with-web --encoding base32768` 同步生成分片、整份 TXT 和部署 ZIP。只改分片大小、ASCII 模式、单文件备选见[手册第 4 节](GUIDE.md#4-内网迁移清单)。若 Nav2 在同机容器内，先验证挂载和 Unix socket。

目标环境为 Linux、Isaac Sim 5.1.0 和 ROS 2 Jazzy。可以单车运行，也可以让 2–9 台车在一个场景内各执行一项单点任务。每辆车独立使用 NavigateToPose 和精停控制器，GT 来自各车 USD 世界位姿。共享单一地图和时钟。车队上限是任务分配器的输入限制，实际并发能力需在目标机测量。

**单车九点**　复制 [九点模板](configs/batch.nine.example.json)，填写现场几何中心目标和朝向。先用两点验证复位和精停，再跑完整九点。同配置连续目标共用一个 Nav2 launch。独立批测中，碰撞预判拦截或导航、精停失败时，锁停并核验失败证据后继续下一点，已完成点不重跑。失联、复位异常或证据缺失时保留断点。精停每步仍检查机台和其他车辆，增加刹停轨迹预查。使用方法见[常驻服务与界面](GUIDE.md#station)。

**不同尺寸 × 多工位试验**见 [批测与地面设置](GUIDE.md#batch)。在 Full Kit 面板预览四种参数化底盘、整车包络和原地旋转范围。使用 [批测模板](configs/batch.example.json) 逐组独立运行，输出 CSV 和 HTML。每趟从同一起点复位，允许按机台表面和净距为不同尺寸换算停车中心。

**自动选型**见 [筛选、载荷与报告](GUIDE.md#selection)。使用 [选型模板](configs/selection.example.json) 扫描车体尺寸、货物和 Nav2 组合。先执行 `vehicle_core.batch screen` 预筛，再用 `only` 选择少量组合做正式批测。HTML 可叠加各车实际轨迹，CSV 记录全程扫掠净距、最危险位置、实时率和指令延迟。没有完整仿真验收的组合不参与实测推荐。

**内网 RTF 约 5% 时**，现场模板已在顶层设置 `"low_rtf": true`，重新 prepare 并关闭 RViz 和原生采集。参阅[低 RTF 与连续任务](GUIDE.md#p3)，特别注意导航指令的现实时间上限变更。

**连续多工位任务**使用 [mission 模板](configs/mission.example.json)，支持分轮派单、插单、已审核避让点和首轮错峰出发。另有可选 RGB / RTX 点云记录及独立 [PhysX 轮胎实验](configs/dynamics.example.json)。它们都需要目标机验证，轮速回放不计入闭环验收。

**窄道与交叉口预识别**　在多车 fleet 或 mission 顶层显式设置 `"auto_zones": true` 后，多车准备阶段从同一张规划栅格提取受已知障碍夹持的窄道和交叉口，写入 `traffic.json` 与 `traffic.svg` 并冻结到各车配置；原图、人工 `zones` 优先级和既有运行约束不变。也可先用 `python3 -B -m vehicle_core.aisles --config <配置> --out <新目录>` 预览。`suggested_pullouts` 仅是待审核候选，必须核对三维场景与净距后再人工写入 `pullouts`，不会自动启用。详见 [GUIDE 的交叉口与窄道](GUIDE.md#crossing)。

## 目录与旧版归档

日常运行、测试和提交只针对本目录。旧版完整快照已冻结在 [legacy/](legacy/)，仅供查阅和对照，不是新版运行依赖，也不随新版更新；旧版入口需在 `legacy/` 内按其自身 README 使用。旧版本机备份数据（历史 runs、清理前原件）保存在 `legacy/_local_archive_2026-12-13/`，不纳入 Git。旧版脚本若访问官方工作区，须显式设置 `ISAAC_ROS_WORKSPACES`。原始 Git 备份仍保留在 `archive/legacy-mobile-robot-platform` 分支。

## 正式输入

默认使用 [fab-site.course.json](configs/fab-site.course.json)。换场地时复制 [course.example.json](configs/course.example.json) 到试验配置路径并填写全部值。准备程序会拒绝缺字段、空路径、不可读资产、无效地图、缺配准或缺覆盖配置。相对路径相对于配置文件解析，地图 YAML 中的 `image` 相对于地图 YAML 解析，且必须指向 `map_image`（或 `map_pgm`）指定的同一张图片。`tests/fixtures/` 只用于本机测试。

| 配置 | 填写与验证 |
| --- | --- |
| `usd`、`physics_scene_prim`、`floor_z_m` | 本地、已审阅的正式 USD 及所有依赖。场景为 Z-up，单位为米，包含一个指定的 `PhysicsScene`。`floor_z_m` 是统一地坪的 USD 世界 Z。碰撞场景须静态、完全加载、无刚体运动或可执行 OmniGraph。实例化碰撞几何需先在正式输入的交付件中展开。 |
| `floor_clearance_m` | 默认 0.01 m，可设 0–0.02 m。主包络从地坪上方 10 mm 起算，底部薄层继续查非地面障碍。车辆和包络顶面高度不变。只排除已审核的独立地面碰撞体。 |
| `map_yaml`、`map_image` | Jazzy 静态 trinary 地图，使用平铺 YAML 字段、三元内联 `origin`，图片支持 8 位 PGM 或不透明灰度 PNG（含 RGB/RGBA 存储的灰度 PNG）。随包 PGM 使用 `map_pgm`，与 `map_image` 互斥。地图栅格的 `origin` 偏航为零，坐标配准的旋转由下一项提供。起终点完整矩形足迹均须落在自由栅格内。 |
| `map_from_world`、`registration_anchors` | `[x, y, yaw]` 把 USD 世界平面坐标旋转后平移到 `map`。提供至少三处非共线、有独立实测地图坐标的 USD 锚点 prim。运行时逐点读取 USD 世界坐标并检查残差 ≤2 mm。锚点需要覆盖路线所在区域。 |
| `start_center_map`、`goal_center_map` | `[x, y, yaw]` 为几何中心的 `map` 位姿，长度单位米，角度单位弧度。间距大于 0.20 m。Nav2 和精停从同一个车型模型换算 `base_link` 目标。 |
| `coverage.review`、`floor_colliders`、`obstacle_roots`、`nonblocking_visual_roots` | 填写可追溯的场景覆盖审核记录。地坪使用碰撞 prim 的精确路径，只从车体碰撞查询中排除已审核地坪。其余启用的 collider 都归属障碍组，所有可见几何都须明确归类。对高度范围内的阻挡物，检查可见网格具有碰撞 API 或有同组代理包住其盒边界。只将确认可穿过或不影响车体的装饰归入非阻挡视觉组。 |
| `coverage.overlap_probes`、`ray_probe` | 碰撞探针的 XY 用地图坐标，Z 用 USD 世界高度，`half_extents_m` 为三轴半长。至少一个自由栅格空探针，每个障碍组至少在占用格布一个阻挡探针，合计必须命中每个启用的障碍 collider。激光探针在车型扫描高度水平发射，检查 collider 路径和实测距离区间。另由程序验证起终点地坪命中与车体空箱。 |

### 正式场景地图与本地测试地图

默认 `map_source` 为 `site`。内网直接使用随包整场静态地图和另配的同版 USD。固定机台、墙和立柱沿用地图的占用栅格，USD 用于三维场景、射线和碰撞检查。程序不会重新切片、叠加或写回地图。若缺少现场输入，正式准备失败。仅在本地测试官方 Small Warehouse 时改用 `"map_source": "carter_test"`，保留两个地图字段为 null，设置 `ISAAC_ROS_WORKSPACES` 后读取并核对官方 5.1.0 地图。车型和地图独立，Carter 也可使用现场地图。

下面是内网配置片段。按共享挂载目录修改路径。

```json
{
  "map_source": "site",
  "usd": "/work/mrp/production/assets/pm_demo_ze_v6_mrp.usd",
  "map_yaml": "/work/mrp/production/maps/fab_map_true.yaml",
  "map_pgm": "/work/mrp/production/maps/fab_map_true.pgm",
  "clearance_m": {"static": 0.10, "vehicle": 0.05}
}
```

如果 course 存放在别处，请填写相对于它的路径或绝对路径。准备、Isaac 和 Jazzy 环境都须能读取原件；读取 PNG 的 Python 环境都须已有 Pillow（PGM 无此依赖）。程序不复制/改写地图，也不自动下载。地图选择与车型独立；使用某张地图时仍需提供相匹配的本地 USD 场景、实际配准锚点和安全起终点。预检会逐栅格核对 Jazzy 发布的 `/map`，不一致不发目标。

## 选车、查看模型与调参

在正式任务文件中填写 `vehicle.model`。准备程序按车型自动加载 [configs/nav2/](configs/nav2/) 下的同名 JSON，结合任务的 `navigation` 和车型限值生成完整的 ROS 参数文件 `$RUN/nav2.yaml`。JSON 只保存可调项，不能直接传给 ROS。切换车型或修改参数后使用新的运行目录。车身、轮位和限速仍由 `vehicle` 决定，避免在导航配置中重复维护。

全向车型通过「直道车头向前」控制巡航偏好。开启时 `travel_mode=0`，控制器根据规划路径方向评价车头朝向。关闭时 `travel_mode=1`，允许自由朝向。两种设置均保留横移和倒车。Graceful 本身不支持横移，旧项目显式保存的 `travel_mode=2` 也会保持禁横移，直到用户主动解除。差速车型不使用此开关。

新任务统一使用一个 FollowPath 控制器，路径和激光预判仍可限速。旧 `adaptive` 和 `forward` 冻结任务须从项目重新准备，历史记录可查看。精停按项目设置和目标类型验收，工位切入前先核对接管点。详见[通道试验与结果](docs/studio/aisle-facing-gt25.md)。

下表给出试验初值。参考 Isaac Sim 5.1.0 Jazzy 的 `carter_navigation/params/carter_navigation_params.yaml`，保留 20 Hz 控制、差速 DWB 的 1.7 秒预测窗口。膨胀半径按实际包络计算。实际轮廓、速度、GT 和扫描来自当前实例。全向车在转弯绕障或自由全向模式增加横移采样，双舵轮留出对舵时间，Carter 的较大纵向偏置由足迹和目标换算处理。

| 车型配置 | 局部 / 全局膨胀半径 (m) | DWB 采样 (纵 / 横 / 转) | DWB 预测 (s) | MPPI 步数 (每步 0.05 s) |
| --- | --- | --- | --- | --- |
| [differential](configs/nav2/differential.json) | 0.598 / 0.598 | 25 / 1 / 21 | 1.7 | 40 |
| [mecanum](configs/nav2/mecanum.json) | 0.493 / 0.493 | 19 / 1 / 17 | 1.7 | 36 |
| [orthogonal_omni](configs/nav2/orthogonal_omni.json) | 0.493 / 0.493 | 19 / 1 / 17 | 1.6 | 34 |
| [dual_steer](configs/nav2/dual_steer.json) | 0.506 / 0.506 | 17 / 1 / 19 | 2.0 | 44 |
| [carter](configs/nav2/carter.json) | 0.652 / 0.652 | 21 / 1 / 23 | 1.7 | 40 |

默认取控制原点到加上静态余量后最远包络角点的距离，按毫米向上取整。包含轮组、载荷、偏置。现场默认差速车从轮轴到最远端 540 mm，半宽 255 mm，静态余量 100 mm，计算为 732 mm。可在单车任务顶层填 `"inflation_m": {"local": 0.6, "global": 0.7}`，省略的一侧仍自动计算。膨胀代价不代表允许接触距离。局部窗口至少 5 米，随外廓、制动距离及预测时域增大。更新后重新 prepare 才会生成新的任务快照。

Full Kit 使用现有窗口。RViz 默认开启。车队模式自动按实际名单生成一套显示项，各车发布 map 坐标下的 `/<实例名>/vehicle_model`，最多每仿真秒更新 10 次。车顶彩条标出前端。Views 中选择 `Vehicle 3D` 跟随选中的车辆，或保留俯视地图。每辆车的模型及误差、规划、轨迹和预测均可单独开关。station 管理的 RViz 跨兼容任务保留。直接 launch 的 RViz 随该组结束退出。

四种参数化车在 RViz 和 Isaac 共享 [车身与轮组几何](vehicle_core/visual.py)，包含驱动轮、适用的滚子和舵轮支座。差速车有四角偏心脚轮，双舵车保留两只对角脚轮。麦轮和正交全向轮使用鼓形滚子。详见[轮组与装配检查](DESIGN.md)。Carter 在 RViz 仅显示标定尺寸的简模，在 Isaac 中仍需官方 USD 及完整依赖。导航与碰撞使用包含轮组转动范围的保守包络。

目标机先用差速车验证地图配准、TF、模型朝向、轮位和足迹，再在同一条可通行路线逐车比较控制周期、耗时、最小间隙和停稳误差。检查 20 Hz 控制是否超时，尤其关注全向采样开销与双舵对舵延迟。以上参数尚未经实跑寻优。

## 车型选择与试验参数

正式配置必须显式填写 `vehicle.model`，可选值见下表。`base_link` 为地面基座，X 向前、Y 向左；车体几何中心由固定偏置 `(center_x, center_y)` 定义。下表所列未有实车依据的尺寸、轮位、旋向和限值均为**试验默认值**，接入前须测量并核对。默认车身 840 × 510 × 612 mm，轮径 150 mm，轮速上限 18 rad/s；碰撞与 Nav2 足迹会另外纳入轮组及完整转舵行程，不以车身宽度代替整车外廓。

| `vehicle.model` | 布置与默认几何 | 执行 / Nav2 配置 |
| --- | --- | --- |
| `differential` | 驱动轴中点是基座，左右轮 Y = ±210 mm、轮宽 40 mm、驱动轴在车身中心前方 120 mm（试验值，center_x = -0.120 m）。 | 只接受 `(vx, wz)`，拒绝横移。NavFn + DWB，Y 方向一档零速度。 |
| `mecanum` | 四角轮位 `(±270, ±205) mm`，轮宽 50 mm、滚子 45°。按左前、右前、左后、右后顺序的滚子手性为 `[-1,+1,+1,-1]`（正负定义为逆解的 Y 系数）。 | 四轮滚动约束映射 `(vx, vy, wz)`；NavFn 的 A* + 启用 Y 采样的 DWB。 |
| `orthogonal_omni` | 四角轮位 `(±250, ±185) mm`，轮宽 40 mm。滚动方向按对角配对：左前/右后 −45°、右前/左后 +45°，两组正交。 | 按各轮滚动方向投影接地点速度；NavFn 的 A* + 启用 Y 采样的 DWB。 |
| `dual_steer` | 左前 `(245, 200) mm`、右后 `(−245, −200) mm`，轮宽 48 mm。独立零偏置转轴，零舵角沿 +X，舵角 ±105°、初始舵速上限 90°/s、壳体半径 38 mm。 | 每轮按局部接地点速度选可达舵角和轮速符号。大角度切换先刹停再对舵；一轮不可达则不执行目标速度。NavFn 的 A*，DWB 使用横向采样并给转舵更长的进展窗口。 |

`vehicle.overrides` 可覆盖车身尺寸、几何中心偏置、挂点高度和速度限值，也可按轮名覆盖 `x`、`y`、`yaw`、`radius`、`width`、`motor_sign`、`max_rad_s`、`roller_hand`、`roller_angle`、`steer_min`、`steer_max`、`steer_rate`、`joint_radius` 中适用于该轮的字段。使用米、弧度、秒；轮名是 `Left` / `Right`，或 `FrontLeft` / `FrontRight` / `RearLeft` / `RearRight`（双舵只用 `FrontLeft`、`RearRight`）。例如：

```json
{"vehicle":{"model":"dual_steer","overrides":{"center_x":0.07,"center_y":-0.02,"wheels":{"RearRight":{"motor_sign":-1,"radius":0.076}}}}}
```

轮位、挂点、USD 几何、地图预检、Nav2 多边形足迹、扫掠、精停和验收都使用同一冻结参数。四款自研底盘默认前进上限 1.2 m/s（Carter 仍为 0.8 m/s）、后退 0.5 m/s、偏航 60°/s、线加减速 0.5 m/s²、角加减速 2 rad/s²，精停平面合速度 ≤0.05 m/s，三款全向车型横移上限 ≤0.5 m/s。任一轮触及轮速上限时按同一比例缩放车体指令，保留运动方向；所有车型都拒绝出平面命令。

## 选择 Nav2 规划器和控制器

历史合成场与切片选型参考 [49 组精停开关对照](docs/studio/point-arrival-gt25.html) 和 [切片随机点、失败诊断与性能复核](docs/studio/point-arrival-gt25.md)。下方 YAML 用于正式任务配置，面板还提供二维专用控制器和实验参数。

[configs/nav2/](configs/nav2/) 下的五个车型目录提供 39 份完整的 Jazzy Nav2 参数文件，命名为 `<车型>/<规划器>_<控制器>.yaml`。例如 [麦克纳姆 Smac 2D + MPPI](configs/nav2/mecanum/smac_mppi.yaml)、[差速 NavFn + DWB](configs/nav2/differential/navfn_dwb.yaml) 和 [Carter Smac Hybrid + RPP](configs/nav2/carter/smac_rpp.yaml)。这些文件适用于默认车型尺寸和 `robot01` 命名空间，可作为公用 `navigation_launch.py` 的 `params_file`，共享地图、时钟、TF、传感器及控制桥仍由本项目提供。

正式流程按任务的 `vehicle` 和 `navigation` 使用相同生成器写入 `$RUN/nav2.yaml`，自动适配车名和参数覆盖。启动读取该趟冻结文件。直接修改导出的 YAML 不会改变正式任务。调参请修改同名车型 JSON 后，在 `production/` 运行以下命令并重新准备任务。

```bash
python3 -B -m vehicle_core.export_nav2
python3 -B -m vehicle_core.export_nav2 --check
```

在正式 course 的顶层 `navigation` 字段分别选择全局规划器和局部控制器：

```json
{"navigation": {"planner": "smac", "controller": "mppi"}}
```

| 字段 | 可选值 | 车型与行为 |
| --- | --- | --- |
| `planner` | `navfn`（默认）、`smac`、`smac2d`、`lattice` | 正式任务的 `smac` 对差速和 Carter 使用 Hybrid-A*，对全向车使用 Smac 2D。`smac2d` 明确选择二维搜索。Lattice 按全局栅格加载运动基元。 |
| `controller` | `dwb`（默认）、`mppi`、`rpp`、`nmpc` | RPP 只用于差速和 Carter。平台 NMPC 仅用于双舵轮。Graceful 限二维预演。 |

差速 Smac Hybrid 的 `hybrid_forward=1` 使用 `DUBIN`，RPP 保持前进并允许原地对正。允许倒车时使用 `REEDS_SHEPP`，RPP 还要核对速度下限和 `allow_reversing`。Hybrid 的搜索半径按车身包络推导，普通参考车基准 0.30 m，二维 Graceful 基准 0.65 m。显式配置优先，实车转弯能力需另行验证。MPPI 的 `Omni` 不预测双舵轮对舵所需时间，执行器仍可能先停车对舵。

默认 NavFn 和 DWB 参考同一官方包的 `params/carter_navigation_params.yaml`：沿用 NavFn 的 10 Hz 期望频率、DWB 的 20 Hz 控制频率、1.7 s 默认预测窗口及路径对齐和终点转向设置。`production` 保留更严格的未知区策略、实际多边形足迹和车型速度上限，不直接加载官方整份 YAML（其中含 AMCL、原生传感器话题及其他专用节点）。Smac、MPPI 和 RPP 是独立可选配置，并非原官方 YAML 的默认组合。

每次更换组合要准备新的 `RUN`；生效配置与插件参数冻结在 `case.json` 和 `nav2.yaml`，不改变速度链、碰撞锁停和独立精停验收。目标 Jazzy 环境须具备所选插件包（例如 `nav2_smac_planner`、`nav2_mppi_controller` 或 `nav2_regulated_pure_pursuit_controller`）；启动会检查包是否可见。选型和参数已做本机静态检查，插件加载、控制周期及路线效果须在目标 Linux 实测。

## 避障、重规划与多车边界

每辆车停稳后记录前、左、右、后四面到最近固定障碍物的轴向净距。请在 `coverage.machine_roots` 中列出现场机台的 USD 根路径，才能单独识别机台。默认量程 3 米，按实际包络边缘计算，独立核对包络重叠和安全余量。查看每车 `arrival.json` 或 [手册第 8 节](GUIDE.md#8-验收与故障定位)。

Isaac 每 6 个物理步（约 0.1 秒仿真时间）从车体几何中心发射三圈水平 PhysX 射线，每圈 360 束。默认参数化车采样高度为 0.06、0.35、0.60 m，实际高度写入 `isaac_preflight.json`。每个方向取三层最近距离，发布为实例的 `scan`。原始命中点按相对激光坐标系的真实高度发布到 `obstacle_points` 供 RViz 查看。该点云与投影来自同一组射线，不能当作独立三维雷达或完整体积覆盖。薄杆、高度间隙和遮挡仍可能漏检，PhysX 包络扫掠和正式覆盖审核仍必需。

单车无其他车辆时使用 `scan`。车队或配置 parked 时，全局与局部代价地图使用共享 /map、独立的场景射线层 scene_scan、车辆层 planning_scan 和膨胀层。车辆层按其他车真值外廓、停车位占用和调姿范围投影，不写入固定设施。即使机台遮挡也可能感知同队车辆。碰撞监控始终使用含实时车身回波的 scan。复位必须收到新扫描，保留扫描过期、反馈失联和命令超时锁停。

准备时将 [replan.xml](configs/nav2/replan.xml) 复制到本趟目录并校验哈希。任务机通过 `NavigateToPose.Goal.behavior_tree` 显式指定这份文件。Nav2 的 PipelineSequence 在 FollowPath 运行期间按 1 Hz 请求 ComputePathToPose 更新路径，实际频率受规划耗时限制。若无可用路径或控制器返回失败，任务机中止并锁停，不自动清图或盲目倒车。手动单独启动导航服务器不会自动选择本任务树。旧版运行目录仅用于离线复算，联调前须重新准备。

RViz 单车模式中蓝线为全局计划，橙线为复位后最近 600 个扫描时刻的 GT 基座轨迹。车队模式按车号分色，轨迹半透明。核对点云、代价地图和路径，确认有空间时能绕行、无路线时锁停。不要在运行中拖动 USD 障碍。检查 `ros_trial.json` 的 `plan_observations` 时间戳、点数和路径长度。路线是否绕开障碍还须对照实际轨迹和碰撞证据。

车队使用一个 Isaac 进程、一份共享地图和唯一的时钟发布者。按 [车队说明](GUIDE.md) 准备车队根目录并传给同一启动入口。其他车辆按实际位姿的有向包络加入扫描。复位后各车并行规划，在冲突处协调让行。同向车辆可在窄道中跟车。静态场景仍禁止运行中编辑，车辆由运动学控制。对向车已在无避让空间的通道中时，系统不能保证自行脱困。

共用起点时选 [错峰发车模板](configs/fleet.shared.example.json)，按 robots 顺序从独立停车位依次复位到 shared_start.center_map。示例以前车驶离后 5 仿真秒或距起点 2 米为门槛，另检查起点占用和预测冲突。停车位到起点仅做一次初始化搬运。正式导航从共用起点开始，已到站车辆继续参与避障。具体字段和验收见 [手册第 5.3 节](GUIDE.md)。

## 官方 Nova Carter（`carter`）

把 [Carter 配置片段](configs/carter.vehicle.example.json) 的整个对象放到正式 course 的 `vehicle` 字段；将 `official_asset.usd` 填为目标机本地 `nova_carter.usd` 的绝对路径（或相对于 course 的路径）。顶层 `usd` 仍是路线场景，两者不能混用。必须保留官方目录结构和选定变体的依赖，不支持 URL、散装网格或其他底盘回退。正式配置冻结 `Configuration=No_Internals`、`Physics=Physics_Base`、`Sensors=All_Sensors`，校验根层和关键依赖哈希。当前本机的资产副本缺少所选变体的 `Materials/Gold.mdl`、`Iron.mdl` 和若干纹理；应在目标机提供完整本地资产及能在本地解析的传感器、材质和 MDL 依赖。缺件应停止，不能删改源 USD 规避检查。

依据本地官方 USD 的 `/nova_carter` 与 `chassis_link` 重合坐标、两侧 `joint_wheel_* → wheel_*` 关节和轮胎网格：轴线位于 `(0, ±0.2066, 0.14) m`，链接局部 `+Z` 对应底盘 `+Y`，有效半径 140 mm、胎面宽约 69.69 mm。可见整车的轴对齐投影约为 X `[-0.58771, 0.14013]`、Y `[-0.24950, 0.24950]` m；几何中心相对驱动基座后偏约 223.79 mm。Jazzy Carter 参数的前后不对称足迹（X `[-0.607, 0.14]`）作为对照，本流程使用选定 USD 标定的外廓。速度和精停约束仍是本试验协议，并非官方实车性能声明。

先在分离的 USD stage 中组合并校验官方关节、车型几何和依赖；只将隔离了原生物理、关节和传感器执行的官方几何挂到试验车节点。左右轮可视旋转使用经校验的官方轮轴。静态场景 PhysX 查询、虚拟扫描、GT 里程计、精停及验收与其他底盘共用。此模式不是官方动力学、原生 ROS 图或官方传感器实测；目标 Linux 需验证所选变体经隔离后仍保留外廓、USD 轮轴旋转和读回、场景查询不命中 Carter 自身、以及 Jazzy 速度链和虚拟传感反馈。

## 目标 Linux 的准备、启动、验收

以下命令假定目标机已有可用的 Isaac 5.1.0、ROS 2 Jazzy、Nav2 和 `colcon`。修改示例路径后，在各终端使用同一组变量。`RUN` 使用尚不存在的短路径，每次验收换新目录。Isaac 与 Jazzy 通过该目录内的 Unix socket 互通，各自使用安装自带的 Python。

```bash
export MRP=/abs/path/mobile_robot_platform/production
export ISAAC_ROOT=/abs/path/isaac-sim-5.1.0
export VEHICLE_MODEL=dual_steer  # 或 differential / mecanum / orthogonal_omni / carter
export CASE="/abs/path/course.${VEHICLE_MODEL}.json"
export RUN="/tmp/mrp-${VEHICLE_MODEL}-001"
export PYTHONPATH="$MRP${PYTHONPATH:+:$PYTHONPATH}"
```

在 `course.<车型>.json` 中填写正式输入和相应的 `vehicle.model`；环境变量只选择配置文件，不覆盖车型。每种车型使用独立的新 `RUN`，用下列同一入口冻结场景配置、轮组参数、Nav2 参数和哈希。既有运行目录不会被覆盖。

```bash
cd "$MRP"
python3 -B -m vehicle_core.course --case "$CASE" --run "$RUN"
```

在 Jazzy 终端构建本仓 ROS 包，预查 launch 参数。选择该机器未使用的 ROS 域。以下使用 `42` 举例。

```bash
source /opt/ros/jazzy/setup.bash
cd "$MRP/ros2_ws"
colcon build --base-paths src --packages-select mrp_bringup mrp_terminal
source install/setup.bash
export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch mrp_bringup single_course.launch.py --show-args
```

内网按第 5.4 节在 Full Kit 中操作。**以下命令只供本地独立测试，使用扩展时跳过。** 独立模式自行创建和关闭 Isaac 实例，可加 `--gui`。两种入口使用相同的碰撞覆盖、配准和探针检查。

```bash
cd "$MRP"
"$ISAAC_ROOT/python.sh" -B -m isaac_runtime.run --isaac-root "$ISAAC_ROOT" --run "$RUN"
```

回到 Jazzy 终端启动。预检通过后，程序取消旧 action 并确认终态、清命令、发复位、复核静止 GT 与 TF，然后提交唯一目标。主启动随试验节点退出，应查看证据判定结果。

```bash
ros2 launch mrp_bringup single_course.launch.py run:="$RUN"
# 默认启动 RViz2，需要图形会话；无界面时用下列命令替代：
# ros2 launch mrp_bringup single_course.launch.py run:="$RUN" rviz:=false
```

[RViz 配置](ros2_ws/src/mrp_bringup/rviz/single_course.rviz) 以 `map` 为固定坐标系，订阅共享 `/map` 和当前车辆的 TF、虚拟扫描、路径、代价地图与车体足迹。默认开启 RViz，不提供发目标或设置初始位姿的工具。`Local plan (if published)` 默认关闭，各控制器的局部路径调试话题不一定相同。

在目标机联调时，可从同一 ROS 域观测下列接口。将 `robot01` 换成配置中的实例名。运行时预检会确认静态地图内容、时间和 TF 链、传感器更新、action 与生命周期状态，并检查标准 Jazzy 速度链的实际端点和类型。`controller_server` 与 `behavior_server` 发布 `cmd_vel_nav`，`velocity_smoother` 转发至 `cmd_vel_smoothed`，`collision_monitor` 输出 `cmd_vel`。配置在四个节点显式启用 `enable_stamped_cmd_vel`，入口要求 `geometry_msgs/msg/TwistStamped` 及新鲜非零时间戳。目标机若提供其他接法，预检会失败，应先核对该机的 Jazzy Nav2 安装和公用 launch 接口。

```bash
ros2 lifecycle get /map_server
ros2 topic info /map --verbose
ros2 topic info /clock --verbose
ros2 topic info /robot01/scan --verbose
ros2 topic info /robot01/obstacle_points --verbose
ros2 topic info /robot01/gt_path --verbose
ros2 topic info /robot01/plan --verbose
ros2 topic info /robot01/joint_states --verbose
ros2 topic echo /robot01/odom --once
ros2 topic info /robot01/cmd_vel_nav --verbose
ros2 topic info /robot01/cmd_vel_smoothed --verbose
ros2 topic info /robot01/cmd_vel --verbose
ros2 action info /robot01/navigate_to_pose
ros2 run tf2_ros tf2_echo map robot01/base_link --ros-args \
  -r /tf:=/robot01/tf -r /tf_static:=/robot01/tf_static -p use_sim_time:=true
```

两端退出后，可在没有 ROS 或 Isaac 的环境复算验收。退出码 `0` 为通过，`1` 为失败，`2` 为证据无效或不全。已知碰撞、执行超时、动作失败和精度超限均不会通过。

```bash
cd "$MRP"
python3 -B -m evaluation.verify --run "$RUN"
```

| 证据 | 内容 |
| --- | --- |
| `case.json`、`manifest.json`、`nav2.yaml`、`replan.xml` | 生效配置、车型参数、输入哈希、地图内容签名、Nav2 参数和本趟重规划行为树。 |
| `isaac_preflight.json`、`isaac_result.json` | USD 依赖哈希、原始配准锚点、PhysX 探针命中、结束状态、碰撞次数及锁停原因。 |
| `raw_gt.jsonl`、`ros_trial.json` | 逐仿真步的 USD 世界 XYZ / 四元数、命令和实际 `(vx,vy,wz)`、轮速和 USD 回读轮轴、舵角和舵速、执行阶段、碰撞记录，以及 ROS action、复位、切换和停稳的样本索引。 |
| `evaluation.json` | 独立复算的几何中心位置误差、最短偏航误差、停稳样本范围、碰撞计数和结论。 |

## 运动与覆盖边界

Isaac 端按物理时钟和实际可执行的轮速/舵角积分，每步使用全车矩形与保守扫掠包络查询 PhysX；双舵在静止对舵阶段不积分目标横移。车体变换只在候选运动通过扫掠、轮关节回读与执行状态一致后更新。检出重叠时保留上一位姿并立即锁停。复位只发生在该趟启动阶段。Nav2 action 成功后先交出控制并停稳，然后在 0.20 m 捕获范围内以新鲜 GT 精停。指令超过 0.5 s、车辆反馈失联、时间回跳、已审场景变更或检出碰撞都会锁停。验收从至少 0.5 s 的静止原始 GT 独立复算，要求窗口内几何中心误差 ≤3 mm、最短偏航误差 ≤3°，且全趟零碰撞；同时核对速度、轮轴、舵角与原始位姿之间的一致性。被扫掠拦下的动作也计为失败事件。

这是有限时步的运动学底盘，不是 PhysX 关节驱动或轮胎/滚子接触动力学。USD 轮轴/舵轴为运动学变换并从 USD 回读；`JointState` 是虚拟轮组反馈，横移速度由原始世界位姿差计算后填入 odom。Nav2 的 DWB 只规划车身速度，不直接规划双舵轮角，频繁换向可能引起先刹停再对舵或导航进展超时。PhysX 探针与几何包围盒能证实所审碰撞体被查询命中，网格、代理的形状贴合度和实际轮组尺寸仍须现场审核。地坪必须平整且连续；矩形包络可能提前拦截狭窄通道。

## 本机验证及目标机待核对项

```bash
cd "$MRP"
python3 -B -m unittest discover -s tests -v
```

本机检查覆盖四车型的配置、合成运动、碰撞锁停、证据复算和差速回归，并静态检查 Python、ROS 包清单和 launch 接口。没有在本机运行 Isaac、ROS 或 Nav2。目标机需要提供正式 USD、地图、配准与路线，逐车型验证 5.1.0 仿真时钟、PhysX 查询、USD 轮关节变换与回读，核对 Jazzy 的公用 launch、`TwistStamped`、TF/QoS、`LaserScan`、里程计横向分量和 `JointState`，再检查 Nav2 参数和完整 3 mm / 3° / 零碰撞结果。合成样本通过不代表正式场景通过。

## 可独立运行的运动控制与物理导航

从本目录运行 `python -m evaluation.standard_motion` 即可检查四种底盘的运动学、轮速反算、停车与精停。命令输出 JSON，失败时退出码为 1。此检查不需要 Studio、ROS 或 Isaac Sim。物理联合验证流程见 [验收清单](studio/VALIDATION.md)。

| 能力 | 实现位置 |
| --- | --- |
| 几何与驱动参数 | `vehicle_core.mechanics` 解析稀疏参数，`vehicle_core.physics` 验证动力学配置和关节映射 |
| 任务与试验 | `vehicle_core.routes.prepare_jobs` 编译固定分配、分轮和异步路线，`vehicle_core.experiments.comparison_grid` 展开测试组合 |
| 运动执行 | `vehicle_core.drive` 提供统一速度解算、执行及反馈反算，`vehicle_core.travel` 根据路径与净距限制速度 |
| 机构与反馈 | `isaac_runtime.dynamics.build` 供回放台架和自建关节导航复用，`isaac_runtime.joint_drive` 服务自建车与厂商车 |
| 独立验收与排名 | `evaluation.verify`、`evaluation.motion` 和 `evaluation.ranking` 从试验记录重算指标，按相同工位与重复次数筛选候选 |
| 操作客户端 | `studio` 管理项目、转接输入和 API、调用已有准备和执行接口、呈现诊断与验收结果 |

自建动态车通过 vehicle.physics 配置启用，厂商动态车通过 vehicle.supplier_asset.joints 配置启用，两者互斥。默认保留旧项目运动学行为。动力学机构使用简化车身和接触几何，载荷为固定刚体，不能替代实车标定。
