# Full Kit 工作台 · 从现场地图到选型报告

适用 Isaac Sim 5.1.0 扩展模式，同机容器运行 Jazzy。保留现有 Full Kit 工作区，MRP Monitor 在左，操作面板在右。中间仍为 Kit 视口。RViz 是独立程序，需要容器具备图形权限。以下操作均在内网进行。

## 第一次设置：只选一次场景和输出位置

本次 `workbench-1p2.patch.txt` 是从 `74682dc` 出发的累计补丁，**包含之前的四底盘修改，不再叠加旧 patch**。补丁相对 `production/`，不是仓库根。只在内网当前可运行版的独立副本上合并。先在该副本的 `production/` 内执行（替换补丁实际位置）：

```bash
PATCH=/work/mrp/workbench-1p2.patch.txt
patch --dry-run -p1 < "$PATCH" && patch -p1 < "$PATCH"
```

预检有冲突就不要强制套用、反向应用或整目录替换。内网的 `DockPreference` 行很可能已改过，合并 `mrp_fullkit/__init__.py` 时保留现场 `KitHost` 适配，让 `_panels()` 取代旧窗口创建，`panels.py` 是唯一自动开场景入口，移除重复的旧开场景调用。保留 `trial.py` 的 Jazzy 适配、`nav_config.py` 的现场插件、话题和 progress checker、场景碰撞体审计与看门狗。若 YAML 已单独调过，先合并生成器和现场调参，核对差异后再生成，勿直接覆盖。补丁不修改现场 USD。合并后运行：

```bash
python3 -B -m unittest discover -s tests -q
python3 -B -m vehicle_core.export_nav2 --check
```

四自研车型默认前进上限 **1.2 m/s**，倒车 0.5、全向横移 0.5、精停 0.05，Carter 前进 0.8。显式 `vehicle.overrides.forward`、载荷、轮速、低 RTF 限速仍生效。以 0.5 m/s² 制动，理想停车距离由 0.64 m 增至 1.44 m，不含通信和执行延迟。先用新 RUN 在开阔直线上核查减速，再试狭窄工位。不要用旧快照证明新速度。

1. 宿主和容器挂载相同绝对路径，创建一个可写短目录如 `/work/mrp/runs`，站点只扫描它的直接子目录。配置保存在项目文件，记录保存在每次独立的 RUN。以下路径为示例。

2. 参照 [GUIDE](GUIDE.md) 的扩展加载、ROS 工作区构建与共享目录检查。若依赖已在容器中就绪，在干净终端执行下列命令，保持 station 运行。目录仅允许可信测试人员写入。

```bash
export MRP=/work/mrp/production-p01
source /opt/ros/jazzy/setup.bash
cd "$MRP/ros2_ws"
colcon build --symlink-install --packages-select mrp_bringup
source install/setup.bash
cd "$MRP"
export PYTHONPATH="$MRP${PYTHONPATH:+:$PYTHONPATH}"
mkdir -p /work/mrp/runs
python3 -B -m vehicle_core.station --runs /work/mrp/runs
```

3. **宿主机**在启动 Isaac Sim 的同一终端执行（替换安装目录、项目与 USD 路径）。从桌面启动时也可按原方式启用扩展，首次 Browse 选配置后点 Open USD；之后会记住项目。不要同时载入两份扩展。

```bash
export MRP_USD=/work/mrp/assets/warehouse.usd
export MRP_RUNS=/work/mrp/runs
# 可选，固定首选项目；希望自动记住最近一次选择时不要设此项
# export MRP_PROJECT=/work/mrp/input/nine.json
./isaac-sim.sh --ext-folder /work/mrp/production-p01/exts --enable mrp.fullkit
```

自动开场景顺序：`MRP_USD` → `MRP_PROJECT` 所指配置 → 显式 `MRP_RUN` 的已准备场景 → 最近配置或保存的场景。配置中的相对路径按 JSON 所在目录解析。只在时间线停止、没有已打开的其他文件和未保存编辑时请求打开；现场文件缺失或与任务不符时不会自动换地图。若已打开其他场景，请先自行保存并关闭，再点 Open USD。启动和加载完成后延迟重试左右停靠，若布局被 Kit 恢复，用 **Layout / 重排**。字体不支持中文可看英文按钮和本页对照。

## 平时怎么跑

顶部 **Project** 选任务 JSON，**Runs parent** 是 `station --runs` 同一个父目录，不是每趟的新地址。**Current RUN** 是当前要查看/重测的记录，第一次可空着。`~/.mrp/workbench.json` 记住配置、父目录和最近记录，`MRP_RUN` 可指定已有记录。新测生成 `r-…` 子目录，自动准备并挂载，看到 **Attached** 后手动按 **Play**。挂载不是发车，加载扩展和恢复历史也不会发车。每轮结束等容器验收落盘，再 **Stop**。

| 我要做什么 | 选择什么、点哪里 | Report 看到什么 |
|---|---|---|
| 一台车去一个点 | **Single**：填好 `course.example.json` 对应的现场配置 → Prepare + Attach。读取配置中的车，不读预览车 | 分阶段时长、实测速度峰值、终点位置和角度误差、失败原因 |
| 同一台车独立跑多个点 | **Series**：`batch.nine.example.json` 格式，保留一种车型/载荷/算法 → Prepare + Attach。每趟从统一起点复位 | 每点耗时、误差、轨迹与故障分布 |
| 单车 A→B→C 不复位 | **Fleet → Mission**：一个 robot、多个 tasks，用 `after` 约束顺序，按实测终点交接，不是 Series | 完成任务数、每轮误差和分阶段速度 |
| 多车型依次跑同样的点 | **Vehicle** 选车、尺寸、载荷 → Append 到可编辑比较项目；**Batch** 读配置、设重复数和算法、Save → Prepare + Attach。仅准备用 Prepare only | 分车型逐趟对比、轮速需求、对舵制动、精停转角与轨迹 |
| 搜索尺寸与选型 | **Search**：现场扫描 JSON → Load → 保存范围 → Screen；可选 Finer 再 Screen；有入围方案才点 Finalists，转 **Batch** 验证 | 筛选计数、选型依据与候选；预筛不等于导航通过 |
| 同场多辆车 | **Fleet**：选 fleet 配置，Aisles 先预览，Fleet 一车一任务；有任务依赖、多轮接续改选 Mission | 交通区图、逐车误差、阶段与整队状态；不将个车通过当作整队通过 |
| 重试失败点或恢复中断 | **Retry**：当前 RUN 指向原批次，填失败编号或留空，Retry failed / Recover 自动分配目录并挂载 | 仅重试子集，不能当作整批成绩 |
| 动力学复核 | **PhysX**：`dynamics.example.json` 关联已验收的单趟，准备并挂载。不启动 ROS | 每秒跟踪误差峰值、轮滑峰值与行程，不算导航成绩 |

**同条件再跑一次**：保留 Current RUN，点 **Repeat RUN**，挂载后按 Play。单车用已核验的 `case.json`，批次复制可运行条目的冻结输入和清单，不复制证据、锁和被静态排除的条目，无须原项目路径。场景、车型或限速快照不匹配时请按新测重新准备。车队、任务、预筛和物理回放使用新版 RUN 保存的原配置路径并检查该文件哈希，再按当前依赖重新准备；不能复现运行中临时追加的任务。旧版此类 RUN 没有配置记录，第一次需重选原项目。**换车、改点、换算法或提速**请点相应页的新测，不要点 Repeat。

**只查看结果**：选 Current RUN → Report，在本地浏览器打开 `dashboard.html`（交通预览直接打开 `traffic.svg`）。批次从 `results.csv` 读取，链接原 `results.html` 和 `recommendation.html`。逐趟图最多显示前 60 条，明细表保留全量。没有 GT、未验收或无有效指标时不会补零或生成虚假轨迹；容器未写完时稍后再点 Report。原始证据和独立验收仍是判定依据。

**第一次没有批测项目**：在顶部选现场 course，Vehicle 页设车型，Series 页填一个新 JSON 路径并 Create。然后添加目标 ID、地图 X/Y（m）和航向（度），点 Add；或 Map 编辑后重新选择下载的副本。机台标定目标请维护原 `station_map` 和 `gap_mm`，不要用中心点覆盖。Batch → Diagnose 检查场景、地图、socket 和 station 心跳。先做两个点，再扩展到九点。

## 任务与恢复

- Recent # 左侧的编号从 1 开始，1 为最近记录。历史文件 ~/.mrp/recent.json 只保存最近 12 组路径。历史加载不会自动发车。Copy 新建副本。Read、Update、Earlier、Later、Remove 按 ID 操作，保存后会修改当前可编辑任务，请先另存。原始场景、冻结任务、入围名单与旧证据保持独立。
- Batch 页 Save 写入重复次数和算法。Keep 保留任务设置，Default 移除统一覆盖。单车型自带 navigation 时勿同时选择统一算法。RPP 仅选差速或 Carter。多种组合仍可配置 algorithms 矩阵。
- Pause after target 等当前点结束且验收落盘后暂停，Resume 启动下一点。仅适用于独立批测。不要按 Kit 时间线的暂停键，物理反馈断流会触发锁停。若已是最后一点，正常结束。
- 单点受阻或超时须有完整隔离证据才能继续。整批结束后用 Retry failed 重试失败编号。出现 halt.json 时先排查断流、时钟、场景等故障，用 Recover 重新验证剩余项并自动挂载。局部重试不会产生全场排名。地图或依赖改变后应重新切片或确认配准，再重新采集和筛选，不能手动改哈希。
- 窄道预览：选择 fleet 或 mission JSON，在 Fleet 页点 Aisles。它只写该目录的 traffic.json 和 traffic.svg，打开交通区 SVG 供审核，不改原图也不发车。绿色点为候选临停点，不是已批准车位；先在三维场景、高度覆盖和静态净距中复核，再把选定姿态人工写入 pullouts。需要让识别结果进入运行时，编辑配置顶层 `auto_zones: true` 并重新准备到新目录，已有运行目录和冻结文件不热更新。
- Monitor 显示进度与误差。Auto 视角在跟随和俯视之间切换。Apply view 可重新接管。RViz 的 diagnostics_view 显示分阶段轨迹、静态净距框、轮速、舵角、当前阶段误差、RTF、导航缩放和振荡标记。scan mm 为三层射线在四面条带内的投影估计，-- 代表没有有效回波。min 是截至当前的扫掠净距下界。最终机台距离看 arrival.json。前视 RGB 需显式配置 native_sensors.rgb，见 GUIDE 的视角和图像说明。

## 现场三维尺寸预筛

1. 用可编辑 site-scan.json 加载现场输入，在 Search 页点 Load，选择车型及长宽高的最小、最大、步长，单位整数 mm。点 Save ranges。首次只选一型、一个点和两档高度。
2. 清除临时预览，在原始 warehouse.json 同目录填入新的项目路径，例如 /work/mrp/input/height01.json，点 Capture 3D。它从打开的米制 Z 向上静态 USD 提取启用碰撞体的世界轴对齐包围盒，在旁边生成 height01.height.json、height01.course.json 和 height01.json。检查已审核的地面、障碍分组、静态性和依赖。大场景遍历和哈希可能暂时占用 Kit 主线程。几何存在实例、刚体、未加载载荷或审查区临时修改时请先处理。保存场景后须重采。
3. 在 Search 页点 Screen。按载荷和车体的垂直包络筛选相交碰撞体，按配准角投影到独立栅格，计算起终点、通道瓶颈、切入、旋转及退出。只有审核过的地面会被排除，近地障碍保留。原图占用不会清除，/map 保持原样。大包围盒可能填平凹槽，建议现场按杆和高度拆分碰撞体。保守粗筛可能误拒绝，不能保证实际路径可达。未采集高度文件时仅做二维筛选。
4. Report 打开 dashboard.html 后点选型依据进入 recommendation.html，另有可打印的 recommendation.md、逐趟 results.csv、轨迹 results.html 和 selection.json。先看各工位失败分布、最高候选和整场组合。没有运行证据时实测优选为空。最高候选仅代表已扫组合，不能把独立最大长宽高拼成新车。固定高度时可按 SITE_SEARCH 细筛，点 Finalists 后在 Batch 页准备并挂载。
5. 预停备选在准备时生成并冻结。导航阶段连续两次扫描发现地图空闲区的异常回波时，撤销原目标、停稳、复扫，再从已经检查过的方案重发目标。全向车型可以选斜向进退。停靠后仅可在原预停位换用已验证的反向转弯。进退中遇阻先减速等待，无法清除则超时。实际每步车体扫掠与精停制动检查始终有效，已锁停的车不会自行脱困。扫描有遮挡及高度盲区，不支持随意移动正式静态机台。
6. 低 RTF 在场景配置设 low_rtf 为 true，默认启用 adaptive_control。按实测 RTF 调整 Nav2 速度比例，1.5 仿真秒内累计三次方向反转会额外降速并延长确认时间。STOP 直接传递，保留实际制动约束。相同时间戳的冲突命令被拒绝。观察 results.csv 的 min_nav_scale、oscillating_samples、reversal_brakes 与每米换向次数。可设 adaptive_control 为 false 复测基线。5% RTF 下先关闭原生采集，若仍断流需检查机器负载与物理步长，切勿取消看门狗。

## 目标机验收

先验证文件选择器、面板停靠、视口恢复和数值输入。比较高度快照与现场已知低梁和地面，确认重存 USD 后旧快照被拒绝。两点试跑中验证点间暂停、继续、故障隔离和新目录恢复，核对 RViz 轮组和 RGB 时间戳。再验证九点、动态换点和低 RTF，逐项留存每趟原始 GT、机台间距与制动证据。仅在车辆实际满足停稳、位置误差 ≤3 mm、最短偏航误差 ≤3°、零碰撞以及任务规定的退出要求时判定通过。
