# site36 贴近机台工位与双车补料

## 工位来源和差异

site33/site34 的 49 组合固定直线样本使用 `fab_map_true` 上的自由点 `(1.5, 6) → (5, 6)`，没有调用工位搜索。site36 改用 Studio `site_stations` 的 `--robust --reserve-gate` 搜索，按车型分别计算八个标注区的候选点。搜索同时检查 100 mm 静态净距、入口一格余量、起点连通、转身空间、进站和退站扫掠。结果落在 `station-search-robust.json`。四种车型均得到 8/8 个可行工位，差速最贴近机台的结果包含 A2 129.44 mm、A3 119.79 mm、C2 117.11 mm、C3 119.79 mm 的机台距离。差速以外车型会因车体包络和转向空间选择更外侧的安全点。每行同时记录中心坐标、机台距离、净距余量、切入距离、退站距离和转向角。没有因不可行而静默换站。

## 两套工位矩阵

矩阵使用上述冻结坐标，运行 `studio.site_matrix` 的 49 个车型/规划器/控制器预设，分别为关闭精停默认行为和开启精停。数据目录保留原始逐站证据。关闭精停合同是 Nav2 原生导航加平台连续末段收敛，接管上限 200 mm，验收仍为中心 1 mm、航向 1°。开启精停仍为中心 0.01 mm、航向 0.01°。纯 Nav2 对照不覆盖 site33 首轮结果。

如果运行文件校验失败，记录为保护性未启动并单列，不计入 Nav2 失败。碰撞、扫掠、制动和 250 ms 心跳检查继续生效。

## 双车补料设计

A 是供料车，B 是补料车。任务由四个命名工位组成，顺序为取料位、近端等候位 H1、受控交接位 H2、退出待命位。可选备用待命位 W2 只在预约步骤选择。运行状态机复用 `request → pickup → ready → admit → deliver → receive → reserve → clear`，每一步都绑定批次、草稿键、上一停靠位和单调时钟。`clear` 必须来自二维实测清场，不能由业务回执伪造。

界面现在明确展示角色、四个点位、备用位、回执来源和八步时间线。模拟回执可以启动本地二维预演。人工回执选项会明确提示当前本地预演尚未接入外部物料系统并阻止启动，不会被冒充为真实物料交付。

## 验证

- 生产前端构建通过
- 相关补料测试通过，原有 240 项生产回归保持
- 真实物料信号、现场 USD、实车验证仍缺条件

## 49 组合贴近工位重测状态

已把每种车型最贴近机台的可行候选冻结并尝试接入点矩阵。点矩阵的自由点编译器对这些工位姿态执行了独立的目标足迹检查，发现目标外扩后只有约 49 mm 可用余量，因此在 Nav2 启动前拒绝。该结果是“预检阻断”，不是 Nav2 的 104/105 或心跳失败，也没有用自由点成绩替代。尝试数据见 `near-station-matrix.json`。

这暴露出工位预演需要使用 `site_matrix` 的站点编译路径，而不能直接把工位坐标塞进自由点 `point_matrix`。本轮没有把被预检拒绝的行伪装成通过或导航失败。完整的逐站 49 组合执行仍待站点 runner 完成后再签收。

## 双车补料预演结果

`fleet_tour --scenario supply --simulate-receipts` 在 Jazzy 隔离环境、ROS domain 62 完成 6 个导航段，`platform_passed=true`。B 车依次完成 pickup、wait、exchange、standby，随后 A 恢复地图目标。8 个业务事件均被记录，其中 `clear` 来源为 measured，其余来源为 simulated。每段中心误差约为 0.0000 mm 量级，连续停稳约 0.500 s，最大采样间隔约 18.2–26.5 ms。完整摘要见 `supply-simulated-summary.json`。这仍是模拟业务回执，不能代表真实物料交付。

## 足迹口径诊断补充

差异来自坐标语义和编译入口，而不是把 100 mm 改成更小。`site_stations` 返回的是搜索器使用的工位基准姿态，搜索过程在该基准上直接做 `footprint_free`、入口/退站和扫掠检查。把该姿态直接当作自由点目标交给 `point_matrix` 时，`course` 会按自由点目标的另一套车体目标检查，再叠加自由点的目标模型约束，出现约 49–87 mm 的可外扩量，因而在启动 Nav2 前拒绝。将基准姿态错误地转换成车身中心会更差，已撤销该尝试。

正确入口是 `site_matrix` 的站点编译路径。它保持搜索器冻结的工位语义和逐站路由，再执行同一套项目检查、导航和逐帧验收。当前逐站 runner 已从 A1 开始运行，旧自由点阻断数据没有计入矩阵。最终统计必须等待该 runner 的所有逐站原始记录完成后生成。

## 逐站矩阵口径修正

后台原目录 `station-off` 实际由旧 runner 生成，旧 runner 在 `reset` 中固定 `precision_stop=True`。因此 392 条记录实际属于开启精停矩阵，已按真实 packet 字段改记为 `station-on`，通过 186/392，失败 206/392。按工位通过数为 A1 34、A2 24、A3 12、B1 34、B3 21、C1 33、C2 26、C3 2。失败原因初步计数为 105 共 81、104 共 53、其他验收/规划类 72。逐组合逐站原始记录保留在 `.site36/station-off`，摘要为 `station-on-summary.json`。

已修正 `studio.site_matrix`，新增显式 `--precision on|off`。新的关闭精停 runner 使用 `--precision off`，确认 draft 为 `precision_stop=false` 且 `platform_continuous=true`，结果目录为 `.site36/station-off-default`。该矩阵仍在单容器 admission 下串行运行，未用并发绕过心跳保护。

## 逐站矩阵口径修正

后台原目录 `station-off` 实际由旧 runner 生成，旧 runner 在 `reset` 中固定 `precision_stop=True`。因此 392 条记录实际属于开启精停矩阵，已按真实 packet 字段改记为 `station-on`，通过 186/392，失败 206/392。按工位通过数为 A1 34、A2 24、A3 12、B1 34、B3 21、C1 33、C2 26、C3 2。失败原因初步计数为 105 共 81、104 共 53、其他验收/规划类 72。摘要为 `station-on-summary.json`。

已修正 `studio.site_matrix`，新增显式 `--precision on|off`。新的关闭精停 runner 使用 `--precision off`，确认 draft 为 `precision_stop=false` 且 `platform_continuous=true`，结果目录为 `.site36/station-off-default`。该矩阵仍在单容器 admission 下串行运行，未用并发绕过心跳保护。
