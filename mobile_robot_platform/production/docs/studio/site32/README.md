# fab_map_true 到位、工位搜索与巡回复核

2026-12-30。[离线筛选表](report.html) 可下载后直接打开。预设生成值、ROS 2 / Nav2 理想二维轨迹、现场签收分开统计。没有现场授权或实车证据。

## 补丁合入与判定

[49 组预设](presets.csv) 覆盖差速 16、麦克纳姆 10、正交全向 10、双舵轮 13。默认 35 组开精停、14 组关精停。46 组使用 Nav2 主插件，3 组使用仓库 NMPC 末段。关闭追加精停不关闭 NMPC 内部控制。单点两套配置均已编译，98 项不是到达样本。

|普通单点|预设 Nav2 底盘参考点|原目标车身中心与航向|结果证据|
|---|---|---|---|
|关闭精停|49 组均为 1 mm / 1°|≤1 mm / 1°|point-1mm-v2 与 acceptance.point_passed|
|开启精停|3、44、80 或 100 mm，角度见 point_on_checker_yaw_rad|≤0.01 mm / 0.01°|platform_passed|

两侧均复核连续停稳至少 0.5 秒、静态净距至少 100 mm、心跳不超过 250 ms 与节点读回。工位、连续巡回和多车保留严格验收。Nav2 动作成功、近点交接、最终通过分别记录。保留手工控制器设置和路径预留，不让它们重定义最终标准。旧 point-3mm-v1 仅用于历史解释，不能参与新普通点排名。缺少普通点标识时不再给出满足旧 3 mm 的提示。39 份 YAML 各有一组检查器位置和航向，另外 15 个位置值来自 FollowPath。

- 判据、预演与复核见 vehicle_core/nav_config.py、studio/projects.py、rehearsal.py、planar_evidence.py、point_matrix.py、precision_report.py。Studio 读取同一份有效值。[浏览器记录](browser/README.md) 和 studio/tests/test_arrival_contract32.py 覆盖开关与边界。
- [新工位几何](stations/README.md) 使用 V 标定和尺寸相关退让。默认 32/32，加长加宽 23/24。1500 × 700 mm 差速车 B3 的退站终点没有整圈转向空间。几何可行不计入巡回成功，以下冻结路线沿用旧站名和坐标。
- [现场一致性](parity/README.md) 共 67 项，63 项固定目标一致、4 项包络拒绝、0 项可签收。反馈上限和换站误差已收紧。85 项参数差异、16 组 Graceful 重采样、64 次切入和 56 次退站、自由点精停仍需正式执行链支持。保留预检阻断，不能用二维节点证明现场行为。
- [多车](fleet/README.md) 与[联合制动](brakes/README.md) 包含失败尝试和触发时间。五车不等长使用同步中间停点，五车提前驻车和五车补料未实现。硬互锁继续拒绝。普通在途优先级环只做了离线验证。模拟回执不能证明机台收料，未接现场信号、USD 或实车。

## 固定工位复测

[上轮 15 项故障](diagnosis/README.md) 全部纳入本轮分系列补测。[逐站记录](routes.csv) 每批 8 行，失败后保留未执行行。历史原始键、固定目标及访问顺序不变。incoming 标明上一站预规划的进场路线，brake_steps 为平台改变执行器需求的步数。日志列保留原始哈希和可定位的警告。各系列重复使用同一目标，禁止合并为独立样本成功率。

- mppi32 为动作返回后撤销残留请求的中间版。final32 另加制动距离和航向预测，只有全向非转舵 NavFn + MPPI 普通自由点连续精停满足条件才启用。仍经执行器和守卫限幅。两批原通道各过 8 站，分别干预 89 和 79 步，最大中心误差 0.005492 和 0.005451 mm，最大航向误差均小于 0.000105°。不能据此声称原生 MPPI 独立达到精停。
- warning32 差速 Smac 2D + RPP 在 C3 检测到前方碰撞危险。final32 麦轮 NavFn + Graceful 在 B1 报轨迹碰撞。均为 104，尚未进入精停。历史 105 中 6 条守卫保持、5 条碰撞监控后输出过期，见历史逐帧表。未削弱碰撞监控。
- bends32 为开发中弯道试验，含未触发改线的对照。原输入键采集时尚未加入开关，按当时审计记录归档。新版本要求显式使用 studio.site_matrix --frozen FILE --key KEY --center-bends，生成独立键，未授权改线不通过复核。麦轮 Smac + DWB 正序从 B3 提前到 A2 失败，因此未默认启用。弯道调整和临时绕行可以同时发生。
- 四条心跳超限分别约 261、291、389、323 ms。最大耗时阶段为步间等待、包络、扫描、步间等待。中间两次相隔约 55 ms，线程就绪等待分别约 105 和 154 ms，存在调度争用证据，不能据此确定唯一原因。

|系列|八站完整批次|通过站|失败站|未执行站|
|---|---:|---:|---:|---:|
|mppi32|2/4|20|2|10|
|bends32|4/14|56|10|46|
|final32|2/4|20|2|10|
|warning32|0/1|0|1|7|

bends32 的 4 个完整批次含两批 MPPI 对照、双舵轮 Smac + DWB 反序（1 段绕行、5 段弯道调整）及麦轮 Lattice + DWB 反序（1 段绕行、无弯道调整）。另有麦轮 Smac + DWB 反序绕行后仍失败。共 6 次 105 和 4 次心跳超限。未重跑完整 48 批，不替换 site31 的首轮成绩。

## 复核方法

在 production 下配置 PYTHONPATH 为当前目录，使用 Studio Python 环境执行。原始运行目录包含大轨迹，未打入源码包。无原始目录时可复核发布表格的完整性、判据和页面一致性。

```sh
export PYTHONPATH="$PWD"
python -B -m studio.preset_criteria --check
python -B docs/studio/site32/check.py
python -B docs/studio/site32/report.py
python -B docs/studio/site32/parity/check.py
# 仅采集机，核对原轨迹、运行结果、控制器日志和发布表
python -B docs/studio/site32/check.py --root /tmp/mrp-stage32
```

核心 562 项通过，Studio 544 项中 543 项通过，因本机缺可选 FAB-p01 样本跳过 test_real_screen_export。39 份 YAML、容器 86 项、TypeScript、Edge 离线筛选复核通过。原暂存与补丁传输载体未纳入发布。
