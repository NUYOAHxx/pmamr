# Jazzy 插件参数核对（非行驶验收）

在 `production` 目录执行。Mac 用 OrbStack / Docker 的 Ubuntu 24.04 ARM64 测试容器；
不要用本机插件默认值覆盖现场配置。内网应在独立测试域、与生产相同的镜像和包版本上复跑。

```bash
# 仅首次创建本地环境；不映射宿主网络、不挂载源目录
N=nav-jazzy-check-01
docker run -d --name "$N" ros:jazzy-ros-base-noble sleep infinity
docker exec "$N" bash -ec 'apt-get update; DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends ros-jazzy-nav2-{planner,controller,velocity-smoother,collision-monitor,bt-navigator,behaviors,smoother,navfn-planner,smac-planner,dwb-controller,mppi-controller,regulated-pure-pursuit-controller,graceful-controller}'
```

```bash
# 复测时刷新容器中的测试代码，避免使用上次的生成器
N=nav-jazzy-check-01
docker start "$N"
docker exec "$N" mkdir -p /check
COPYFILE_DISABLE=1 tar -cf - vehicle_core/*.py configs/nav2/*.json tools/check_nav2_jazzy.py ros2_ws/src/mrp_bringup/mrp_bringup/nav_audit.py | docker exec -i "$N" tar -C /check -xf -
docker exec -w /check "$N" bash -ec 'source /opt/ros/jazzy/setup.bash; uname -m; dpkg-query -W "ros-jazzy-nav2-*"; python3 -m tools.check_nav2_jazzy --all; python3 -m tools.check_nav2_jazzy --all --overrides'
docker stop "$N"
```

`--all` 检查 24 种有效组合；省略时抽取 3 种。`--overrides` 使用测试值，不是推荐标定。
脚本生成临时命名空间和冻结文件，配置 planner_server、controller_server、velocity_smoother、
collision_monitor 后调用与试验相同的读回函数。仅当所有抽查项均为 `matched` 才返回 0。
`partial` 表示缺失或超时；`mismatch` 表示存在实际偏差。应保留节点名、缺失键和版本信息。

本机首次验证：Ubuntu Noble arm64，ROS 2 Jazzy，Nav2 1.3.14，rclpy 7.1.13。
镜像标签与 apt 仓库会滚动更新。该版本 DWB 未声明 `FollowPath.stateful`，RPP 未声明
`FollowPath.use_interpolation`；不要把前者与 `goal_checker.stateful` 混淆。

不激活节点、不发送速度、不启动 Isaac 或导航任务。结果不证明插件执行时使用了每个参数，
也不证明定位、路径质量、实时性、制动距离、避障或精停合格。该最小环境未安装完整 bringup。


## 版本证据与差异

将 `tools/compare_nav2_catalog.py` 和 `tools/nav2_planar.py` 也复制到隔离测试容器的 `/check/tools/`。
以下在容器 `/check`、已 source Jazzy 后执行。输出必须是不存在的新文件。

```sh
python3 -m tools.check_nav2_jazzy --catalog /tmp/reference.json
python3 -m tools.check_nav2_jazzy --overrides --catalog /tmp/changed.json
python3 -m tools.compare_nav2_catalog /tmp/reference.json /tmp/changed.json
```

记录四个服务器可读的已配置值、ROS 类型编号、只读标记和软件包版本，排除 bond、QoS 覆盖及无类型声明。
不是插件出厂默认值，也不保证非只读参数可在线修改。比较忽略临时测试命名空间，保留浮点精度差异。
跨环境比较应确保车型、源码、`--all` 和 `--overrides` 开关一致；优先看缺失键、类型和版本。

## 独立二维直线闭环（会激活四个节点）

仅在独立无硬件、无其它 ROS 工作负载的容器内运行。随机命名空间，本机发现，禁用宿主网络共享。

```sh
python3 -m tools.nav2_planar --planner navfn --controller dwb
python3 -m tools.nav2_planar --planner smac --controller rpp --tuning '{"rpp_approach_dist_m":1.4}'
```

默认直线为空地图、无回波、差速车、目标 (2 m, 0, 0)，理想 TF/里程计。先读回配置，再调用 ComputePathToPose、
FollowPath。只积分经过速度平滑器与碰撞监视器的末端指令；超过 0.2 s 无更新则按零处理。
`at_success` 是收到动作结果时的模拟位姿与末端指令速度，`final_x` 是零指令持续至少 250 ms 后的位置。
核对三段话题均有输出、峰值速度、最终位置与朝向；退出非零需检查日志，不能仅看 matched 或动作成功。
测试值不是推荐值。没有 BT 恢复、定位误差、惯性及轮胎模型，不代表工位精停、避障或安全验收。


将 `tools/planar_field.py` 与 `tools/nav2_planar.py` 一并复制。试验场可选 straight、corridor、corner、detour。
静态矩形同时生成 5 cm 栅格图、360 束瞬时射线和每步车身矩形接触检测，非连续碰撞检测。
`--hold` 为动作后独立停稳观察窗口（0.1–2 s，默认 0.25 s），要求显式零指令且模拟反馈持续接近零
（0.001 m/s、0.001 rad/s）；不是 Nav2 的参数或实车验收标准。`goal_stopped=1` 切换到
StoppedGoalChecker 并关闭 stateful，要求同步满足位置、航向、里程计速度条件。收紧目标可能导致无法收敛。

```sh
python3 -m tools.nav2_planar --scene detour --controller mppi --output /tmp/simple.json
python3 -m tools.nav2_planar --scene detour --controller mppi --hold .5 --tuning '{"goal_stopped":1}' --output /tmp/stopped.json
python3 -m tools.plot_planar /tmp/simple.json /tmp/stopped.json --output /tmp/detour.svg
```

动作失败也会尝试保存已采样的轨迹，退出非零。不要把失败末帧视为停稳位置。绘图可在宿主机运行，
只比较相同场景；`v,w` 是仿真积分使用的输入（0.2 s 看门狗后为零），`nav_*`、`smooth_*` 为各段最近指令。


## 差速车二维候选矩阵

把 `tools/planar_matrix.py` 一并复制到隔离的 Jazzy 环境。每次指定尚不存在的输出目录：

```sh
python3 -m tools.planar_matrix /tmp/matrix
python3 -m tools.planar_matrix /tmp/repeats --scene detour --planner navfn --controller dwb --repeat 10
```

默认 2 个规划器 × 3 个控制器 × 4 个工况，逐次启动独立节点。`--repeat` 为 1–20。
脚本返回非零表示至少一次失败。每次保留进程日志、可用的轨迹及逐次更新的 summary.json；
提前中断时 planned 大于 rows 数，缺失项不可计为成功。Studio → 导航策略工作台 → 二维试验结果，
可导入该摘要；仅从可信文件合并候选参数。该操作不是在线运行或数字签名验证。其他草稿覆盖、
车辆参数、低实时率模式会保留，必须复核生成值。差速参考车、非低实时率、理想定位、无负载。

默认候选使用 StoppedGoalChecker，目标容差 0.05 m / 0.12 rad，持续停稳观察 0.5 s。
NavFn + DWB 试验组合将正向采样上限设为底盘可用上限的 0.5，路径和目标对齐前探距离 0.05 m，
GoalDist 权重 36，ObstacleFootprint 权重 0.12。两个 RPP 组合使用 1.4 m 接近减速距离；
Smac + RPP 采用 Dubins 搜索并旋转对准，不能生成倒车段，在需要倒车或狭窄工位可能无解。
这些是工具内的试验候选，非平台默认设置。`monitor_events` 仅记录收到的状态变更，
`*_age_s` 是本地收到指令后的时间，不是消息源时间；末帧观察不是故障归因。


## 原生控制器严格到位实验

在 Jazzy 测试环境直接执行，无须构建 `mrp_terminal`。每条命令指定一个新目录：

```bash
python3 -m tools.planar_matrix /tmp/native-baseline --native baseline --scene straight --planner navfn
python3 -m tools.planar_matrix /tmp/native-rpp --native probe --scene straight --planner navfn --controller rpp --repeat 3
```

`baseline` 仅施加原生目标设置，`probe` 再叠加对应控制器的实验参数，均禁止 `--precision`。
目标为车身中心误差 ≤ 0.00001 m、航向绝对误差 ≤ 0.01°。矩阵要求动作完成、实际参数抽查一致、
末端零指令及静止里程计持续 0.5 s；`native_target_passed` 与一般任务的 `passed` 是不同判据。
接管点不代替最终工位。失败时记录的是末帧，不是停稳精度。`reverse_total_m` 是整程负纵向速度积分。

工作台 → 参数调整 → 到达与停车：差速 NavFn + RPP 的直线对照设置来自 `NATIVE_RPP_STRAIGHT`。
它允许 0.00001 m/s 的接近速度，假设连续、无死区的理想运动学和理想里程计；不是实车可控速度。
该对照不能推广为弯道、绕障或工位标定，且不改变项目安全净距。标准工况与项目地图不是同一场景。

### 转弯与绕障（实验）

从完整 production 目录、Jazzy 环境执行，输出文件必须不存在。若只复制了上面的最小读回工具，需另外同步 `tools/planar*.py` 和 `tools/nav2_planar.py`。

```bash
T=$(python3 -c 'import json; from vehicle_core.nav_config import NATIVE_RPP_TURN; print(json.dumps(NATIVE_RPP_TURN))')
python3 -m tools.nav2_planar --controller rpp --scene corner --hold .5 --tuning "$T" --output /tmp/mrp-corner.json
S=$(python3 -c 'import json; from vehicle_core.nav_config import NATIVE_RPP_TURN; print(json.dumps(dict(NATIVE_RPP_TURN,hybrid_forward=1)))')
python3 -m tools.nav2_planar --planner smac --controller rpp --scene corridor --hold .5 --tuning "$S" --output /tmp/mrp-corridor.json
```

`rpp_center_budget=1` 只收紧参考点检查器，不修改目标位姿。参考点位置误差最多使用中心预算的一半；另一半按 `偏心距 × |航向误差|` 分配，保留用户更严的航向限制。最终参考点、车身中心和航向都要分别通过检查。100 Hz 控制与平滑、200 Hz 理想运动反馈是实验设置；原生旋转仍可能振荡、超时或停稳后越界。85 秒无进展时间是显式实验值，会延长失败发现时间。标准地图采用 100 mm 静态净距，额外的矩形扩张仅作独立保守碰撞复核，不扩张激光观测。项目地图使用冻结的实际净距。

## 多车共同世界（项目预演）

同步 `tools/planar*.py`、`tools/nav2_planar.py`、`tools/check_nav2_jazzy.py`、`vehicle_core` 和
`mrp_bringup/nav_audit.py` 至测试环境。当前支持 2–4 辆自研车独立点到点导航。每车独立命名空间、
Nav2 服务、速度链路和传感器，复用单车 `participant()` 与 `motion_step()`。每次使用统一时刻，
先推进全部车辆、检查车辆间扫掠，再合并地图和其他车包络的射线。`peer_beams` 统计扰动前被其他车辆
截短的射线数，不是实际消费帧数。回放按同一时间读取各车样本，不向控制链路发送指令。

按 `vehicle_core.traffic.schedule` 的起终点连线与车体包络预判冲突，优先级高者先行，同级按车号；被起终点阻塞时先让占用者移开。双车互换终点必须设置通道外的可用退让位；退让车按同一原生控制器和停速流程到位，另一车完成后才恢复任务。放行后刷新全局代价地图并等待新的雷达发布和更新周期，局部避障与碰撞监视保持运行。轨迹记录 `reservation` 与 `traffic`（`clear`、`start`、`arrived`），Studio 复核先后顺序。优先级基于起终点而非动态路径交叉预测，不能保证所有绕行都无冲突。仍拒绝三车以上互锁、自动交通区、补给和循环路线；未做一般死锁恢复。失败时终止批次并保留可取得的各车证据。

## 连续转弯实验：在 FollowPath 内使用自研末段插件（非原生基准）

工作台 → 参数调整 → 到达与停车 → **连续转弯实验 · 自研插件**。仅差速单车，确认后应用
`CONTINUOUS_TURN` 到草稿，切换为 Smac Hybrid（仅前进）和 RPP。另行检查地图、净距、运动限制及其他保留的草稿值。
这是理想反馈对照，不是所有车辆的推荐默认值。点到点任务不追加精停。工位切入单列，不能作为原生到位证据。

- 此组合在项目预演和正式冻结中选用 `continuous.xml`。目标不变且 `IsPathValid` 成功才可复用路径；否则必须重新规划成功，不能靠等待放行。局部代价地图和碰撞监视始终运行。
- 60 mm 是允许进入连续控制的最大距离，不是取消动作的半径，也不是到位容差。仍须满足朝向、横向偏差、速度和制动条件。该组合要求插件实际参与，缺失跟踪证据即失败。
- 参考点距车身中心 120 mm 时，10 µm 的位置预算分给参考点 5 µm、航向偏移最多 5 µm。停速上限 1 µm/s 仅用于理想里程计；速度滤除阈值不得盖住该速度。验收仍独立检查中心 0.01 mm、航向 0.01° 与持续停稳。
- 同一贴障终点、100 mm 静态净距、低实时率设置：完整 `NavigateToPose` 三次中心误差 0.002559、0.002569、0.002568 mm；直调规划器与控制器两次为 0.002578、0.002574 mm。均无全程倒车及末段过冲，`native_target_passed=false`。禁用插件的直调对照返回 FollowPath 104，末帧中心偏差 3.628 mm。以上仅为单地图二维样本，不代表实车或其他任务的成功率。

需要在目标 Jazzy 环境构建 `mrp_terminal`，不复制其他架构的二进制文件。
以下操作在包含当前 production 源码、已安装上述依赖的 Linux 测试环境执行：

```bash
source /opt/ros/jazzy/setup.bash
(cd ros2_ws && colcon build --packages-select mrp_terminal)
source ros2_ws/install/setup.bash
# 使用同一份启用了连续转弯配置的单段输入，不传 --precision
python3 -m tools.nav2_planar --scene project --project-file "$PACKET" --hold .5 --behavior-tree --output tree.json
python3 -m tools.nav2_planar --scene project --project-file "$PACKET" --hold .5 --output nav-only.json
```

`PACKET` 是 Studio 从已冻结的项目生成、含 `target` 和 `entry` 的单段 worker 输入，
不是未选择目标的批次 `project.json`。两次使用同一段、同一份配置。Docker 运行时在
`MRP_PLANAR_ROOT/ros2_ws` 构建；Studio worker 在容器内加载该工作空间。
历史草稿若显式配置非零 `terminal_range_m`，仍可运行该插件；原生实验按钮会将其关闭。
参数见 `vehicle_core.nav_config.DIRECT_APPROACH`，是理想定位试验值，非实车安全标定。

`terminal_range_m=0` 不加载插件。开启后，巡航仍由选定控制器执行；当目标位于前方、
可沿终点朝向接近且有制动距离时，在同一 FollowPath 动作内切换到前向位置反馈。
控制器按剩余纵向距离缩小速度，使横向偏差沿二次曲线趋零。控制增益和反应余量是实验值，
并非加加速度连续性或任意路径可行性的保证。代价地图带净距的包络、速度平滑、碰撞监视和项目
栅格检查仍执行。终点附近狭窄、路径要求倒车或没有可用接近方向时可能失败，不能降低净距来补偿。

以 `navigation_outcome` 为准核对精停前的几何中心和角度误差；`terminal_active` 来自
插件发布的跟踪状态，`overshoot_m` 是启用该跟踪律后车身中心越过目标横截面的最大纵向量，
`reverse_m` 是此段实测负向车速积分。它们不是全程换向统计。目标为切入点时指标仅针对切入点，
仍要验证后续工位插入。禁用 `--precision` 的试验没有额外修正，打开它后可比对最后一帧
`samples` 与 `precision.samples`、`precision.final_base`，检查有无额外移动。


## FAB3 单车与车队基础模板：Smac Hybrid + Graceful（仅二维预演）

在「设计工作台 → 导航预演 → 当前策略」选择车辆，在「车型控制组合」选择 Smac Hybrid + Graceful。模板写入当前车辆的草稿，
可修改规划器、局部控制器及参数。也可以单独选择 Graceful，不套用模板。点击「启动预演」使用当前草稿；
「全队」共享世界与通行预约。「仅车 N」单独运行所选车辆。下方「检查与结果」显示本次任务的结果与读回状态，
「参数核对」显示当前策略生成值。修改后需显式保存项目。
运行环境另需 `ros-jazzy-nav2-graceful-controller`（实测 Jazzy Nav2 1.3.14）。静态审计不能证明运行到位。普通点目标直接验收，不启用工位精停、接管、自研控制器或额外导航动作。

复测用 FAB 三机台原始两段，分别替换参考底盘，起终点定义在车身中心而非 base_link：

| 路线 | 起点 X、Y（m）、航向（°） | 终点 X、Y（m）、航向（°） |
|---|---|---|
| 1 | 7.485, 1.6, 90 | 1.886212727039963, 3.816820693123827, 120 |
| 2 | 11.198389981122407, 1.9047615430736187, 0 | 8.56725236023209, 3.332041961056234, 0 |

组合模板使用 0.005 mm / 0.00004 rad 的 Nav2 判据，项目终点另外核验 0.01 mm / 0.01°，更严的点到点配置仍生效。末段补点单列，不能计入未修改路径的原生到位。以下为历史实验设置，实际生效值以生成配置和 Nav2 读回为准。
双舵轮 1.0 m，差速、麦克纳姆、正交全向 1.3 m。它们都是试验参数，不是车辆的物理转弯极限。
不强迫横移或倒车；全向车仍按自身车轮几何与转向运动学执行前进和转向。Graceful 50 Hz，
巡航上限取 0.32 m/s 与车型上限中较小者；平滑、反馈 100 Hz，项目激光约 10 Hz。

这不是只改 YAML。Jazzy Graceful 按裁剪后的路径弧长判断转入最终旋转，路径仅剩一个点时
弧长为零，并不代表机器人已到该点。`tools.nav2_planar.sample_final_segment` 在足够长的最后
线段上距末端 6 µm 处补一个共线采样点，不移动终点。该间距是 5 µm 参考点检查半径的 1.2 倍：
保留两点时弧长大于门限，沿线跟踪时最近点切换约在距终点 3 µm 处。横向残差仍须独立检查。
若规划器返回的末点偏离目标，不会改写为用户目标。此处理不等同于未加工的原生规划器输出，
也没有同步到正式 NavigateToPose 行为树。

检查批次记录中的实际 planner/controller 读回、中心和航向误差、原始轨迹停稳窗口。零速至少
持续 0.5 s，中心误差 ≤0.01 mm，航向误差 ≤0.01°；FAB3 静态净距为 100 mm。心跳超时、规划
超时、净距不足均保留为失败。仅二维理想里程计，雷达扰动开关不模拟定位漂移或轮胎滑移。
