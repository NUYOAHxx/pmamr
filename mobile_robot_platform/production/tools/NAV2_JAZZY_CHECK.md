# Jazzy 插件参数核对（非行驶验收）

在 `production` 目录执行。Mac 用 OrbStack / Docker 的 Ubuntu 24.04 ARM64 测试容器；
不要用本机插件默认值覆盖现场配置。内网应在独立测试域、与生产相同的镜像和包版本上复跑。

```bash
# 仅首次创建本地环境；不映射宿主网络、不挂载源目录
N=nav-jazzy-check-01
docker run -d --name "$N" ros:jazzy-ros-base-noble sleep infinity
docker exec "$N" bash -ec 'apt-get update; DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends ros-jazzy-nav2-{planner,controller,velocity-smoother,collision-monitor,navfn-planner,smac-planner,dwb-controller,mppi-controller,regulated-pure-pursuit-controller}'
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

统一使用 StoppedGoalChecker，目标容差 0.10 m / 0.12 rad，持续停稳观察 0.5 s。
NavFn + DWB 试验组合将正向采样上限设为底盘可用上限的 0.5，路径和目标对齐前探距离 0.05 m，
GoalDist 权重 36，ObstacleFootprint 权重 0.12。两个 RPP 组合使用 1.4 m 接近减速距离；
Smac + RPP 采用 Dubins 搜索并旋转对准，不能生成倒车段，在需要倒车或狭窄工位可能无解。
这些是工具内的试验候选，非平台默认设置。`monitor_events` 仅记录收到的状态变更，
`*_age_s` 是本地收到指令后的时间，不是消息源时间；末帧观察不是故障归因。
