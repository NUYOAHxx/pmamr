# 单车单点正式验收

目标环境为 Linux 上的 Isaac Sim 5.1.0 独立安装和 ROS 2 Jazzy。每趟从四款参数化底盘或官方 Nova Carter USD 运动学对照中选择一款，只运行一台车、一趟 `NavigateToPose` 和随后独占控制的精停。Nav2 使用 Jazzy 已安装的公用 `navigation_launch.py`，不依赖 Carter ROS 应用包或旧项目。共享生命周期地图服务器发布 `/map`，Isaac 仿真步发布 `/clock`，实例按车辆名隔离其 TF、里程计、扫描、轮关节、速度和 action。GT 直接来自车辆 USD prim 的世界变换。

## 目录与旧版归档

日常运行、测试和提交只针对本目录。旧版完整快照已冻结在 [legacy/](legacy/)，仅供查阅和对照，不是新版运行依赖，也不随新版更新；旧版入口需在 `legacy/` 内按其自身 README 使用。旧版本机备份数据（历史 runs、清理前原件）保存在 `legacy/_local_archive_2026-12-13/`，不纳入 Git。旧版脚本若访问官方工作区，须显式设置 `ISAAC_ROS_WORKSPACES`。原始 Git 备份仍保留在 `archive/legacy-mobile-robot-platform` 分支。

## 正式输入

复制 [course.example.json](configs/course.example.json) 到目标机的试验配置路径并填写全部值。准备程序会拒绝缺字段、空路径、不可读资产、无效地图、缺配准或缺覆盖配置。相对路径相对于配置文件解析，地图 YAML 中的 `image` 相对于地图 YAML 解析，且必须指向 `map_image`（或旧 `map_pgm`）指定的同一张图片。`tests/fixtures/` 只用于本机测试。

| 配置 | 填写与验证 |
| --- | --- |
| `usd`、`physics_scene_prim`、`floor_z_m` | 本地、已审阅的正式 USD 及所有依赖。场景为 Z-up，单位为米，包含一个指定的 `PhysicsScene`。`floor_z_m` 是统一地坪的 USD 世界 Z。碰撞场景须静态、完全加载、无刚体运动或可执行 OmniGraph。实例化碰撞几何需先在正式输入的交付件中展开。 |
| `map_yaml`、`map_image` | Jazzy 静态 trinary 地图，使用平铺 YAML 字段、三元内联 `origin`，图片支持 8 位 PGM 或不透明灰度 PNG（含 RGB/RGBA 存储的灰度 PNG）。旧 PGM 配置仍可只用 `map_pgm`，与 `map_image` 互斥。地图栅格的 `origin` 偏航为零，坐标配准的旋转由下一项提供。起终点完整矩形足迹均须落在自由栅格内。 |
| `map_from_world`、`registration_anchors` | `[x, y, yaw]` 把 USD 世界平面坐标旋转后平移到 `map`。提供至少三处非共线、有独立实测地图坐标的 USD 锚点 prim。运行时逐点读取 USD 世界坐标并检查残差 ≤2 mm。锚点需要覆盖路线所在区域。 |
| `start_center_map`、`goal_center_map` | `[x, y, yaw]` 为几何中心的 `map` 位姿，长度单位米，角度单位弧度。间距大于 0.20 m。Nav2 和精停从同一个车型模型换算 `base_link` 目标。 |
| `coverage.review`、`floor_colliders`、`obstacle_roots`、`nonblocking_visual_roots` | 填写可追溯的场景覆盖审核记录。地坪使用碰撞 prim 的精确路径，只从车体碰撞查询中排除已审核地坪。其余启用的 collider 都归属障碍组，所有可见几何都须明确归类。对高度范围内的阻挡物，检查可见网格具有碰撞 API 或有同组代理包住其盒边界。只将确认可穿过或不影响车体的装饰归入非阻挡视觉组。 |
| `coverage.overlap_probes`、`ray_probe` | 碰撞探针的 XY 用地图坐标，Z 用 USD 世界高度，`half_extents_m` 为三轴半长。至少一个自由栅格空探针，每个障碍组至少在占用格布一个阻挡探针，合计必须命中每个启用的障碍 collider。激光探针在车型扫描高度水平发射，检查 collider 路径和实测距离区间。另由程序验证起终点地坪命中与车体空箱。 |

### 使用本地 Carter 官方地图

新版和旧版官方导航默认使用同一张 Small Warehouse 地图。模板不需填写地图字段：准备程序从本地 `IsaacSim-ros_workspaces/jazzy_ws/src/navigation/carter_navigation/maps/` 读取 `carter_warehouse_navigation.yaml` 和 `.png`，核对 5.1.0 原件的哈希，再将绝对路径冻结进运行目录。官方 checkout 不在项目旁边时，准备前设置 `ISAAC_ROS_WORKSPACES` 指向 checkout 根目录。缺失或哈希不符会拒绝，不回退到示例地图。

若需要其他场景，必须同时显式指定一对匹配的 YAML 和图片。例如正式 course 文件放在 `production/` 根目录时，以下字段显式选择医院地图：

```json
{
  "map_yaml": "../IsaacSim-ros_workspaces/jazzy_ws/src/navigation/carter_navigation/maps/carter_hospital_navigation.yaml",
  "map_image": "../IsaacSim-ros_workspaces/jazzy_ws/src/navigation/carter_navigation/maps/carter_hospital_navigation.png"
}
```

如果 course 存放在别处，请填写相对于它的路径或绝对路径。准备、Isaac 和 Jazzy 环境都须能读取原件；读取 PNG 的 Python 环境都须已有 Pillow（PGM 无此依赖）。程序不复制/改写地图，也不自动下载。地图选择与车型独立；使用某张地图时仍需提供相匹配的本地 USD 场景、实际配准锚点和安全起终点。预检会逐栅格核对 Jazzy 发布的 `/map`，不一致不发目标。

## 车型选择与试验参数

正式配置必须显式填写 `vehicle.model`，可选值见下表。`base_link` 为地面基座，X 向前、Y 向左；车体几何中心由固定偏置 `(center_x, center_y)` 定义。下表所列未有实车依据的尺寸、轮位、旋向和限值均为**试验默认值**，接入前须测量并核对。默认车身 810 × 510 × 650 mm，轮径 150 mm，轮速上限 18 rad/s；碰撞与 Nav2 足迹会另外纳入轮组及完整转舵行程，不以车身宽度代替整车外廓。

| `vehicle.model` | 布置与默认几何 | 执行 / Nav2 配置 |
| --- | --- | --- |
| `differential` | 驱动轴中点是基座，左右轮 Y = ±210 mm、轮宽 40 mm、几何中心前偏 120 mm。 | 只接受 `(vx, wz)`，拒绝横移。NavFn + DWB，Y 方向一档零速度。 |
| `mecanum` | 四角轮位 `(±270, ±205) mm`，轮宽 50 mm、滚子 45°。按左前、右前、左后、右后顺序的滚子手性为 `[-1,+1,+1,-1]`（正负定义为逆解的 Y 系数）。 | 四轮滚动约束映射 `(vx, vy, wz)`；NavFn 的 A* + 启用 Y 采样的 DWB。 |
| `orthogonal_omni` | 四角轮位 `(±250, ±185) mm`，轮宽 40 mm。滚动方向按对角配对：左前/右后 −45°、右前/左后 +45°，两组正交。 | 按各轮滚动方向投影接地点速度；NavFn 的 A* + 启用 Y 采样的 DWB。 |
| `dual_steer` | 左前 `(245, 200) mm`、右后 `(−245, −200) mm`，轮宽 48 mm。独立零偏置转轴，零舵角沿 +X，舵角 ±105°、初始舵速上限 90°/s、壳体半径 38 mm。 | 每轮按局部接地点速度选可达舵角和轮速符号。大角度切换先刹停再对舵；一轮不可达则不执行目标速度。NavFn 的 A*，DWB 使用横向采样并给转舵更长的进展窗口。 |

`vehicle.overrides` 可覆盖车身尺寸、几何中心偏置、挂点高度和速度限值，也可按轮名覆盖 `x`、`y`、`yaw`、`radius`、`width`、`motor_sign`、`max_rad_s`、`roller_hand`、`roller_angle`、`steer_min`、`steer_max`、`steer_rate`、`joint_radius` 中适用于该轮的字段。使用米、弧度、秒；轮名是 `Left` / `Right`，或 `FrontLeft` / `FrontRight` / `RearLeft` / `RearRight`（双舵只用 `FrontLeft`、`RearRight`）。例如：

```json
{"vehicle":{"model":"dual_steer","overrides":{"center_x":0.07,"center_y":-0.02,"wheels":{"RearRight":{"motor_sign":-1,"radius":0.076}}}}}
```

轮位、挂点、USD 几何、地图预检、Nav2 多边形足迹、扫掠、精停和验收都使用同一冻结参数。默认前进 0.8 m/s、后退 0.5 m/s、偏航 60°/s、线加减速 0.5 m/s²、角加减速 2 rad/s²，精停平面合速度 ≤0.05 m/s，三款全向车型横移上限 ≤0.5 m/s。任一轮触及轮速上限时按同一比例缩放车体指令，保留运动方向；所有车型都拒绝出平面命令。

## 选择 Nav2 规划器和控制器

在正式 course 的顶层 `navigation` 字段分别选择全局规划器和局部控制器：

```json
{"navigation": {"planner": "smac", "controller": "mppi"}}
```

| 字段 | 可选值 | 车型与行为 |
| --- | --- | --- |
| `planner` | `navfn`（默认）、`smac` | `smac` 对差速和 Carter 使用 Hybrid-A*，对全向车型使用 Smac 2D；2D 路径不保证转舵可行。 |
| `controller` | `dwb`（默认）、`mppi`、`rpp` | MPPI 对差速和 Carter 使用 `DiffDrive`，对全向车型使用 `Omni`。RPP 只允许用于差速和 Carter，因为它不发横移命令。 |

可以选 `smac + mppi`、`smac + rpp`、`navfn + rpp` 等兼容组合。RPP 的路径跟踪仅前进：与 Smac 配对时采用 `DUBIN`；Smac + MPPI/DWB 的差速路径允许 `REEDS_SHEPP` 倒车。Hybrid-A* 最小转弯半径初值是 0.40 m，需要现场调参，不代表实车最小半径。MPPI 的 `Omni` 不预测双舵轮对舵所需时间，执行器仍可能先停车对舵。

默认 NavFn 和 DWB 参考同一官方包的 `params/carter_navigation_params.yaml`：沿用 NavFn 的 10 Hz 期望频率、DWB 的 20 Hz 控制频率、1.7 s 默认预测窗口及路径对齐和终点转向设置。`production` 保留更严格的未知区策略、实际多边形足迹和车型速度上限，不直接加载官方整份 YAML（其中含 AMCL、原生传感器话题及其他专用节点）。Smac、MPPI 和 RPP 是独立可选配置，并非原官方 YAML 的默认组合。

每次更换组合要准备新的 `RUN`；生效配置与插件参数冻结在 `case.json` 和 `nav2.yaml`，不改变速度链、碰撞锁停和独立精停验收。目标 Jazzy 环境须具备所选插件包（例如 `nav2_smac_planner`、`nav2_mppi_controller` 或 `nav2_regulated_pure_pursuit_controller`）；启动会检查包是否可见。选型和参数已做本机静态检查，插件加载、控制周期及路线效果须在目标 Linux 实测。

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
colcon build --base-paths src --packages-select mrp_bringup
source install/setup.bash
export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch mrp_bringup single_course.launch.py --show-args
```

在独立 Isaac 终端启动 USD 运行时。Kit 首先完成场景、碰撞覆盖、配准和探针检查，然后创建 socket。可加 `--gui` 观察场景，场景内容在 trial 中必须保持静态。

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
| `case.json`、`manifest.json`、`nav2.yaml` | 生效配置、车型参数、输入哈希、地图内容签名及实际使用的 Nav2 参数。 |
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
