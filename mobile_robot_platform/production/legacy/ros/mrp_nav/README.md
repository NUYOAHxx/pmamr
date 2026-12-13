# Carter 官方基线与仓库单车闭环导航

**状态为静态接入，闭环待目标机验证。** 两套试验都以 Linux 上的 Isaac Sim 5.1.0 和 ROS 2 Jazzy 为目标。每次只在同一 ROS 域运行一套导航、定位、时钟和底盘控制。

## NVIDIA Carter 仓库基线

这条测试使用 Isaac Sim 5.1.0 的 Small Warehouse 和 Nova Carter。Isaac Sim 场景自带 ROS 2 Action Graph，ROS 侧直接运行官方 carter_navigation。地图 YAML/PNG、RViz 配置、Nav2 参数、AMCL、传感器和速度话题采用同一版本的官方示例。与下文的自建仓库九点试验分别运行。

### 准备

在配有 Isaac Sim 5.1.0 和 ROS 2 Jazzy 的 Ubuntu 24.04 图形工作站运行。ROS 环境需有 Nav2、RViz2、Fast DDS、pointcloud_to_laserscan、joint_state_publisher、colcon，以及系统 Python 的 psutil、NumPy、Pillow 和 PyYAML。脚本默认使用项目内 `IsaacSim-ros_workspaces/` 的 `IsaacSim-5.1.0` 版本。`ISAAC_ROS_WORKSPACES` 可显式覆盖，项目内目录缺席时兼容原 `pm` 同级路径。构建产物写到 `$HOME/carter_baseline_ws`，可用 `CARTER_BASELINE_WS` 指定目录。

~~~bash
bash ros/carter_baseline.sh check
bash ros/carter_baseline.sh build
~~~

### 先跑一个固定目标

1. 在 Isaac Sim 的 **Window → Examples → Robotics Examples → ROS2 → Navigation → Nova Carter** 加载官方 Small Warehouse 场景并点击 **Play**。仿真桥与 ROS 终端使用相同的 DDS 和 ROS 域。脚本默认 Fast DDS 和域 31，启动 Isaac Sim 前也设置 ROS_DOMAIN_ID=31，或为两端指定同一个空闲域。
2. 在终端运行 **bash ros/carter_baseline.sh nav**。该命令直接调用官方 carter_navigation.launch.py。在 RViz 确认固定坐标系为 map、地图可见、扫描与货架对齐，且 map → odom → base_link 可用。若初始位姿有偏差，用 **2D Pose Estimate** 对齐仿真车辆。
3. 确认车辆在官方 AMCL 默认起点约 (−6, −1, 180°) 后，用 **Nav2 Goal** 发往 (−7, −1, 180°)，或在同一 ROS 域的终端发送下方固定目标。如果场景实际起点不同，先在 RViz 选取近处可通行目标。两个坐标在官方占用栅格中均为自由格。

~~~bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=31
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: -7.0, y: -1.0}, orientation: {z: 1.0, w: 0.0}}}}' \
  --feedback
~~~

验收时记录 RViz 的规划路径、仿真实际行驶和停稳、动作最终状态 SUCCEEDED。同步核对 /clock、/scan、/chassis/odom 持续更新，/cmd_vel 能到达底盘。该基线的成功条件为示例场景中的闭环导航。五车九点和 3 mm/3° 判定是另一套验收。

### 官方一键示例

也可在退出前一轮后运行 **bash ros/carter_baseline.sh auto**。它直接运行 NVIDIA 的 `carter_navigation_isaacsim.launch.py`，启动 RViz，并由官方 `isaac_ros_navigation_goal` 发布随机目标。`gui` 默认指向 NVIDIA 资产服务器，也可传入 `gui:=/path/to/carter_warehouse_navigation.usd` 指定本地场景。指定 Isaac Sim 安装路径时追加 `install_path:=/path/to/isaacsim`。若场景已加载但自动目标未发出，待定位与导航节点就绪后使用上面的手动流程。

来源见 [NVIDIA 5.1 导航教程](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_navigation.html) 和 [一键启动说明](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_launch.html)。当前已核对官方源文件、地图和 USD 地址，闭环运行待目标机验证。

## 自建仓库九点试验

日常导航用上面的官方 Small Warehouse 地图和 RViz。旧九点任务的 USD、栅格、配准和目标是一套合成夹具，不能用官方 PNG 替换其中一项。仅复查历史夹具时显式传 `historical_fixture:=true`。

自建仓库保留整个 mobile_robot_platform，ROS 包通过显式 root 使用同一份源码和资产。无需父项目脚本。

### 来源和输入

- 已核对 [IsaacSim-ros_workspaces 的 IsaacSim-5.1.0 标签](https://github.com/isaac-sim/IsaacSim-ros_workspaces/tree/50de00358f220d790d17050c6368cfe9a9cb9f51/jazzy_ws/src/navigation)，源码为 Apache-2.0。官方 `carter_navigation.launch.py` 通过 Nav2 bringup 注入地图、参数和仿真时钟。这里从车型清单锁定同一份地图，使用原生 Nav2 节点和生命周期管理器。官方 `carter_navigation_params.yaml` 使用 NavFn、DWB、AMCL，里程计为 `/chassis/odom`，配置了前后 2D 激光和前置 3D 点云。本项目使用下述五车规划配置、真值桥的 `/odom` 和 `/scan`，按上游 Jazzy 参数显式关联行为服务的局部及全局代价地图与外廓。
- 参考 [Nav2 Jazzy 分支参数](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_bringup/params/nav2_params.yaml) 的插件名和结构，沿用父仓库 config/nav2_fab_narrow_params.yaml 的 Smac Hybrid、REEDS_SHEPP 和 MPPI 思路。未绑定 Nav2 补丁版本，未启用父项目的 Nvblox、旧行为树和定位启动脚本。规划、控制、代价地图、恢复和默认 NavigateToPose 行为树使用已安装的 Nav2。
- 场景与地图统一读取 assets/scenes/warehouse_01，五份车型清单共用 config/warehouse_01 中的场景描述和任务。地图 5 cm，world 与 map 重合。几何中心公共起点 (1.4, 1.4, 0°)，使用 [原九点姿态](../../config/warehouse_01/mission.json)。独立执行 G01 到 G09 一轮，未自动展开 profile.repeats。路径图和 paths.json 不进控制回路。
- 官方 `isaac_ros_navigation_goal/set_goal.py` 先发布初始位姿，再通过 `NavigateToPose` 依次发点并收结果。本项目复用同一个原生动作接口，由自己的任务机逐点复位、记录动作状态并按 GT 验收。复用 core.config、Kinematics、sim.vehicle_usd、warehouse.verify 的碰撞盒和地图一致性检查、studio.drive._advance 的连续旋转扫掠。离线基准与 [输出目录](../../runs/README.md) 分开保存。

## 后续在目标机运行

以下命令仅供后续联调。三终端都从 mobile_robot_platform 根目录开始，车型参数保持一致。目标机需事先具备 Isaac Sim 5.1.0 及其 OpenUSD、NumPy，以及 Jazzy、colcon、ament_cmake 和 [包依赖](package.xml)。ISAAC_SIM 指向目标安装目录。构建结果放在独立工作区，避免混入平台源码。

终端一使用 Isaac 自带 Python。等到打印 Waiting for mrp_nav 再启动 ROS 桥。

```sh
"$ISAAC_SIM/python.sh" -m sim.warehouse_loop diff
```

终端二使用系统 ROS Python。

```sh
source /opt/ros/jazzy/setup.bash
ROOT="$PWD"
mkdir -p "$HOME/mrp_ws"
cd "$HOME/mrp_ws"
colcon build --base-paths "$ROOT/ros/mrp_nav" --packages-select mrp_nav
source install/setup.bash
ros2 launch mrp_nav warehouse.launch.py root:="$ROOT" model:=diff historical_fixture:=true
```

终端三在生命周期节点全部 active 后运行。结果按批次存入 runs/nav2，逐点 JSON 给出判定，JSONL 保留帧序号、仿真时间、原始基座 GT、实测速度、命令、轮速、舵角和碰撞。更换车型需重启前两端。单个任务机独占该域，超时按目标 ID 取消。若受理回执丢失、目标 ID 未知，取消该域全部 NavigateToPose 目标并中止。

```sh
source /opt/ros/jazzy/setup.bash
source "$HOME/mrp_ws/install/setup.bash"
ros2 run mrp_nav trials.py "$PWD" diff
```

## 控制和反馈

|车型|原生规划和 MPPI|执行约束|
|---|---|---|
|diff、carter|Smac Hybrid + DiffDrive|拒绝横移，轮速受关节上限约束|
|mecanum、omni4|Smac 2D + Omni|原轮序、滚子角、手性和横移限速|
|dual_steer|Smac 2D + Omni 生成候选速度|按现有求解器制动、停转对舵、限角限速。相近命令短时保持轮向并投影最新速度，零速和反向立即退出保持。MPPI 未预测转舵延迟，可能频繁停车或超时|

- launch 读取实际外廓、导航余量、base_T_center、线速度和加速度限制，写入两个代价地图和控制器。全向全局规划为二维近似，矩形检查依赖局部 MPPI 与仿真扫掠。地图服务、规划器、控制器、行为服务、BT 由同一生命周期管理器启动。全局和局部地图均含静态、激光障碍和膨胀层。
- 唯一 TF 发布者为 bridge.py。静态 map → odom 恒等，动态 odom → base_link 来自 Isaac 原始变换，静态 base_link → laser 高 0.1 m。无 AMCL、SLAM 或二次 odom TF。桥使用仿真步进值发布 /clock，Nav2 与任务机使用仿真时间，墙钟用于断流保护。/odom 速度由相邻变换差分得到。/scan 为静态 USD 碰撞盒的理想平面射线，720 束、12 m、每六步一次。未连接 RTX、点云、真实传感器或动态物体。
- Nav2 /cmd_vel 使用 Jazzy Twist。桥在使能时新建订阅，接收时记录仿真与墙钟时间，通过本机 127.0.0.1:47651 同步传输带车型、帧序号、复位代次的 JSON 行。Isaac 端每步调用运动学、扫掠、写入运动学基座，推进 World 后读回 USD 变换。失联停止步进。缺少仿真、插件、地图、动作、清图服务、反馈、有效 TF 或时钟会报错，不提供离线替代。
- 每点撤销使能，经 /warehouse/reset (Trigger) 请求固定起点并比对回执，清两张代价地图，等待复位后新反馈和静止窗口。/warehouse/lease 续约，/warehouse/enable (SetBool) 开放控制。超过 0.2 s 未更新的非零命令、超过 0.5 s 未续约或碰撞均锁止，零指令按限速制动。动作超时先停驱动并请求取消，取消未确认或反馈断流则中止批次。每点 120 s 仿真时间和墙钟双上限，停车确认另留保护时间，超时不能通过。
- 原始 /gt_raw 与导航共用同一仿真真值源，验收独立读取原始帧并转换到几何中心，不使用 Nav2 估计误差。命令归零且连续 0.5 s 中心速度 ≤ 2 mm/s、角速度 ≤ 0.2°/s 后判定。Nav2 容差 4 cm、0.05 rad，最终通过还要求无碰撞、无超时、中心距离 ≤ 3 mm、最短角差 ≤ 3°。没有额外精停控制，不写终点位姿。扫掠首次相交记录障碍名和预计接触姿态并阻止穿透，锁存到下次复位。仅适用于当前落地静态箱体，未接 PhysX 动力学接触。
- Carter 车型取 assets/external/carter-audit 中的 carter.json 和 carter-audit.json 的实测包围盒、轮轴与关节名。中心 x 偏置约 −223.793 mm，名义轮径 280 mm，轮宽 85.6 mm，轮速 5.7 rad/s 为筛查假设，额外 3 mm 覆盖脚轮摆动。仅运动学整车，未驱动物理关节。本地审计列出缺失的部分传感器 ROS 层和材质，现有 sim.carter 严格校验可能拒绝加载。需补齐相容资产、复核外参和轴向，失败不回退到普通差速。
- package.xml 的维护人及许可字段为本地占位，分发前应确认。本文所有运行步骤、参数、碰撞覆盖和精度均待目标机实测。
