# 移动机器人仿真平台 · 新手与内网迁移手册

**先在随包地图验证**　打开 Studio 新建项目，选择默认的 FAB 现场 · fab_map_true · 25 mm。单车初始航向 0°，起点 (1.5, 6)，终点 (5, 6)。多车示例预置差速、麦克纳姆各一辆，全队精停默认关闭。先核对地图、车辆和导航参数，再按需要开启精停。直接运行二维预演无需 USD。完整接入按 [内网部署](DEPLOY_NAV.md) 操作。当前已知失败和样本边界见[现场地图核验](docs/studio/site-map-review.md)。

**切换场景**　新建、自动调参和单点、方向、六站批测默认使用现场图。单点、六站和方向批测可显式传 `--scene fab` 对照历史合成场。下文三机台几何、杆间隙、六面及十二面样例只对该合成场有效。现场设备位置须由使用方核对。

[Full Kit 工作台操作手册](WORKBENCH.md) · 任务编辑、连续测试恢复、三维筛选和选型报告。

**现场尺寸搜索**　请先读 [内网搜索、细筛、闭环复核与重测](SITE_SEARCH.md)。可直接引用已有仓库配置和九点文件，也可填写 [现场模板](configs/site-scan.example.json)。下方 FAB 仅用于离线示例。

准备实车对照或汇报时，参阅 [仿真与实车差距分析及验证方案](SIM_TO_REAL.md)。可在 production 根目录运行 `python3 -B -m tools.sim2real_examples` 复算报告中的示例。

MRP 代表 Mobile Robot Platform（移动机器人平台）。`$MRP` 是存放 production 目录绝对路径的环境变量，`mrp_bringup` 是启动 ROS 侧服务的包名。

适用目录为 `mobile_robot_platform/production/`。下文中的相对路径都从这里算起。代码面向同一台 Linux 主机上的 Isaac Sim 5.1.0 和 ROS 2 Jazzy。车队入口允许 2–9 车，每车一次单点任务。实际并发上限、避障效果和定位精度有待目标机验证。本项目用于仿真，勿直接接入实体驱动器。

<a id="fab"></a>
## FAB 三机台测试

三台同尺寸 NXP 机台各有三根圆头杆，杆间夹角约 60°。每个夹角内可选两种停靠朝向。车头朝选定杆的侧面，车身纵轴垂直于杆轴。每趟独立复位。图中黄色为停车姿态，绿色虚框为默认差速车完成转向和倒出后的位置。场景 14.97 × 7 m，栅格 10 mm。尺寸为示意值。

| 位置 | [A 外杆内侧](scenes/FAB/plan.svg) | [B 中杆侧面](scenes/FAB/middle.svg) |
|---|---|---|
| 每台左夹角 | 120° | 0° |
| 每台右夹角 | 60° | 180° |

角度从地图 +X 逆时针计算。三台机台依次对应 P01/P02、P03/P04、P05/P06。后缀 A 或 B 指定杆面。six.json 仅测 A，faces.json 测 A 和 B，sizes.json 对全部 12 个停靠位做尺寸对比。

差速车坐标 +X 朝车头，+Y 朝左。驱动轴中点为控制原点，默认两轮在车身中心前 120 mm，轮距 420 mm。若实测轴心距车头 260 mm，车长 840 mm，则 center_x = 0.260 − 0.840/2 = −0.160 m。大幅前移可能与前随动轮回转区冲突，必须按实际安装调整。尺寸联动会按比例缩放轮位和偏置，保持轮径不变。旧批次只按冻结快照复算，换布局后重新 prepare。

在 production 下运行以下命令。宿主和容器使用同一个共享路径，需有 Pillow 读取 PNG。每条命令使用新的输出目录。

```bash
python3 -B -m vehicle_core.batch screen --config scenes/FAB/sizes.json --root /work/mrp/runs/fab-screen
python3 -B -m vehicle_core.batch prepare --config scenes/FAB/six.json --root /work/mrp/runs/fab-six
```

查看 fab-screen/results.html。按下文 station 流程启动同机容器服务，在 Full Kit 打开 scenes/FAB/FAB.usda，停止时间线，选择已准备的 /work/mrp/runs/fab-six 并 Attach、Play。也可以跳过第二条命令，在面板用 six.json 和新的空路径执行 Prepare batch。不要对同一目录重复准备。

**夹角工位进出测试**　FAB 的 `clearance_m.static = 0.10` 给整车包络前后左右各加 100 mm，包括轮组转向行程和载荷外伸。Nav2、栅格预检和 PhysX 使用同一净距。车头停靠目标取 120 mm，给 10 mm 栅格、配准和精停留余量。地面检查的 10 mm 单独设置。其他内网场景需在自己的 course 文件设置静态净距并重新准备。

1. 三份批测配置启用 `adaptive_entry: true`。准备时按地图搜索，首选法向距离由 `entry_distance_m` 指定，取 80–600 mm 的 10 mm 整数倍。FAB 从 250 mm 每次缩短 10 mm，最低到 80 mm。这是预停到目标的行程分量，任何位置仍须满足 100 mm 静态净距。差速及 Carter 保持直进直退。麦轮和正交全向可沿杆侧移，双舵先检查舵角可达，实际对舵完成后才驱动。
2. 对每个候选检查整段平移扫掠、左右 90° 转动和沿杆倒出空间。转动以实际控制原点为轴，按角度区间扩张包络并递归细分。无解会拒绝该点。只要求选定方向能转，报告中 goal_spin 为预停处完整 360° 的额外诊断。搜索发生在准备阶段，运行中遇阻锁停，不临时换点。
3. Nav2 到预停位，精停对准后 insert 保持车头垂直于杆，按选定方向低速接近。横向偏离轨迹超过 2 mm、方向偏差超过 0.0006 rad 或过冲超过 2 mm 时中止该点。RViz 车模图层的青色箭头表示切入，橙色箭头表示转后倒出。
4. settle 静止后在 exit 第一帧保存 arrival.json，核对指定杆、机台距离、3 mm 和 3°。沿原路回预停位并停稳，在 turn 阶段转 90°，depart 阶段沿杆倒出一个包络车长。各段使用实际速度、扫掠和制动检查。独立验收复算原始 GT，全程要求零碰撞。倒出一车长不保证已经进入主通道。
5. results.csv 的 back_m、lateral_m、attempts、turn_rad 给出选点结果。dock_passed、exit_passed、turn_passed、depart_passed 分别记录停靠、退回、转向、倒出。exit_s 含转向及倒出。未完成时查看 failed_phase 和 pre_exit_front_mm。final_center_map 仍表示停靠位置。

固定对照可关闭 adaptive_entry 并保留 entry_distance_m，此时只执行固定距离进退。删除这两个字段则停靠后结束。单点 course.json 只到站，测试转出请用批测配置。RTF 5% 时，仅以 0.05 m/s 倒出 840 mm 就需要至少 336 秒现实时间，建议先复制 six.json 到同目录，仅保留一个目标测试。

sizes.json 覆盖四种参数化底盘，每种 840 × 510 × 612、900 × 600 × 650、950 × 680 × 680 mm。正式批跑时将 prepare 的配置换成 sizes.json 并给新目录。沿杆轴从分叉中心量 1450 mm，以该处的杆侧面为基准，车头净距默认 120 mm。按具体 Claw 路径核验，接近错误的杆不能通过。更换现场地图需实测杆面位置、方向和净距后重新准备。

[fit.csv](scenes/FAB/fit.csv) 的 opposite_wall_mm 和 staging_opposite_mm 分别给出停靠和固定后退 250 mm 对照时车尾角到对面杆延长侧壁的保守法向净距。未扣除安全距离，未计入转向。实际预筛使用完整栅格，进出时仍逐帧扫掠。

修改 [fab.example.json](configs/fab.example.json) 的 opening_deg、along_claw_mm、front_gap_mm 可统一调整分叉角度、沿杆位置与车头间距。生成器 vehicle_core/fab.py 同源输出 USD、静态栅格、探针、杆面任务和尺寸表。第一目标需放得下默认差速车，输出目录必须未创建。

```bash
cp configs/fab.example.json /work/mrp/fab-custom.json
# 修改副本后执行
python3 -B -m vehicle_core.fab --config /work/mrp/fab-custom.json --out /work/mrp/FAB-v2
```

整批已结束时，只重测有完整失败记录的点。以下操作保留原始记录，排除预检拒绝项、通过项和未运行项。中途停批先用 retry 恢复。若地图、车辆或算法改变，请新建批次。

```bash
python3 -B -m vehicle_core.batch retry-failed --root /work/mrp/runs/fab-six --new-root /work/mrp/runs/fab-retest
```

FAB 默认开启 low_rtf。vehicle_core/recorder.py 将原始 GT 逐帧交给每车一个后台线程，按序落盘，最多积压 128 帧。写入错误或队列满会停止试验，退出前排空并核对异常。results.csv 的 nav_yaw_reversals_per_m 和 nav_rotation_rad_per_m 仅统计导航段，分别表示每米偏航换向次数和累计转角。只对比相同路线和车型，正常转弯也会增加指标。

## 1. 第一次使用

**Course** 在项目中指一趟试验的配置。它描述在哪个场景、用哪张地图、哪种车、从哪里到哪里、如何确认地图和碰撞检测有效。文件可以叫 `warehouse.json`，文件名无需出现 course。

| 术语 | 在本项目中的含义 |
| --- | --- |
| USD | Isaac 打开的三维场景或车辆模型，包含几何、变换与引用 |
| Map | Nav2 使用的二维栅格地图。一份 YAML 描述坐标和阈值，一张 PNG 或 PGM 保存像素 |
| GT | 从 USD 世界位姿读出的仿真真值，经过坐标配准得到地图位姿 |
| TF | 坐标变换。每台车都有自己的 odom、base_link、laser |
| Footprint | 在地面上包住车身、轮组和转舵范围的导航轮廓 |
| Costmap | 代价地图。静态墙体、实时扫描及膨胀层决定哪些位置可通行 |
| Nav2 | ROS 2 导航系统。规划器找路，控制器生成速度指令 |
| RViz | 观察地图、模型、扫描、规划和实际轨迹的工具。正式任务由程序下发 |
| RUN | 每次试验新建的短路径目录。保存输入快照、进程通信端点和证据 |
| RTF | 仿真秒数除以现实秒数。RTF 为 0.2 时，仿真推进 10 秒约需现实 50 秒 |

推荐先做离线自检，再用差速车跑单点，接着做两车平行、同向跟车和交叉口试验。最后才增加车型与数量。没有完整的 NVIDIA 车辆资产时，可先用四款参数化车型。

## 2. 系统架构

```mermaid
flowchart TB
  C[单车场景配置] --> P[准备与校验]
  F[可选车队配置] --> P
  P --> R[每车独立的 case / nav2 / replan / manifest]
  R --> K
  R --> L
  subgraph K[内网已有 Full Kit 进程]
    K1[手动打开整场 USD] --> K2[MRP 扩展核对场景并挂载临时车辆层]
    K2 --> SC
    K3[用户点击 Play] --> T
    SC[共享 USD 场景与物理时钟] --> S[每车静态场景射线及其他车包络]
    T[集体放行与冲突预测] --> D[每车运动学及加减速]
    D --> H[静态扫掠及所有车辆两两扫掠]
    H --> U[统一提交车辆位姿并读回 GT]
    U --> S
    U --> T
  end
  subgraph L[一个 ROS 2 启动入口]
    M[内网已有 YAML 和 PNG] --> ML[共享 /map 静态层]
    ML --> N[按命名空间隔离的 Nav2]
    B --> SL[scene_scan 固定场景层]
    B --> VL[planning_scan 独立车辆层]
    SL --> N
    VL --> N
    B[每车 trial 和 bridge] --> N
    N --> V[速度平滑和碰撞监控]
    V --> B
    B --> O[RViz 全队三维模型和逐车路径]
  end
  S -->|每车一个 Unix socket| B
  B -->|速度与心跳| T
  U --> E[原始 GT 与仿真结果]
  B --> E
  E --> A[逐车复算和车队同步验收]
```

同一物理步先收集全部车辆的当前状态和命令，再预测让行、计算各车候选运动、检查静态障碍及车辆间的相对扫掠。检查通过后才逐个写入同一仿真步，完成全部写入后才计算其他车辆的扫描投影。若任一步发生异常，停止推进整队并记录失败。故障中途没有提交完整帧时，该趟不能通过验收。

### 单车任务流

```mermaid
flowchart TD
  A[验证文件和资产] --> B[加载 USD 并做 PhysX 覆盖检查]
  B --> C[接通时钟 TF 地图 扫描和 Nav2]
  C --> D[清旧目标和速度并申请复位]
  D --> S{共用起点}
  S -- 否 --> T[各自在起点复位 等待全队就绪]
  S -- 是 --> E{全队已申请且轮到本车且起点安全}
  E -- 否 --> P[在车位等待并保持感知与心跳]
  P --> E
  E -- 是 --> R[本车复位到共同起点]
  T --> V[核对 GT 和 TF 及新扫描]
  R --> V
  V --> F[本车下发 NavigateToPose]
  F --> G[每秒请求全局重规划并持续局部跟踪]
  G --> H{是否发生预测冲突}
  H -- 是 --> I[让行制动 持续观察与重新规划]
  I --> G
  H -- 否 --> J{导航返回}
  J -- 进行中 --> G
  J -- 失败或超时 --> X[中止并保存原因]
  J -- 成功 --> K[收回导航控制权并等待停稳]
  K --> L[精停 收集静止窗口]
  L --> Q[等全队结束并离线复算]
```

### 数据及坐标

- 共享 `/map` 与 `/clock`。字典序最小的车名负责在 ROS 发布 Isaac 时间。该车完成任务后继续发布，直至全队结束。
- 每辆车使用 `/<车名>/tf`、`tf_static` 和独立导航节点。坐标链为 `map → robot01/odom → robot01/base_link → robot01/laser`。GT 模式不启动 AMCL 或 SLAM。
- 车名以下均以 `robot01` 举例。速度依次经过 `cmd_vel_nav → cmd_vel_smoothed → cmd_vel`，以带仿真时间戳的 TwistStamped 接入。精停阶段不接受 Nav2 的速度。
- 起点和目标是车体几何中心，角度为弧度。配置按 `[x, y, yaw]` 排列。导航使用控制原点，复算时再转回几何中心。非零偏置车辆旋转时不能把两者混用。
- 车辆通过本机 Unix socket 交换数据，无需在 Isaac 的 Python 中安装 rclpy。两个进程必须能访问同一路径。多车指多个仿真实例，当前不支持跨主机分布式部署。

## 3. 目录及文件索引

```text
production/
├── README.md、GUIDE.md、.gitignore
├── configs/                  配置模板和 Nav2 参数
│   └── nav2/                 5 个车型目录、5 份调参 JSON 和行为树
├── vehicle_core/             共享逻辑、任务准备和交通协调
├── isaac_runtime/            Isaac Sim 端
├── exts/mrp.fullkit/         当前 Kit 场景的扩展入口
├── ros2_ws/src/mrp_bringup/  ROS 2 包
├── evaluation/               验收和证据复算
├── tests/                    离线测试与合成夹具
└── legacy/                   旧版归档，内网运行不需要
```

### 根目录与配置

| 路径 | 用途 |
| --- | --- |
| `README.md` | 车型参数、地图要求、单车命令和验收阈值 |
| `GUIDE.md` | 本手册。第一次部署、车队调试、文件定位 |
| `.gitignore` | 排除构建缓存和 dist 交付目录 |
| `configs/course.example.json` | 单车正式配置模板，也提供车队共用的场景设置 |
| `configs/batch.example.json` | 单车尺寸、工位与重复次数的组合试验模板 |
| `configs/selection.example.json` | 车型、三维尺寸范围、载货和全局规划器与局部控制器组合 |
| `configs/mission.example.json` | 连续工位、任务依赖、分轮重分配、优先级和避让点 |
| `configs/dynamics.example.json` | 轮速参考、车体与货物质量、轮胎摩擦、驱动器试验参数 |
| `vehicle_core/mission.py` | 选车、插单、保留未派单车辆占用、上轮 GT 到下轮起点交接 |
| `vehicle_core/recovery.py` | 检测持续相持，协调单个退让动作及通行后恢复 |
| `vehicle_core/aisles.py` | 从静态规划栅格识别窄道和交叉口，生成交通区报告与待审核临停候选 |
| `isaac_runtime/sensors.py` | Full Kit 原生 RGB 和 RTX 点云采集及帧摘要 |
| `isaac_runtime/dynamics.py` | 独立 PhysX 车体、轮胎及关节装配，记录实际运动和轮滑 |
| `tests/test_p3.py` | 5% RTF 时序、故障、退让、任务交接及动力学输入测试 |
| `tests/test_aisles.py` | 窄道识别、旋转交通区、候选过滤、退让前置条件及 auto_zones 回归 |
| `configs/fleet.example.json` | 两车起点、任务、优先级、允许车辆与交通区模板 |
| `configs/fleet.shared.example.json` | 共用起点、独立停车位和错峰放行模板 |
| `configs/fleet.five.example.json` | 五车型模板，含 Carter 标定结构。需自行填写本地 USD 路径和点位 |
| `configs/carter.vehicle.example.json` | Carter 固定变体、标定、关节映射。替换整个 vehicle 对象 |
| `configs/nav2/replan.xml` | 在跟踪期间周期请求 ComputePathToPose，供 NavigateToPose 使用 |
| `configs/nav2/differential.json` | 差速采样、预测与 RPP 前视 |
| `configs/nav2/mecanum.json` | 麦克纳姆横向采样与预测 |
| `configs/nav2/orthogonal_omni.json` | 四角全向轮采样与预测 |
| `configs/nav2/dual_steer.json` | 双舵轮的进展时限和预测窗口 |
| `configs/nav2/carter.json` | 官方车型对照参数 |

同名子目录合计 39 份完整 YAML。每份都是默认尺寸、默认车名 robot01 的一套完整 Nav2 节点参数。下面每个文件名都相对于对应车型目录。

| 文件名 | 车型范围 | 功能 |
| --- | --- | --- |
| `navfn_dwb.yaml` | 全部五款 | NavFn 路径与 DWB 速度采样 |
| `navfn_mppi.yaml` | 全部五款 | NavFn 路径与 MPPI 预测控制 |
| `navfn_rpp.yaml` | 差速、Carter | NavFn 路径与前向纯追踪 |
| `smac_dwb.yaml` | 全部五款 | Smac 路径与 DWB |
| `smac_mppi.yaml` | 全部五款 | Smac 路径与 MPPI |
| `smac_rpp.yaml` | 差速、Carter | Smac Hybrid 的前进路径与 RPP |
| `lattice_dwb.yaml`、`lattice_mppi.yaml` | 全部五款 | 与默认 25 mm 图匹配的运动基元 |
| `lattice_rpp.yaml` | 差速、Carter | 基元规划与纯追踪 |
| `navfn_nmpc.yaml`、`smac_nmpc.yaml`、`lattice_nmpc.yaml` | 双舵轮 | NMPC 和 MPPI 巡航，需 mrp_terminal |

Smac 在差速和 Carter 使用 Hybrid，其余使用 2D。MPPI 按车型选 DiffDrive 或 Omni。双舵轮在执行层仍受舵角和舵速限制。修改车型 JSON 或参数生成器后重新导出。正式任务按当前车名和尺寸重新生成，仅读取运行目录里的冻结文件，直接修改导出物不会改变任务。

### Python 模块

| 文件 | 负责内容 |
| --- | --- |
| `vehicle_core/course.py` | 校验本地输入、地图栅格、足迹、配准、覆盖配置。写入和验证快照 |
| `vehicle_core/fleet.py` | 批量准备同场景多车任务，验证成员清单和共用场景 |
| `vehicle_core/traffic.py` | 一对一分配、路线冲突预判、交通区协调、车间射线和相对扫掠 |
| `vehicle_core/clearance.py` | 停稳后四面净距、机台归类、查询记录与离线复算 |
| `vehicle_core/workbench.py` | 联动轮位、检查尺寸、按机台表面点换算停车中心和验收间距 |
| `vehicle_core/batch.py` | 生成独立试验、按顺序启动 ROS、汇总轨迹和重试未完成项 |
| `vehicle_core/experiments.py` | 展开尺寸、载荷、算法和指定候选 ID，排除不适用的 RPP 组合 |
| `vehicle_core/screening.py` | 栅格障碍距离、通道瓶颈上界、转身空间检查 |
| `vehicle_core/telemetry.py` | 扫掠余量、最近障碍、仿真和现实时间、控制指令延迟 |
| `evaluation/comparison.py` | 按工位叠加轨迹、统计候选尺寸、按载荷排名 |
| `vehicle_core/departure.py` | 从上一帧真值判断队首车能否进入共用起点，供仿真和离线回放使用 |
| `vehicle_core/model.py` | 车体、轮位、方向、速度、几何中心变换、正逆运动学 |
| `vehicle_core/drive.py` | 限速、加减速、舵轮对准、积分、扫掠距离、GT 精停 |
| `vehicle_core/stability.py` | 按仿真时间确认速度方向反转，抑制短时反复换向 |
| `vehicle_core/protocol.py` | Unix socket 分帧、应答序号、控制权转换、断流锁停 |
| `vehicle_core/perception.py` | 三层虚拟扫描、最近距离投影与 XYZ 点云打包 |
| `vehicle_core/visual.py` | Sim 与 RViz 共用的车体、车轮、滚子、舵轮支座几何 |
| `vehicle_core/carter.py` | Carter 几何与资产哈希、控制映射和审计校验 |
| `vehicle_core/nav_config.py` | 将车型、足迹、限速和插件组合生成为 ROS 参数 |
| `vehicle_core/export_nav2.py` | 生成或校验 39 份默认参数文件 |
| `exts/mrp.fullkit/config/extension.toml` | Kit 扩展声明、模块与依赖 |
| `exts/mrp.fullkit/mrp_fullkit/__init__.py` | 扩展窗口、绑定当前 Stage、临时图层、物理回调和退出 |
| `isaac_runtime/hosted.py` | 接入、预热、物理时钟核对、断流保护和退出记录 |
| `isaac_runtime/run.py` | 共用单步控制、各车通信、放行、运动检查、原始证据及本地独立入口 |
| `isaac_runtime/scene.py` | 复用当前 USD 或独立加载，校验配准与静态覆盖，生成车辆、读取真值并查询 PhysX |
| `isaac_runtime/carter.py` | 隔离官方资产的原生物理和传感器，插入官方几何并回读轮角 |
| `evaluation/verify.py` | 统一验收入口，逐车检查时序、速度、轮组、碰撞和停稳窗口 |
| `evaluation/fleet.py` | 对齐多车时间戳，检查集体复位、放行和每一帧车间扫掠 |

### ROS 包

下列路径相对 `ros2_ws/src/mrp_bringup/`。

| 文件 | 用途 |
| --- | --- |
| `package.xml` | ROS 包信息、消息与执行依赖 |
| `setup.py` | 安装 Python 包、launch、RViz 和 single_trial 入口 |
| `setup.cfg` | ROS 可执行脚本的安装位置 |
| `resource/mrp_bringup` | ament 索引标识，空文件也要保留 |
| `launch/single_course.launch.py` | 单车和车队共用入口。按运行目录自动识别，建立一套共享地图和逐车导航 |
| `mrp_bringup/__init__.py` | Python 包入口标识 |
| `mrp_bringup/bridge.py` | 消息转换、时钟、TF、扫描、里程计、轨迹、车队图层、命令和诊断 |
| `mrp_bringup/trial.py` | 清目标、复位、发导航动作、精停、失败取消及 ROS 证据 |
| `rviz/single_course.rviz` | 观察模板，启动时替换当前实例的目标坐标系 |

### 测试目录

| 文件 | 用途 |
| --- | --- |
| `tests/test_production.py` | 正式输入校验、差速、断流、碰撞、原始证据、启动接口 |
| `tests/test_variants.py` | 全向正逆解、双舵限位、换向与车型切换 |
| `tests/test_carter.py` | 官方车型标定、错误输入拒绝及证据 |
| `tests/test_map_rviz.py` | 地图加载、官方地图哈希与只读 RViz |
| `tests/test_nav_selection.py` | 插件组合与 39 份导出参数一致性 |
| `tests/test_visual_profiles.py` | 参数加载、几何、轮角与显示连接 |
| `tests/test_obstacles.py` | 三层扫描投影、重规划行为树与隔离 |
| `tests/test_fleet.py` | 分配、优先级、跟车、预测、同步复算、真实本机 socket 和替代场景 |
| `tests/test_clearance.py` | 旋转车身、偏置、突出物、墙体遮挡、安全余量与证据异常 |
| `tests/test_workbench.py` | 地面薄层、预览尺寸、目标换算、批次交接、重试与路径长度 |
| `tests/test_selection.py` | 尺寸矩阵、货物外伸、离线窄道、最近扫掠、延迟复算和推荐条件 |
| `tests/test_hosted.py` | 替代 Kit 主机测试挂载、运行、异常与资源清理 |
| `tests/test_review.py` | 指令重放、传输超时、地图和原始证据损坏、任务交接、批测报告与动力学回放保护 |
| `tests/fixtures/course.unit.json` | 只用于离线逻辑测试的场景参数 |
| `tests/fixtures/map.yaml`、`map.pgm` | 合成地图描述和像素 |
| `tests/fixtures/parse-only.usda` | 只供解析测试，不能用于正式场景验收 |

`legacy/` 为旧版本冻结快照，单独的说明在该目录内。生产运行无需复制旧版、旧的 runs 或其本地备份。

## 4. 内网迁移清单

### 只允许复制文本时

推荐使用 `dist/production-parts.zip`。这是给**外网发送端**的一次下载，内网只粘贴文本即可。内网使用 Python 3.9 或更新版本及标准库 lzma，接收和解包不需要浏览器、pip 或网络。

#### 发送与接收

1. 在发布机核对可信发布记录中的 `production-parts.zip.sha256`，解压后打开 `production-parts/offline_copy.html`。已有仓库时可直接打开 `dist/production-parts/offline_copy.html`。页面不上传或执行所选内容。只在允许通过剪贴板传输项目的环境使用。
2. 点击选择文件，在同一 production-parts 目录全选，也可多选 `00-index.txt` 和全部 `part-*.txt`。页面按索引顺序检查各片、总字节数及完整 TXT 的 SHA-256。请把页面上显示的索引摘要与可信发布包的 `SHA256SUMS` 对照。摘要检查用于发现复制损坏，来源仍须可信。
3. 在内网新建一个空目录。点「复制索引」，在内网编辑器中单独保存为 `00-index.txt`。使用 UTF-8 无 BOM、LF 行尾和一个末尾换行。索引列有各片文件名、顺序、UTF-8 字节数及 SHA-256，并内含标准库还原程序。运行前在该目录执行 `sha256sum 00-index.txt`，逐位核对索引摘要。不同就先修正保存方式或重贴索引。
4. 新建同目录 `inbox.txt`。从第 1 片开始，每次点一次复制，把整块粘贴到文件末尾。保留自动附带的编号行。页面自动选择下一片，绿色仅表示已送到本机剪贴板。可点击编号重选，避免向终端直接粘贴数据。关闭自动格式化、字符替换和硬换行，按 UTF-8 保存。
5. 可随时运行第一条检查命令。提示 Missing 表示缺片，Damaged 表示损坏。重新选择对应编号并追加到 inbox.txt 末尾，不用删除旧块。相同版本可乱序，重复的完整片只计一次。误混其他版本时，请将不同版本分开存放。全部通过后再执行还原。

```bash
python3 -I 00-index.txt --check
python3 -I 00-index.txt ./production
cd production && sha256sum -c SHA256SUMS
```

接收目录内会生成逐字节一致的 `production-copy.txt`，再还原至新的 `production/`。已有不同的整包、已有解包目录均不会覆盖。只需合并时省略目标目录。换版本时新建空目录，另行保存 INPUT、RUN 和项目数据。解包后继续按[部署说明](DEPLOY_NAV.md)准备运行依赖并同步 Studio、ROS 容器和站点。

#### 无法使用复制页时

原始 `part-*.txt` 为自解包文件的连续切片，不含编号头。把索引与每片内容分别按原名保存到同一目录，直接运行上面的检查与还原命令。不要把没有编号头的原始分片粘贴到 inbox.txt。程序兼容数据片的 CRLF、文件开头 BOM 和末行换行变化，仍须通过原始分片和整包摘要。完整分片目录可以先运行 `sha256sum -c SHA256SUMS`，该文件也覆盖索引和 HTML。此原始字节检查不会自动修复换行。

仍提供 `production-copy.txt` 单文件。仅在通道支持完整长度时，用复制页单选它，粘贴到 UTF-8 纯文本文件并保存。Base32768 版末尾无换行，Base85 版末尾保留一个换行符。先核对可信发布物中的 `production-copy.txt.sha256`，再运行 `python3 -I production-copy.txt ./production`。已获准直接传文件时也可用 `production-offline.zip`。三种还原方式选一种即可。

#### 发布端重新打包或更改大小

在 production 根目录执行。完整发布时先在 studio/frontend 运行 `npm ci` 和 `npm run build`。默认数据片上限为 512 KiB，含复制页加上的编号行。按 UTF-8 字节计数，在换行处分割，不切断字符。更小的上限意味着更多次粘贴，索引也会增长。实际长度和数量以本次索引为准。

```bash
# 默认输出到 dist，生成 ZIP、单文件、分片目录、分片 ZIP 和摘要
python3 -B tools/pack_offline.py --with-web --encoding base32768
# 原件和同名 .sha256 在一起时，仅改分片大小，原件不变
python3 -B tools/pack_offline.py --split-existing dist/production-copy.txt --part-kib 128 --output dist/small
# 仅允许 ASCII 或会改写 Unicode 的通道
python3 -B tools/pack_offline.py --with-web --encoding base85 --part-kib 256 --output dist/ascii
```

`--output` 要求新目录。分片目录中若有不属于本批的文件，请用新的输出目录，避免旧片混入。发布清单 `production-files.csv` 列出本次各文件的字节数与 SHA-256，不含清单自身及其摘要。默认编码为兼容旧工具的 Base85。两种编码都使用 XZ。Base32768 适合按字符计限，Base85 的 UTF-8 字节数通常更少。打包排除 legacy、运行记录及官方资产。dist 由发布者显式选取需要入库的内容。

**发布端可选的浏览器验证**　先运行 `python3 -B tests/test_offline_copy.py` 检查小样编解码、损坏拒绝和解包保护。以下检查另需 Python Playwright 和独立的 Chromium Headless Shell，仅用于发布端。它使用临时配置及无头浏览器的内存剪贴板，不读写系统剪贴板。已有环境可直接指定 Python 解释器 `PY` 和浏览器可执行文件 `SHELL_BIN`，运行最后两条命令。以下为允许联网的发布机准备临时环境的示例。

```bash
CHECK=$(mktemp -d)
python3 -m venv "$CHECK/venv"
PY="$CHECK/venv/bin/python"
"$PY" -m pip install 'playwright>=1.50'
PLAYWRIGHT_BROWSERS_PATH="$CHECK/browser" "$PY" -m playwright install --only-shell chromium
SHELL_BIN=$(find "$CHECK/browser" -type f \( -name chrome-headless-shell -o -name headless_shell \) -print -quit)
"$PY" -B tests/test_offline_copy.py --browser "$SHELL_BIN"
# 仅对自己生成且可信的完整发布目录运行，须包含 production-parts 子目录
"$PY" -B tests/test_offline_copy.py --browser "$SHELL_BIN" dist
```

不传目录时只生成两份小样文件作为输入。传目录时不重新打包，先核对外部摘要，再通过复制页逐片复制到独立文本框。只用索引和 inbox.txt 还原并与原 TXT 及 ZIP 逐文件比对，另测整份 TXT 的复制和自解包。该测试不覆盖实际内网传输渠道的长度和编码限制。验证后可删除本次创建的临时环境。

### 同机宿主机 Isaac 与容器 Nav2

先在运行 Nav2 的终端看 `command -v ros2`、`id`、`pwd`，在宿主机用下列命令查看现有 Docker 容器及挂载。若使用 Podman，按实际工具替换。不要直接删除或重建共享容器。

```bash
docker ps --format '{{.Names}}  {{.Image}}'
CONTAINER=your_nav2_container
docker inspect "$CONTAINER" --format '{{range .Mounts}}{{println .Source "->" .Destination .RW}}{{end}}'
```

建议选已有的同路径读写挂载，如宿主机和容器都能看到 `/work/mrp`。若已有挂载是不同路径，需要由容器维护者增加同绝对路径的绑定挂载，例如创建容器时使用 `--mount type=bind,src=/work/mrp,dst=/work/mrp`。容器无需联网拉取新镜像。两边都要能以相同绝对路径读取地图、场景 USD 和车辆资产，因为 ROS 启动也校验输入文件。Isaac 安装目录只需宿主机可用。两个终端使用相同的非 root UID，避免运行目录 0700 权限问题。

例如把代码解包到 `/work/mrp/production`。宿主机先创建 `/work/mrp/runs`，在两端都设置以下变量，覆盖第 4.2 节同名设置。不要使用各自独立的 /tmp。RUN 指向尚不存在的子目录。

```bash
export MRP=/work/mrp/production
export INPUT=/work/mrp/input
export RUN=/work/mrp/runs/two001
export PYTHONPATH="$MRP${PYTHONPATH:+:$PYTHONPATH}"
cd "$MRP"
```

宿主机执行 `python3 tools/check_mount.py host /work/mrp/runs`，看到 Waiting 后在 90 秒内从容器执行 `python3 tools/check_mount.py container /work/mrp/runs`。两端均显示 PASS 才证明这次测试的项目路径、包标识、私有目录写入和 Unix socket 往返正常。该工具不验证 GPU、ROS 插件或现场资产。若失败先检查路径、UID、挂载写权限和文件系统是否支持 Unix socket。

宿主机负责第 5 节的任务准备、Full Kit 扩展和最后验收。容器内执行第 4.3 节的 ROS 构建及第 5.4 节终端 B，首次可附加 `rviz:=false`。桥接节点和整套 Nav2 放在同一容器内，宿主机通过文件系统中的 socket 与桥接节点通信。若容器里已有其他 Nav2 实例，请给本试验单独的 ROS_DOMAIN_ID，避免重复启动同一命名空间的节点。

### 4.1 拷贝哪些东西

1. 若使用 ZIP，拷贝本次提供的压缩包和同名 SHA256 校验文件。在内网 Linux 上先校验，再解压到新目录。包内为 `production/`。已用分片或整份 TXT 解包时跳过此步。
2. 另行通过获准渠道准备 Isaac Sim 5.1.0、可用 GPU 驱动、ROS 2 Jazzy、colcon、ament、RViz2 和 Nav2。安装包、依赖缓存和许可按内网规范准备。压缩包只含项目代码与模板。
3. 提前在离线环境验证 Isaac 可以启动并打开所需 USD。准备场景引用的所有 sublayer、材质、纹理、模型和扩展缓存。Carter 还需官方 Nova Carter USD 与完整依赖，不能只拷最外层 USD。
4. 默认随包提供 maps/fab_map_true.yaml 和 maps/fab_map_true.pgm。现场 USD 另配。PNG 要求准备程序、ROS Python 和 Isaac Python 三端都能导入 Pillow。使用 PGM 可省去这项依赖。仅本地测试 Carter 地图需要官方工作区。
5. 请勿复制原机器的 build、install、log、试验目录、Git 凭证或本地 Python 虚拟环境。不要把 Windows 路径、macOS 卷名或云资产 URL 填进 Linux 正式配置。

```bash
cd "$HOME/transfer"
sha256sum -c production-offline.zip.sha256
mkdir -p "$HOME/mrp-deploy"
unzip -n production-offline.zip -d "$HOME/mrp-deploy"
cd "$HOME/mrp-deploy/production"
sha256sum -c SHA256SUMS
```

解压必须使用新目录。如果校验失败，先检查文件版本与传输完整性。包内 SHA256SUMS 用于检查解压后的初始内容，改过配置后校验值会变化。

### 4.2 各终端统一变量

下面假定单机 Linux。所有终端都先执行这段，按本机实际路径替换。运行目录要短，预先不要创建它。每次新试验只需换同一个 RUN 名字。不要在每个终端分别用当前时间生成名字。

```bash
export MRP="$HOME/mrp-deploy/production"
export ISAAC_ROOT="$HOME/isaac-sim-5.1.0"
# 仅本地测试 carter_test 时设置 ISAAC_ROS_WORKSPACES
export INPUT="$HOME/mrp-input"
export RUN="/tmp/mrp-two-001"
export PYTHONPATH="$MRP${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
cd "$MRP"
```

在共用机器上请选没有其他任务占用的 ROS 域和运行目录。即便只在 localhost 发现节点，共用同一个域也可能串入别人的时钟、地图和控制端点。

### 4.3 自检与构建

先在普通终端验证。静态测试不需要启动仿真。若采用 PNG，最后两条导入检查也必须通过。

```bash
python3 -B -m unittest discover -s tests -q
python3 -B -m vehicle_core.export_nav2 --check
cat "$ISAAC_ROOT/VERSION"
python3 -B -c 'from PIL import Image'
"$ISAAC_ROOT/python.sh" -B -c 'from PIL import Image'
```

在专用 ROS 终端构建。以下检查列出五款车全部组合可能使用的包，只使用部分组合时以实际选中的插件为准。ROS 端与 Kit 端使用独立 Python，不要在 Isaac 终端 source ROS 环境。

```bash
source /opt/ros/jazzy/setup.bash
for package in nav2_bringup nav2_map_server nav2_collision_monitor nav2_velocity_smoother nav2_navfn_planner nav2_smac_planner dwb_core nav2_mppi_controller nav2_regulated_pure_pursuit_controller visualization_msgs rviz2
do
  ros2 pkg prefix "$package" || echo "缺少 $package"
done
cd "$MRP/ros2_ws"
colcon build --base-paths src --packages-select mrp_bringup mrp_terminal
source install/setup.bash
ros2 launch mrp_bringup single_course.launch.py --show-args
```

## 5. 填写场景和任务

### 5.1 先做一辆车

```bash
mkdir -p "$INPUT"
# 配置移到输入目录后，将资产路径改为正式共享挂载下的绝对路径
python3 - "$MRP" "$INPUT/warehouse.json" <<'PYTHON'
import json, pathlib, sys
root, path = map(pathlib.Path, sys.argv[1:])
data = json.loads((root / 'configs/fab-site.course.json').read_text())
for key in ('usd', 'map_yaml', 'map_pgm'):
    data[key] = str((root / 'configs' / data[key]).resolve(strict=True))
with path.open('x') as out:
    print(json.dumps(data, ensure_ascii=False, indent=2), file=out)
PYTHON
cp -n "$MRP/configs/fleet.example.json" "$INPUT/two.json"
```

打开 `warehouse.json`，按 [正式输入表](README.md#正式输入) 填写。JSON 不接受注释。以下每一项都需要现场确认。

1. 保留 `map_source` 为 site，核对 `usd`、`map_yaml` 和 `map_pgm`。配套 PGM 与 YAML 同目录，使用 PNG 时以 `map_image` 替换 `map_pgm`。若有多个切片，请选已经合成的整图，程序不拼接瓦片。地图应包含固定机台且不包含会移动的车。启动前会核对 /map 栅格与输入文件，现场必须自行核实设备布局。仅本地测试官方仓库时用 carter_test，详见 README。
2. `physics_scene_prim` 指向场景中已有的 PhysicsScene。确认米制、Z 轴向上、统一地坪高度。导航中的正 X 是车头，正 Y 向左，正偏航为逆时针。
3. `map_from_world` 为世界到地图的平移和转角。选择至少三个不共线且覆盖行驶区域的测量锚点，填写 prim 和地图 XY。不能仅凭截图假定全部为零。
4. `coverage` 填写地面碰撞体、障碍根节点、允许穿过的视觉对象、审核说明、空区和阻挡区重叠探针、射线命中区间。不得为了启动而排除未知障碍。存在动态车辆以外的活动物体或运行中编辑静态场景时会触发拒绝或锁停。
5. 起点和目标使用几何中心坐标，必须允许完整足迹落在自由栅格。先选择不穿墙的短直线，再逐步增加转弯和会车。Nav2 使用控制原点，不能把 RViz 中 base_link 的读数直接当成中心误差。
6. `vehicle.model` 选车型，`navigation.planner`、`navigation.controller` 选算法。车型限制与输入样例见 [README](README.md)。若使用 Carter，先核对本地依赖和变体。缺资产不会自动换成差速车。

单车准备命令如下。单车和车队二选一，不能复用目录。

```bash
cd "$MRP"
python3 -B -m vehicle_core.course --case "$INPUT/warehouse.json" --run "$RUN"
```

### 5.2 路边停车与绕行

如果一台任务车到达目标后停在路边，其他车继续扫描其轮廓，不会因为它的边缘伸进交通区就封锁整条道。如果现场从开始就摆有无任务的停放车，可以在公共 `warehouse.json` 的顶层填写 `parked`。下面坐标只说明格式，请换成现场实测值。

```json
{
  "parked": [
    {"robot": "bay01", "vehicle": {"model": "mecanum"}, "center_map": [3.5, 1.2, 0.0]}
  ]
}
```

单车和车队都可用。停放车无需任务、Nav2 或额外时钟。支持四种参数化车，停车位必须在原始自由栅格内，不得与起终点、其他停车位或现场碰撞体重叠。若场景 USD 已有带碰撞的固定车辆，按原场景障碍审核，不要再重复添加。静止 Carter 可用已审核的静态场景几何。

停放车保留在 Sim、RViz、扫描和相对扫掠中。Nav2 根据实时观测和剩余净宽决定直行、偏移绕过或重新寻路。静止对象不参与整区优先权竞争；近距离仍会按制动距离让行。如果所有路线都被堵住，允许停车并报告失败。RViz 中对比蓝色计划与橙色实际轨迹，检查足迹最靠近停放车的一侧及转弯扫掠。

### 5.3 两车、五车与九车

包内模板默认相对引用 fab-site.course.json。若复制到输入目录，把 two.json、shared.json、nine.json、mission 和其他批测副本的 `course` 都改为同目录的 `warehouse.json` 或共享绝对路径。车队文件中的 course 路径相对车队文件。场景、地图和 Carter USD 相对公共 course 文件解析，建议用目标机绝对路径。车队复用公共场景，同时覆盖每台车的车型、起点、目标及可选导航组合。每台车有自己的完整 Nav2 文件。五车型从 `configs/fleet.five.example.json` 入手，先填写 Carter 的本地绝对路径。

| 字段 | 如何选择 |
| --- | --- |
| `robots[].robot` | 唯一名称，小写字母开头，后续可含小写字母、数字及下划线 |
| `robots[].vehicle` | 与单车相同的车型对象，可含 overrides |
| `robots[].start_center_map` | 实测初始几何中心和偏航 |
| `tasks[].id` | 每个任务的唯一名称 |
| `tasks[].goal_center_map` | 该任务的目标几何中心与偏航 |
| `tasks[].eligible` | 允许执行的车名列表。只填一个即固定分配，多辆候选时用直线总距离最小的一对一匹配 |
| `tasks[].priority` | 数字越大越优先，同级按车名。已进入冲突区的车优先清空区域 |
| `tasks[].resources` | 预计使用的区域名称，辅助准备时列出冲突。即使漏填，运行仍对全部车辆执行几何检查 |
| `zones` | 地图坐标下的矩形交通区。空对象允许只使用实时车间预测和 Nav2 |
| `auto_zones` | 可选布尔值，默认 false。true 时在准备阶段识别窄道与交叉口并冻结到各车，写入 traffic.json 和 traffic.svg；不自动启用临停点 |

下面是纯格式示例。数字仅说明顺序，不是官方仓库坐标。按实测区域替换。每项 bounds 的顺序是最小 X、最小 Y、最大 X、最大 Y。

```json
{
  "zones": {
    "aisle_1": {"kind": "lane_x", "bounds": [2.0, 3.0, 9.0, 4.4]},
    "junction_a": {"kind": "junction", "bounds": [9.0, 2.0, 11.0, 5.5]}
  }
}
```

- `lane_x` 与 `lane_y` 分别对应主要沿地图 X、Y 轴行驶的窄道。按实际可通行区域划定，不要覆盖停车点或把整张地图划成一个区域。
- 未填 `heading_rad` 时，`bounds` 的四个数为地图轴对齐的 `[min X, min Y, max X, max Y]`。填写 `heading_rad`（弧度，范围 ±π）时，这四个数表示未旋转的局部矩形，先以中心 `[(x0+x1)/2, (y0+y1)/2]` 构造，再整体旋转；`lane_x` 或 `lane_y` 仍指定局部主方向。斜向通道可手动填写或分段近似，保守时按路口处理。
- `junction` 用于交叉口。尽量把待行点留在区域外，避免长车停住后堵住出口。
- 任务数必须与车辆数相等。直线成本不包含墙体、拥堵与转弯。对特殊车辆请用 eligible 限定可达任务。若分配后地图检查失败，先检查足迹和任务可达性。
- 准备阶段会计算直线路径和资源冲突关系，写入各车 case 的 `fleet.conflicts`。该表是预判信息，不会让后一台车等到前一台跑完全程。

#### 窄道自动预识别与候选临停点

在多车 fleet 或含多车任务的 mission 轮次顶层显式填入 `"auto_zones": true` 后，准备阶段在同一张静态规划栅格（有高度快照时包含其保守占用叠加）上扫描被已知障碍夹持的自由窄道；宽度需能容纳至少一台目标车型及净距，但不足以让两台最宽车型按净距会车。程序还尝试识别垂直通道口组成的交叉口。未知像元不作为墙或自由空间，宽度突变、过短、过宽或边界不完整的断面会被排除。结果与人工 `zones` 合并，手工区优先且永不改写，原地图文件与 `/map` 栅格保持不变。单车轮次不生成交通区报告，也不需要 `auto_zones`。

先预览再准备到新的运行目录：

```bash
cd "$MRP"
# 输出目录必须是尚不存在的新目录；支持 fleet JSON、mission JSON 或已准备的 mission.json
python3 -B -m vehicle_core.aisles --config "$INPUT/two.json" --out "$RUN-traffic"
cat "$RUN-traffic/traffic.json"
```

输出 `traffic.json` 的 `zones` 用于审核，`suggested_pullouts` 按车型给出候选几何中心 `[x, y, yaw]`，`traffic.svg` 用蓝色表示车道、橙色表示交叉口、绿色表示候选点。候选只通过了二维规划栅格净空和区域外检查；准备运行时还必须人工核对三维 USD、真正碰撞覆盖、当前高度包络、与静态机台及相邻车辆的距离，再把选定姿态写入顶层 `pullouts`：

```json
{"pullouts":{"robot02":[[1.2,2.6,0.0]]}}
```

候选点不会自动加入 `pullouts`。`auto_zones` 也不会自动补写 `tasks[].resources`：人工资源表仍用于准备阶段列出冲突，运行时交通区判断直接使用冻结后的 `fleet.zones`。准备后再改配置必须使用新的运行目录。

```bash
cd "$MRP"
python3 -B -m vehicle_core.fleet --config "$INPUT/two.json" --run "$RUN"
cat "$RUN/fleet.json"
```

#### 共用一个起点，按顺序出发

若需要从同一位置比较不同车型，请用下面的模板替代 two.json。先复制并填写所有 null，再执行准备命令。两种准备方式只选一种，使用新的 RUN 目录。

```bash
cp -n "$MRP/configs/fleet.shared.example.json" "$INPUT/shared.json"
# 填好 shared.json 和同目录的 warehouse.json 后继续
cd "$MRP"
python3 -B -m vehicle_core.fleet --config "$INPUT/shared.json" --run "$RUN"
```

1. `shared_start.center_map` 为所有车共用的几何中心 [x 米, y 米, 偏航弧度]。每台车只填 `parking_center_map`，不要再填单独的 start_center_map。首车可以直接停在起点，其余车位要避开起点和行车路线。每台车只出现一次，无需再把它加入 parked。
2. 按 robots 数组顺序放行。任务的 priority 只影响行驶让行。示例用 eligible 给两台车各指定一个目标。增加车辆时同步增加任务，并把已完成车辆的停车空间留出来。
3. 所有车完成预检和清旧目标后，首车先复位。前车几何中心首次离开起点至少 1 cm 后开始按仿真时间计时。模板的 `rule: any` 表示满 5 仿真秒或当前直线距离达到 2 米即可申请放行。调整 interval_s 和 min_distance_m 可修改门槛。time 只看时间，distance 只看距离，all 要求两项同时满足。若目标很近，建议用 any，避免前车停稳后距离条件永远无法满足。
4. 即使达到门槛，也要检查本车在起点的完整外廓。其他车当前或未来 2 秒的等速度预测外廓进入 5 cm 余量时继续等。前车可以还在导航，也可以已经停稳。停车位、行驶中和到站车辆都保留在场景和避障计算中。排队超过 2400 仿真秒会报错，墙钟断流保护依然有效。
5. 停车位到起点是一次仿真初始化搬运，只检查两端，没有中间行驶轨迹。搬运后必须重新确认起点真值、轮组、TF 和扫描，才允许发出目标。不要在 Isaac 中手动拖车。验收时查看根目录 evaluation.json 的 departures，包含每台车的放行时间戳和前后世界坐标（控制原点）。复算会用逐帧真值重查顺序、门槛和占用。

### 5.4 启动与停止

<a id="station"></a>

#### 单车九点与容器常驻服务

保留 Full Kit 原有工作区和正式 USD。MRP Monitor 尝试停靠左侧，MRP Full Kit 停靠右侧，中间仍为 Kit 视口。视口名与布局受安装环境影响，自动停靠失败时可拖动面板标题停靠。RViz 是由容器打开的独立窗口，需要容器能访问宿主机的图形会话。可把两个程序并排放到两个屏幕，扩展不会强制调整系统窗口。

1. 从新版 TXT 解到新目录，按 4.3 **重新构建** mrp_bringup，确保 Kit 扩展和容器使用同一版代码。避免叠加旧的 install 和重复 ROS 域。单车和批次共用一个只允许测试人员写入的共享父目录。以下示例是 /work/mrp/runs，RUN 必须是该目录的直接子目录。
2. 复制 configs/batch.nine.example.json 至现场输入目录并命名为 nine.json。同目录放已填写现场 USD、静态地图、配准、覆盖、起点等的 warehouse.json。逐点核对预置 P01 至 P09 的 [x 米, y 米, 偏航弧度]，不要沿用其他地图上的坐标。每趟从同一个起点复位。建议首次只保留两个实际可达的目标。
3. 在容器内执行一次下列命令，保持运行。无图形会话可给最后一条加 --rviz false。不要再启动另一个 batch ros 或单独的 launch。

```bash
export MRP=/work/mrp/production
cd "$MRP"
source /opt/ros/jazzy/setup.bash
source "$MRP/ros2_ws/install/setup.bash"
export PYTHONPATH="$MRP${PYTHONPATH:+:$PYTHONPATH}"
mkdir -p /work/mrp/runs
python3 -B -m vehicle_core.station --runs /work/mrp/runs
```

4. Full Kit 中 Stop，选择九点 JSON 和新的目录 /work/mrp/runs/b01，点击 Prepare batch。检查 results.html，预检拒绝的目标会跳过。保持 Auto ROS + RViz 勾选，点击 Attach。扩展写入 ros.request，容器获取 runner.lock 并打开 RViz。请在 300 秒内按 Play，Kit 验证 PhysX 后生成 socket，容器开始导航。服务发现请求后若没有图像，先检查图形权限、共享目录和 ROS 域。单车单点也支持这个服务，多车 fleet、mission 和独立动力学实验仍使用各自原有入口。
5. 连续目标间保持 Play。每个目标单独保存证据。查看 results.html、results.csv、各目录 ros_trial.json 的 reused_nav2、preflight_wall_s 和 handoff_wall_s。最后一项从上趟 ROS 收尾后到本趟预检完成计时，含验收等待、场景重接和重置，不含第一趟启动。每组首目录的 series.json 记录组内成员、总墙钟时间及 launch 返回码。每组结束检查所有 evaluated.json，不能仅凭进程退出码判通过。
6. 结束后 Full Kit 与站点服务保持打开。按 Stop，换新目录重新 Prepare 或用 Revalidate + Attach。相同命名空间和显示配置会复用 RViz，服务退出时关闭自己启动的 RViz。Nav2 仅在同一批次内连续兼容的任务间复用。换车、换配置、换地图或另起批次时重启。切换仍会逐趟重建临时车辆并重查场景及依赖。尚无内网切换耗时实测。

**更新场景**　有未保存的文件层时先看错误中列出的路径。确认是否真的要保存源文件。保存后，单车选旧 RUN，批次选旧根目录并指定原始可编辑的比较 JSON。点击 Revalidate + Attach 创建同级新目录，重新计算输入哈希、检查地图和起终点，再进行 Attach。Play 后还要通过物理探针和配准。旧哈希和证据不改写。若场景几何改变请先确认切片和锚点仍对应，工具无法证明所有像素和 USD 一致。未提供自动修改多车历史任务的功能。

**视角和图像**　Auto 随车行驶，精停和停稳时切顶视。也可选择 Follow、Top 或 Original 然后点 Apply view。视口摄像头在临时层，退出恢复原相机。RViz 的 Task queue 显示当前车型和重复轮次的有效目标，蓝色待执行、黄当前、绿通过、红失败。全局代价、局部计划及两级足迹默认显示，局部路径依赖控制器发布。若需要前视图，在 warehouse.json 顶层加 `"native_sensors":{"rgb":true,"resolution":[320,180],"period_s":0.2}`。这会启用正式原生采集和 RViz Image，话题为 /robot01/camera/front/image_raw，采集失败会影响该趟验收。时间戳为读取时刻，未做光学标定。原始帧异步保存，预览最多 640 × 360，忙时跳过新采样。周期按仿真时间计算，RTF 5% 时 0.2 仿真秒约等于 4 现实秒。默认不启用原生相机。low_rtf 开启时 RViz 默认简化小配件，设置 `"visual_detail":"full"` 可恢复，`"compact"` 强制简化。碰撞包络不随显示改变。

**精停保护**　精停命令独占执行权。每步检查机台全车身扫掠与车辆相对扫掠后，从候选位姿按限加速度预测所有车辆同时制动，检查精停车至刹停的旋转和位移。风险会在提交位姿前中止并记录，保守判阻不能视作已发生物理接触。该预测不能覆盖其他车辆突然加速，实时逐步检查仍保留。独立 GT 仍要求几何中心误差不超过 3 mm、最短偏航误差不超过 3° 和全趟零碰撞。

新增文件中，vehicle_core/station.py 管理服务、RViz 和重新准备，approach.py 负责精停预判，monitor.py 负责目标和图像预览。tests/test_station.py 覆盖这些接口与模拟九点流程。

#### 内网正式入口：在 Full Kit 内接入已打开的场景

1. 保留内网现有的 Full Kit 启动方式。使用 File → Open 直接打开整场 USD，等待资源加载完成，保持时间线 Stop。无需在 Script Editor 中启动 SimulationApp。配置中的 usd 仍要填写，指向当前打开的根文件。引用进另一份空 Stage 的子场景不会通过根路径核对。
2. 按第 5.1 或 5.3 节在共享目录准备新的 RUN，先在容器内完成 ROS 构建。场景与地图需在宿主机和容器以相同绝对路径可读。扩展在宿主机 Kit 进程内运行。
3. 在 Window → Extensions 的设置里将解包后的 `production/exts` 绝对路径加入扩展搜索路径，例如 `/work/mrp/production/exts`。搜索 MRP Full Kit 并启用。更新代码后建议重启 Kit，避免 Python 缓存混用旧模块。
4. 在 MRP Full Kit 面板填写 RUN 绝对路径，例如 `/work/mrp/runs/two001`。多车填写含 fleet.json 的根目录。点击 **Attach to current USD**。若显示错误，核对当前 Stage 根路径、本地依赖、版本、未保存的文件层和碰撞覆盖。扩展不会保存、覆盖或重新打开你的 USD。
5. 面板显示 Attached 后按 Kit 的 Play。预热后检查 PhysX、地面、配准和探针。使用站点服务则自动启动。手动方式先取消 Auto ROS + RViz，看到 **Ready. Start ROS in the container.** 后及时执行下方终端 B 命令。不要再开另一个 Isaac 进程。导航结束前保持时间线运行。需要中止时点击 **Abort and detach**，本趟记失败。
6. 扩展使用匿名 Session 子层生成车辆，复用当前物理场景。结束时释放自己的订阅、socket 和临时层。Kit 窗口及场景保留，时间线由你控制。再次试验先按 Stop 并换新 RUN。若现场还有扩展控制时间线或发布同一 ROS 域的 /clock，请先处理冲突。

正式预检仍限制静态场景，包括不接受未经隔离的刚体、执行图和未审核的实例化几何。不要为了接入而直接修改现场原件。使用同步主线程 PhysX 回调，建议先试 60 Hz。每 6 步采样一次，超出 0.2 仿真秒扫描期限或 0.75 现实秒反馈期限均可能终止。物理步频与 RTF 是不同指标。扩展不会改变现场物理频率。暂停、换图、场景变更、时钟异常或卸载会中止当前任务。

内网首次联调需确认 5.1.0 的扩展依赖、物理回调与时钟顺序、Session 层写入与卸载、场景探针和容器通信。离线单测使用替代主机，不能证明上述接口已在现场通过。

<a id="batch"></a>

#### Full Kit 尺寸预览、地坪检查和多工位批测

**先量地坪。** 在 USD 世界坐标下找出可通行地面的上表面 Z，单位米。例如地板从 Z=0 到 Z=0.08，应填 `"floor_z_m": 0.08`。车轮跟着这个基准放置。将纯地面碰撞体的完整路径逐一列在 `coverage.floor_colliders`。地面与挡条、台阶、机脚共用一个碰撞体时必须先分离或重新交付场景，否则被排除的路径会同时屏蔽障碍。不要把整个厂房根节点填进去。

默认 `floor_clearance_m=0.01`。以 650 mm 高、底面为零的车为例，扫掠分成 10–650 mm 主包络和 0–10 mm 薄层，两层都检查非地面几何，横向安全余量相同。只忽略审核过的地面路径。停稳后的四面测距仍查全高。不会抬车、修改激光高度或放宽停车误差。分层会增加 PhysX 查询，低 RTF 时先单车测时。

地面碰撞体世界包围盒顶面相对基准允许 −2 mm 至 +max(2 mm, 设置值)。设置为 0 关闭分层，恢复 ±2 mm。允许范围 0–20 mm。各路径顶面记录在 `isaac_preflight.json` 的 `colliders.floor_tops_m`，验收时复核。此项只能处理近似平地的微小差异。车辆 Z 固定，顶面偏差仍可能造成视觉穿插。不能据此判断坡道、地坑、跨层、悬空或底盘托底。若静态 PNG 已把地面切成障碍，须另行核对切片高度和地图配准。

**先预览一辆。** 按上节启用扩展，时间线保持 Stop。选择底盘、长宽高（毫米）、车身几何中心世界 X/Y、地坪世界 Z（米）和朝向（度）。点 Preview / update 查看临时模型、橙色包络和青色原地旋转范围。Remove preview 或 Attach 都会清除预览。预览不运行碰撞验证。默认联动轮位、控制原点到中心的偏置及扫描高度，轮径、轮宽与速度限值保持原值。关闭联动后请自行确认安装空间。Carter 固定使用已标定资产，只能在批次中提供完整 vehicle 配置，不可加 dimensions_mm。

**再准备批次。** 先按单车步骤填好共享目录中的 warehouse.json，保留现场 USD、PGM/YAML、配准、起点、审核路径和探针。复制模板到同目录的新文件，填完所有 null 并替换示意机台路径。也可在面板输入尚不存在的 compare.json 绝对路径，使用 Append preview size 和 Add map target 分别追加车型和中心目标。面板的目标输入使用地图 X/Y（米）和朝向（度）。写入 JSON 时转换为弧度。

```bash
cd "$MRP"
cp -n configs/batch.example.json "$INPUT/compare.json"
```

- `variants` 每项提供唯一 id 和完整 vehicle，可加 dimensions_mm、linked 和 navigation。未指定 navigation 时沿用 warehouse.json 的选择。车体变宽后以含轮组的实际包络判定。
- `targets` 每项提供唯一 id。固定停车中心使用 goal_center_map。指定靠机台间距使用 station_map，依次填机台表面接近点的地图 X、Y 和期望车身朝向（米、米、弧度）。side 取 front、rear、left、right，指定朝向机台的一面。machine_root 必须已在 coverage.machine_roots 审核。gap_mm 要大于静态安全余量且在测距范围内。
- 举例，表面点 [5, 2, 0]、车头朝 +X、正面距机台 100 mm。如果车身居中且车轮不突出，840 mm 长车目标中心为 [4.480, 2, 0]，950 mm 长车为 [4.425, 2, 0]。实际计算使用整个包络面的中点，含偏置。停稳后除了 ≤3 mm、≤3°、零碰撞，还要求该面最近障碍唯一匹配指定机台且净距偏差 ≤3 mm。若墙体挡住机台或该面同时命中多个机台，不能判通过。
- 每个车型逐一执行各目标，每个组合执行 repeats 趟。每趟都从同一个起点重新开始，适合比较通过性。连续巡检和并发多车另行设计，多车同时运行仍按车队章节配置。

在宿主机运行下列命令，或在面板填写同样的新批次绝对路径后点 Prepare batch。二选一。大型 USD 建议用命令行，避免重复读取和校验资产占用界面线程。每个 r00001 等子目录下的 io.sock 完整路径须少于 100 字节。

```bash
cd "$MRP"
export BATCH=/work/mrp/runs/b01
python3 -B -m vehicle_core.batch prepare --config "$INPUT/compare.json" --root "$BATCH"
```

手动方式先取消 Auto ROS + RViz。检查 results.html，起终点占用或导航段过短会标 rejected，不能据此判定沿途是否可通行。在 Full Kit 填写整个批次目录，点 Attach to current USD，按一次 Play，等到 Ready。在已构建的容器内执行以下命令，替代普通单车 launch。

```bash
cd "$MRP"
source /opt/ros/jazzy/setup.bash
source "$MRP/ros2_ws/install/setup.bash"
export BATCH=/work/mrp/runs/b01
python3 -B -m vehicle_core.batch ros --root "$BATCH"
```

批次默认打开 RViz，可加 --rviz false。连续同配置目标复用 Nav2、地图、桥和 RViz，每趟重新核对目标取消、复位、全局与局部代价地图清理和新扫描。需对照旧启动方式时加 --cold-start。每趟完成后容器复算 GT 并写入 evaluation.json。Kit 检查 evaluated.json 及对应配置、结果摘要后才接入下一辆。

**独立批测按点记录结果。** 例如 P03 精停时预测到碰撞，Kit 在写入危险位姿前锁停并移除临时车。ROS 请求取消旧目标，双方记录经核对后把 P03 标成 failed。P01 和 P02 的结果不变。P04 从配置起点复位，确认旧目标已终止、车辆停稳、TF 和扫描有效后才发新目标。Full Kit 保持打开。同配置默认复用 Nav2，冷启动模式则每点重启导航。

| 情况 | 如何处理 |
|---|---|
| 扫掠或精停制动预测拦截、目标被拒、Nav2 返回 ABORTED、导航超时、未进入精停范围、精停超时 | 双方证据和取消响应齐全时记单点失败并继续。查看 evaluation.json 的 isolated_failure、reason 和 blocked。未到达不生成到达成绩。 |
| 正常停稳但精度或机台间距不达标 | 保留实测结果，记失败并继续。 |
| 失联、时钟异常、场景变更、复位失败、取消未确认、证据不完整或到达时发现实际包络重叠 | 停止批次，检查 halt.json 和对应子目录。按下文 retry 恢复未完成项。 |

以上仅用于每点独立复位的 batch。连续派单 mission 依赖前一站实测位置，失败时仍停止。不要在切换期间暂停、切换 Stage 或重启 ROS。

结束后查看 results.html 和 results.csv。sim_s 为导航至停稳的仿真时长，path_m 为中心轨迹采样累计长度，rotation_rad 为累计绝对转角。yaw_reversals 统计超过 0.02 rad/s 的角速度符号变化，direction_changes 统计超过 0.005 m/s 的纵向反转。两者包含正常转弯，需配合轨迹判断摆动。各面间距是停稳时到最近障碍的距离，空值表示没有测得。全程保守净距和最危险时刻见下节。

以下命令可重建报告。仅在中止后、两端都已停止且故障已处理时使用 retry。它验证冻结输入并把未完成项复制到新目录，不删除原证据，不重跑已有完整结论的项。修改过地图、场景或配置时重新 prepare。再次按 Stop、Attach 新目录、Play，并将容器 ros 命令的 --root 换成新目录。

```bash
python3 -B -m vehicle_core.batch report --root "$BATCH"
# 已中止且存在 halt.json 时才执行
python3 -B -m vehicle_core.batch retry --root "$BATCH" --new-root /work/mrp/runs/b02
```

首次在现场建议只试两组，核对模型轮位、地坪、播放期间切换临时层、物理回调、容器 socket 和 Nav2 退出后重新启动，再扩大规模。这些 Kit 接口和实际时序仍需内网验证。

<a id="selection"></a>

#### 选型实验，从内网切片地图到可复核的推荐

建议先用两种尺寸、一个工位和一组算法试通，再扩大范围。宿主机和容器都设置第 4 节的 MRP、INPUT 变量。共用目录中的 warehouse.json 仍须提供现场场景、地图、配准和审核信息。全程用本地文件。预筛只读本地配置、地图和资产路径，无需启动 Isaac 或 ROS。

```mermaid
flowchart TD
    A[内网 USD 和已切片地图] --> B[填写 warehouse.json]
    B --> C[展开尺寸 × 载货 × 算法 × 工位 × 重复]
    C --> D[端点包络和二维通道筛选]
    D -->|拒绝| E[记录原因]
    D -->|候选| F[用 only 选定试验]
    F --> G[prepare 冻结每趟配置]
    G --> H[Full Kit 和容器依次完成每一趟]
    H --> I[原始 GT 和时间记录复算]
    I --> J[报告和轨迹叠加]
    J -->|所有目标及重复都通过| K[同载荷选型排名]
```

**第一步，填写范围。** 复制模板，替换两个目标中的 null 和机台路径。也可把两个目标都设为 goal_center_map。

```bash
cd "$MRP"
cp -n configs/selection.example.json "$INPUT/selection.json"
```

| 输入 | 如何填写 |
| --- | --- |
| scan.models | 差速、麦克纳姆、正交全向、双舵轮的模型名。Carter 只能通过固定的 variants 条目接入，需保留官方映射，不能缩放和加货物 |
| length_mm、width_mm、height_mm | 各自为 [最小值, 最大值, 步长] 正整数毫米。按步长递增至不超过最大值。例如 [840,940,50] 生成 840、890、940 |
| loads | 每组提供 id 和 load。空载填 null。货物 size_mm 为长宽高，offset_mm 为相对车身几何中心的前、左偏移，负值表示后、右。货物底面放在车顶，中心投影应落在车身内 |
| limits | 满载下可单独降低 forward、reverse、lateral、yaw_rate、linear_accel、angular_accel、fine_speed。使用 m/s、rad/s、m/s² 和 rad/s²。差速不填 lateral。模板仅为试验值，请按实车填写 |
| algorithms | planners 与 controllers 做笛卡尔组合，全向跳过 RPP。与每个 variant 单独的 navigation 二选一。省略该矩阵时可沿用 warehouse.json 的导航选择 |
| targets、repeats | 与常规批次相同。每一组合必须跑完每个目标和重复次数才可能获得推荐 |

默认模板有 4 组尺寸、2 种载荷。差速 6 种合法算法组合，其余三款各 4 种，共 144 个独立组合，两个工位共 288 趟。Full Kit 面板也可填写货物尺寸和偏移后预览，三项尺寸全零代表空载。若 JSON 已有 loads 矩阵，面板只追加空车。载货后使用整车、轮组和货物的外接长方体，较窄的货物不会缩小车身。外伸会改变导航足迹、扫掠、转身半径和机台停靠点。虚拟射线最高层随总高调整。载荷仅为几何和人工给定执行限制，未模拟重量、偏载、滑移、重心倾覆或真实传感器遮挡。

**第二步，先筛选。** 使用以下命令或面板 Screen map，指定一个尚不存在的短路径。生成 screen.json、selection.json、结果报告及可用的入围配置。这个目录不能 Attach。

```bash
cd "$MRP"
python3 -B -m vehicle_core.batch screen --config "$INPUT/selection.json" --root /work/mrp/runs/s01
```

起终点使用含安全余量的真实矩形足迹。地图未知区和图外均按障碍处理。中间通道用车体包络内切圆做必要条件检查，用八邻域计算可连接的最宽通道上界。若上界小于所需宽度，连内切圆也无法通过，直接拒绝。载荷高度、转角处长车扫尾、动态车辆和现场 USD 仍需正式验证。

- corridor_upper_mm 是栅格估计上界，不能用作现场实测通道宽度。required_width_mm 是含静态余量的最短外廓边长。
- bottleneck_map 给出一条候选连接上的限制栅格中心。bottleneck_spin 在该位置、车头朝地图 +X 的初始包络中心条件下，绕控制原点检查转身。start_spin 和 goal_spin 使用实际起终点。每 5° 检查一次，另加覆盖角度间隙的余量。clear 表示二维保守检查通过，blocked 表示采样发生重叠，uncertain 表示无法确认。
- turn_review 提醒检查转弯空间。不能原地转身仍可能直行、分段调整或绕行，因此不会仅凭这个标记排除。预筛没有下发路径。

**第三步，小批量实测。** 从报告复制 variant 完整名称，在配置顶层加 `"only": ["differential_840x510x612__cargo__smac_mppi"]`。需要多项就继续追加 ID。省略 only 会准备全部组合，注意磁盘空间及共享机器负载。

```bash
cd "$MRP"
export BATCH=/work/mrp/runs/b03
python3 -B -m vehicle_core.batch prepare --config "$INPUT/selection.json" --root "$BATCH"
```

按上一节打开原场景、Stop、Attach 批次目录、Play，在容器内给 BATCH 设置相同路径并执行上一节的 batch ros。每趟运行时会重新校验资产和配置。可单独用 `python3 -B -m vehicle_core.batch report --root "$BATCH"` 重建报告。

**第四步，理解结果。** 直接用内网浏览器打开 results.html。在同一工位下勾选不同尺寸、载荷和算法的轨迹。图中坐标为地图米，Y 轴向上，按等比例绘制。每条轨迹约保留至多 2000 个点用于显示，独立指标仍使用完整采样。圆点表示出现最小扫掠余量的步骤起点。空白项表示无证据或未命中，不能按零解释。

| 证据字段 | 解读 |
| --- | --- |
| static_min_mm、peer_min_mm | 导航、制动、精停和停稳期间每个物理步的静态与车辆最小保守净距。静态使用全高 PhysX 包络扩张，车辆使用分离轴余量，包含双方本步可能运动范围。计入原始距离，未再次扣除配置的安全余量 |
| static_closest、peer_closest | 最小值对应的时间戳、步骤、地图中心和障碍路径或车名。先检查上一次最小值，仅在更近时二分，阈值区间宽度不超过 0.5 mm。这里测的是保守扫掠余量，精度不能解释为模型表面欧氏距离精度 |
| static_capped、peer_capped | true 表示量程内未命中，只能说明净距至少达到 measurement_range_m。没有其他车时不生成车辆距离 |
| blocked | 被安全检查阻止的扫掠对象、时刻和位置。该步没有执行，不能当作成功到达 |
| rtf、wall_s | 仿真时长与现实耗时之比、活动阶段现实秒数。低 RTF 时要同时查看延迟与换向次数 |
| frame_median_ms、frame_p95_ms、frame_max_ms | 物理步回调间隔。stalls_250ms 统计超过 250 ms 的步，jitter_spikes 统计超过 50 ms 且超过中位数三倍的步 |
| command_age_sim_p95_ms、wire_p95_ms | 前者是执行时指令距源时间戳的仿真毫秒数，后者是 ROS 发送到 Kit 收到指令的现实毫秒数，包含接收轮询。要求同机且单调时钟基准一致。不能据此单独推断规划耗时 |

selection.json 的 maxima 按车型、载荷选出全部目标均满足条件的最大车体底面积组合，同面积取更高者。axis_maxima 另外列出各轴最大值及对应原组合，不能把不同组合的三个极值拼成一辆车。二维候选使用 screened，实测通过使用 verified。结论限定于扫描范围、步长和这批工位。

ranking 只纳入有完整扫掠记录且每趟完成验收的组合，按同载荷下的最小保守净距优先，再比较换向次数、平均仿真时间、最差停车位置和角度误差。counts 列出通过、失败、预检拒绝和无效项。重试子集不单独推荐。完整性检查可以复核记录的时间和最小值变化，离线环境无法重新执行 PhysX 查询。正式验收仍以原始 GT 和现场查询证据为准。

<a id="p3"></a>

#### 内网低 RTF、连续工位与原生实验

**先稳定时序。** 5% RTF 表示现实 20 秒只推进仿真 1 秒。若物理步频为 60 Hz，每步平均约 333 现实毫秒，20 Hz 的仿真控制周期约为 1 现实秒。0.5 仿真秒的停稳窗口约需现实 10 秒。150 仿真秒的单次导航上限相当于现实 50 分钟。平均值不能保证每一帧都及时。

在 warehouse.json 顶层设置 `"low_rtf": true` 后重新准备任务。该选项只适用于仿真。不可复制给实体驱动。关闭该选项即恢复常规时间限制及采样配置。

| 项目 | 常规 | low_rtf |
| --- | --- | --- |
| 导航指令现实时间上限 | 0.5 秒 | 2 秒，仍要求反馈和应答及时 |
| 精停指令现实时间上限 | 0.5 秒 | 0.5 秒 |
| 执行中的指令仿真年龄上限 | 0.5 秒 | 0.15 秒 |
| 车辆反馈、时钟及应答断流 | 0.75 现实秒 | 不变，超过会锁停 |
| 刹停和停稳等待 | 5 秒 | 最多 5 仿真秒且不超过 125 现实秒 |
| DWB 每轴采样 | 车型默认 | X 最多 15，Y 最多 7，角速度最多 13 |
| MPPI 每轮候选 | 1000 | 512 |
| 局部和全局代价地图发布 | 5 / 2 Hz | 2 / 1 Hz，计算更新频率保持不变 |
| RViz 车身及预测发布 | 10 Hz | 4 Hz |
| 静态射线 | 按周期重查 | 位姿完全相同时复用上次静态射线，车辆投影每次重新计算 |

以上开关不会补发旧的运动指令。没有点云订阅时省去虚拟点云打包，静止车不再重复构造 21 个相同的预测框。未降低扫掠检查频率、停车精度、车辆反馈和地图校验标准。减少采样可能改变 DWB / MPPI 选路，需做同条件对照试验。建议保留 60 Hz 物理步，在 5% RTF 下改为 30 Hz 会让单步现实耗时接近 0.75 秒的保护线。

建议先关闭 RViz，禁用额外相机、RTX 雷达和不必要的视口渲染，保持物理回调和时间线运行。先测一台，再增加车辆。对比 evaluation.json 中 diagnostics 的 rtf、frame_p95_ms、frame_max_ms、jitter_spikes、wire_p95_ms 与 command_age_sim_p95_ms。用相同场景、车型、任务和速度比较摆动、停靠误差和净距。卡住后查看 halt.json 和 isaac_result.json，优先排查资源竞争。严禁关掉断流保护来换取成绩。

**连续多工位。** 使用 mission 时保留现场的 warehouse.json。按以下命令复制示例，填好车名、起点和任务。位置为地图米，角度为弧度。所有任务需要唯一 id、整数 priority、可执行车辆列表 eligible、资源列表 resources 和目标 goal_center_map。after 列出必须已经通过的前置任务。若一批货物必须由同一辆车运输，取货和送达应明确限定同一 eligible 车辆，系统不会推断装卸或转运关系。

```bash
cd "$MRP"
cp -n configs/mission.example.json "$INPUT/mission.json"
# 替换模板空值并将 course 指向同目录的 warehouse.json
export MISSION=/work/mrp/runs/m01
python3 -B -m vehicle_core.mission prepare --config "$INPUT/mission.json" --root "$MISSION"
```

在已打开场景的 Full Kit 中 Stop，填写 MISSION 根目录，Attach 后按 Play。看到 Ready 时，在配置好同一挂载路径的容器内运行以下命令。需要观察图形时才加 `--rviz true`。

```bash
cd "$MRP"
source /opt/ros/jazzy/setup.bash
source "$MRP/ros2_ws/install/setup.bash"
export MISSION=/work/mrp/runs/m01
python3 -B -m vehicle_core.mission ros --root "$MISSION"
```

任务按优先级选取，优先分给符合资格且空闲的车，用直线距离除以前进限速估计代价。若受限任务缺车，可把已选任务换给同样符合资格的车辆。未派单的参数化车留在实测位置并作为障碍。Carter 不支持转为停放代理，应在每轮为它保留任务。若要从同一起点出发，使用 fleet.shared.example.json 中的 shared_start 和 parking_center_map，首轮需要每车分配一项任务；后续轮次直接用实测位置。

```mermaid
flowchart LR
  A[读取任务与新插单] --> B[检查依赖并分配车辆]
  B --> C[每车 Nav2 和精停]
  C --> D[全轮停稳及独立验收]
  D -->|任一失败| E[终止并保留证据]
  D -->|通过| F[保存各车实测中心与朝向]
  F -->|仍有任务| A
  F -->|全部完成| G[complete.json]
```

本模式按整轮同步交接。每轮清理临时车辆层，重新启动 Nav2 并在上一轮停稳的 GT 位姿建立下一轮车辆，轮角和控制器复位。Full Kit 时间线保持运行。没有逐车不停机抢占。需要插单时，新文件只需包含 `tasks` 数组，按相同格式填写，在当前轮结束前从另一个终端提交。

```bash
cd "$MRP"
python3 -B -m vehicle_core.mission enqueue --root /work/mrp/runs/m01 --config "$INPUT/extra.json"
```

检查 mission.json 的 received 与 done 确认是否收单和完成。新任务在下次派单时读取，最后一轮收单截止后写入的文件不会自动运行。每轮存放于 leg0001 等目录。complete.json 表示队列完成。halt.json 表示停止，先排除原因，再建新目录。

<a id="crossing"></a>
**交叉口与窄道。** 继续使用 zones、priority 和各自的动态障碍层。允许通行时由 Nav2 绕行。可在 fleet 或 mission 顶层填入人工审核的 pullouts。下面只是格式示例，必须换成现场空旷处的地图坐标。

```json
{"pullouts":{"robot02":[[1.2,2.6,0.0],[3.5,1.1,1.57]]}}
```

两台处于导航阶段的车相距不超过 2.5 m，持续约 3 仿真秒低速相持且存在避让等待时，选择低优先级车辆的可用避让点。若两车都位于同一已配置窄道、目标相对且各自均未到达，即使双方控制器都给出零速、没有现成避让等待标记，也会按候选冲突处理，必须存在人工审核的可用 `pullouts` 才会发起退让。终点调姿车和已到目标附近的车不参与退让。先取消原目标并确认停止，再发真实 NavigateToPose 到避让点。停稳且距避让点小于 0.2 m 后放行另一车。对方远离或完成后重新规划至原工位。每轮同一避让点最多使用一次，同一时刻一个退让动作。保留动态障碍、相对扫掠及所有停止检查。45 仿真秒内未解除、目标取消失败、指令过期、控制器提前报错都会中止。没有可用避让点或审核临停位时不会临时造点，仍按正常避障继续或超时失败；该机制不保证任意布局都能解锁，也不替代三维静态审查。检查 ros_trial.json 的 retreats 及原始轨迹。

**可选原生采集。** 只在 Full Kit 开启。需目标机本地 Replicator、RTX 传感器扩展、可用的渲染设备和已安装的三维雷达配置。建议先只用一辆车启用 RGB，再增加 lidar。下例放在单车配置顶层，或车队某辆车的 robot 条目里。lidar 替换为本机已验证的三维扫描配置名；只开 RGB 时去掉 lidar 和 annotator。

```json
{"native_sensors":{"rgb":true,"resolution":[640,360],"period_s":0.5,
  "lidar":"REPLACE_WITH_LOCAL_PROFILE","annotator":"IsaacComputeRTXLidarPointCloud"}}
```

相机和雷达在车体中心上方，分别比总包络顶面高 40 和 120 mm。传感器是无碰撞的虚拟安装点。向下射线仍可能看到车身。数据通过原生渲染产品读取并写入每车 native 目录的 NPZ，数组名为 rgb 和 lidar。frames.json 记录读取时的仿真时间、数组形状和文件摘要，读取时刻不等于硬件曝光时刻。至少两次有效读取，目标机还要核实帧新鲜度、点云坐标系、自身回波和相机方向。读不到请求的数据会失败。导航仍使用三层投影与动态车层，未将未标定的原生数据替换为控制输入。

**独立 PhysX 轮胎与载荷实验。** 使用已经通过原始 GT 验收的单车行程，不带停放车。仅支持四种参数化车型，模板中的质量、力矩、摩擦系数和阻尼是试验默认值。若车辆有 load 几何，须给 cargo_kg 填正值，空载填零。

```bash
cd "$MRP"
cp -n configs/dynamics.example.json "$INPUT/dynamics.json"
# 将 run 改为已通过的单车 RUN 绝对路径，核对 physics 参数
python3 -B -m isaac_runtime.dynamics --config "$INPUT/dynamics.json" --root /work/mrp/runs/d01
```

在原场景 Stop、Attach 新目录、Play。无需启动 ROS。程序用 PhysX 刚体、质量、车轮摩擦材质、旋转驱动关节、双舵转向关节和固定货物关节，按上一趟记录的轮速和转角驱动。差速用四只、双舵用两只带偏距的被动脚轮，分别设置无驱动的回转和滚动关节。全向轮的被动滚子用带单自由度的球形接触体近似。车身位置只在初始装配时写入，运行中读回 PhysX 位姿及轮体旋转。physx.jsonl 中记录参考序号、位置误差、轮速和接触滑移估计。bench_result.json 的 recorded 仅代表记录成功。该实验属于开环动力学对照，未把真实动力学反馈接入 Nav2，也不使用它替代正式的碰撞和 3 mm 验收。需要目标机验证关节轴、材质绑定、质量惯量、地面接触、求解稳定性、轮转方向及 PhysX 接口。

#### 仅本地独立测试时使用的替代入口

已在 Full Kit 挂载时跳过下面这条命令。它会通过 SimulationApp 启动独立实例并自行加载 USD。加 `--gui` 可显示该实例。

```bash
cd "$MRP"
"$ISAAC_ROOT/python.sh" -B -m isaac_runtime.run --isaac-root "$ISAAC_ROOT" --run "$RUN"
```

#### 终端 B：容器内启动 ROS

终端 B 使用同一组公共变量。准备好后及时启动 ROS，避免超出握手等待时间。多车也只执行一次，传入包含 fleet.json 的根目录。

```bash
source /opt/ros/jazzy/setup.bash
source "$MRP/ros2_ws/install/setup.bash"
ros2 launch mrp_bringup single_course.launch.py run:="$RUN"
```

默认只开一扇 RViz 窗口，显示全部任务车。`observe:=robot02` 选择第二台车的局部代价地图、扫描、TF 和跟随视角。无需 observe:=all，该选项会开多个窗口。`rviz:=false` 关闭显示。

每辆车使用独立颜色，模型和轨迹均在 map 下发布。以 robot02 为例，在 Displays 可单独切换以下内容。

| 显示项 | 含义 |
| --- | --- |
| robot02 Model and error | 车体、前端、轮组与实时转角，车号、车型、状态及几何中心误差 mm 和最短角误差 deg |
| robot02 Plan | Nav2 全局计划，按车号分色 |
| robot02 Travelled | 半透明 GT 基座轨迹，保留最近 600 次扫描 |
| robot02 Prediction | 橙色矩形显示当前速度外推 0.4 至 2 秒的占用。末端调姿显示转动包络，停车清除 |

状态 queued 表示待发，yield 表示让行。独立 parked 列表中的无任务车仍用青绿色外廓。Carter 使用标定简模，其官方 USD 只由 Isaac 加载。实时误差用于观察，最终验收看停稳窗口。若机器卡顿可先关闭不需要的 Prediction、路径和点云。

等全部任务退出后执行验收。中途 Ctrl+C 会中断试验，先检查并结束两个终端的残留进程，再换新 RUN。不要复用同一批次或删除锁文件强行重启。

```bash
cd "$MRP"
python3 -B -m evaluation.verify --run "$RUN"
echo "exit=$?"
```

退出码 0 表示通过，1 表示失败，2 表示证据无效或不完整。多车验收必须传根目录。只复算一个子目录不会验证车辆间相对运动。

## 6. 窄道、交叉口和重规划

### 末端调姿与路边绕行

车队自动识别末端调姿。Nav2 阶段要求控制原点距目标不超过 10 cm，精停阶段沿用精停控制器的 0.05 mm 位置切换阈值。实际和请求平移速度都不超过 0.03 m/s 且正在转向或请求转向时，RViz 标签变为紫色 aligning。调姿被邻车阻挡时显示橙色 aligning_wait。调姿只影响交通判断，控制权仍由当前 Nav2 或精停控制器持有。

转向范围按控制原点、轮组外廓和目标方向计算，考虑偏置、制动角和小幅平移，最多预留两秒可转过的角度。每步更新，车辆不再凭调姿占用整个交通区。旁车路径进入该范围时先让行并由 Nav2 更新路线。若有车正在转动范围内驶出，调姿车在冲突时等待。完全停稳后只按实际轮廓避障。矩形预测偏保守，过窄或无替代路线时可能等到超时。

更新后重新构建 mrp_bringup 并在新 RUN 目录准备车队。检查调姿车 raw_gt.jsonl 中的 alignment_world，依次为世界坐标下预测矩形中心 X、Y、偏航、半长、半宽。该字段用于排查，不能代替实际扫掠和 GT 验收。

### 固定机台与车辆分层

车队或含 parked 的场景使用以下分层。无其他车的单车沿用 scan。静态地图、场景层和车辆层按最大代价合并，再执行车型膨胀。清除车辆回波不会抹去静态地图里的机台。

| RViz 显示 | 来源与用途 |
| --- | --- |
| Shared map | 现场 /map，灰度表示墙、机台等静态栅格。地图本身没有设备类别标签 |
| Static scene returns | scene_scan 灰色，来自三层 PhysX 场景回波 |
| Fleet vehicles and turns | planning_scan 紫色，来自其他车真值外廓和末端调姿包络，可能感知机台后方的车 |
| Virtual laser | scan 取场景与当前车辆的最近回波，供碰撞监控使用 |

新模板 clearance_m.static 为 0.01 米，应用于地图起终点、Nav2 足迹填充和 PhysX 静态扫掠。clearance_m.vehicle 为 0.05 米，应用于车间扫掠、避让和复算。共享起点至少保留 0.05 米。规划车辆层增加两者的正差，若静态值较大则 Nav2 采用更保守的共同足迹。旧配置未填该对象时两项均为 0.01 米。以上为仿真初值，需要结合地图分辨率和通道净宽验证。

建议先用两辆车验证。将 A 的目标放在过道旁，设置与来向不同的目标角度。观察 B 能否从净空充足的一侧通过。再将 A 的目标调整到转向时会部分占道的位置，检查 B 的代价地图、重规划路径及让行情况。最后核实 A 停稳后预测范围消退，B 仍能感知 A。每次调整使用新的 RUN。

```mermaid
flowchart LR
 A[各车当前位姿与速度] --> B[预测未来两秒的占用]
 B --> C{预计冲突}
 C -- 否 --> D[继续跟踪]
 C -- 是 --> E{哪一方可先清空}
 E -- 仅一方可行 --> F[让可行车辆先走]
 E -- 都能通过 --> G[按区域占用和任务优先级]
 E -- 都无空间 --> H[制动并等待新路径]
 F --> I[核对本步相对扫掠]
 G --> I
 D --> I
 H --> I
 I --> J{安全检查通过}
 J -- 是 --> K[执行并更新扫描]
 J -- 否 --> L[全队锁停并记录失败]
 K --> A
```

**同向跟车**。独立起点允许全队复位后并行发目标，共用起点则每辆车放行后单独发目标。预测以当前速度为主，按 0.1 秒间隔检查未来两秒，碰到前方慢车时让后车减速。已停住的车依靠当前需求判断是否可以重新起步。同一窄道允许多车同向行驶，仍需通过车间扫掠。实际跟车距离会受到 Nav2 和碰撞监控器影响。

**对向会车**。先进入窄道的车优先清空区域。其他车可以到达入口附近，再根据预计占用让行。每辆车独立接收其他车的有向矩形回波和静态场景射线的较近值。车辆离开后，扫描清除观测层的旧障碍。全局与局部规划仍在运行。行为树目标频率是每仿真秒重新规划一次，实际取决于计算耗时。

**相互阻塞**。两车预测相交时，如果让低优先级车停在原地仍会挡住高优先级车，而让高优先级车停住能让另一车先走，则交换让行顺序。多车反复检查，防止刚让行的车又成为后车的新障碍。这个方法能解除部分互等。对于已经在单车宽通道里迎面相遇、双方都没有可用绕路的情形，当前没有自动倒退到会车点或完整的时空联合规划。此时会等待重新规划，超过进展或任务上限则失败。必须保留几何上可用的绕行或会车空间，不能保证所有交通布局都能解开。

**边界**。这套机制模拟受本平台控制的车辆。不会自动识别场景里任意移动行人或外部叉车。其他车按保守外廓模拟回波，三层扫描可能漏掉细杆与层间障碍。局部速度预测不等价于未来真实轨迹。最后一道检查仍使用实际轮组可执行速度形成的扫掠上界，触发后不会直接写入目标或穿过障碍。任一成员异常会使本批次停止。

## 7. 内网共享机器卡顿与 W 形摆动

RTF 低不必然导致摆动。低速后有所改善，也可能与控制迟延、曲率、局部规划、轮子对舵速度或反复切换路线有关。先记录同一任务的对照数据，避免同时改多个参数。

1. 先用一台车、无 Isaac 图形和 `rviz:=false`。保留相同场景、起终点和算法。逐次增加显示或车辆数，比较每趟 RTF 和指令年龄。
2. 导航速度订阅只保留最新一条。导航和精停总时限分别为 150、40 仿真秒。指令时限见 [低 RTF 配置](#p3)，车辆反馈超时 0.75 现实秒及 action 反馈监测仍保留。扫描要求每六个仿真步收到一次，同时限制扫描的仿真时间间隔。
3. `reversal_confirm_s` 默认 0.10 仿真秒，可设 0 到 0.20。纵向、横向或偏航的明显反向请求需连续确认。确认期间向执行层请求零速，按车型减速。零速要求立即传递。该措施只作用于导航阶段，不替代转舵、精停与碰撞检查。设为 0 可做对照。过大会导致反复减速或错过必要转向。
4. 查看每车 `ros_trial.json` 的 timing。rtf 为本窗口仿真时间与现实时间比值，max_cmd_age_ms 用仿真时钟计算，reversal_brakes 为累计被保护器改为制动的命令数，confirmed_reversals 为累计确认的分量反向次数。它们不能单独证明车体发生了摆动。请对照 raw_gt.jsonl 的 drive_vxyw、measured_vxyw、steer_rad、yielding 及 RViz 轨迹。
5. 如果规划路径左右跳，看 plan_observations 和代价地图更新。若规划平稳但车身左右摆，对照指令年龄、实际偏航角速度和舵角。差速可比较 NavFn + DWB 与 NavFn + RPP。全向车型比较 DWB 与 MPPI。双舵轮先检查是否频繁出现 aligning、braking_for_steer。
6. 共享机器负载高时先减少图形开销和同时运行的车辆，确认物理步和控制链能跟上再调速度、采样数、膨胀或预测窗口。不要通过屏蔽超时、关掉碰撞检测或放宽精度门槛制造通过结果。

以下命令适用于车队。单车把 DIR 设为 RUN。看最新几个实际窗口，空列表说明未记录够一秒或任务提前退出。

```bash
export DIR="$RUN/robot01"
python3 -B - "$DIR" <<'PY'
import json, pathlib, sys
report = json.loads((pathlib.Path(sys.argv[1]) / 'ros_trial.json').read_text())
print(report.get('status'), report.get('fault'))
for window in report.get('timing', [])[-10:]:
    print(window)
PY
```

## 8. 验收与故障定位

### 到站后查看机台净距

在公共场景 JSON 顶层填写 `measurement_range_m`（默认 3 米）。在已有的 `coverage` 内增加 `machine_roots` 列表。假设原有 obstacle_roots 包含 /World/LineA，两台机台的 USD 根节点可以写成以下形式。

```json
"machine_roots": ["/World/LineA/Press01", "/World/LineA/Press02"]
```

请从 Isaac 的 Stage 树复制实际路径。每台机台都要有已审核的碰撞体，路径可以是 obstacle_roots 中的一项或其子树。不要把包含墙和设备的整条产线标为机台。多个设备共用同一个不可区分的碰撞网格时，只能报告该网格的距离。未填或空列表时，仍报告静态障碍物净距，机台专属距离为 null。

每台车停稳并进入 done 时，用当帧真实车身朝向，从整车包络的前、左、右、后四个面分别沿法向扩展查询箱。检测覆盖全车高度和对应面的宽度，含轮组及可转动范围。结果以机台 PhysX 碰撞体为基准，不使用地图像素，不扣除安全余量。斜角外的物体可能不在任何面的投影内。另做完整包络和带余量包络的重叠检查。其他任务车和 parked 车辆由车间扫掠处理，不计入机台距离。

每车目录的 arrival.json 当场保存 report 和原始 probes。RViz 标签 F/L/R/B 为前、左、右、后，M 表示机台，S 表示其他或未能确认类别的静态障碍物，-- 表示测量范围内未命中。最后一台车完成后 RViz 可能马上退出，文件结果会保留。单车运行时把下面目录改成 RUN。

```bash
python3 -B - "$RUN/robot01/arrival.json" <<'PY'
import json, sys
with open(sys.argv[1], encoding="utf-8") as f:
    report = json.load(f)["report"]
print("包络重叠", report["envelope_overlap"], "安全区命中", report["margin_hits"])
for face, item in report["faces"].items():
    print(face, item["status"], "静态净距 mm", item["gap_mm"],
          "机台净距 mm", item["machine_gap_mm"], item["paths"])
PY
```

四个方向只取最先遇到的固定障碍物。墙体挡在机台前、同一距离区间同时出现墙和机台、超出量程时均不提供确定的机台距离。二分搜索区间宽度不超过 0.1 mm，报告区间下界。该数值是算法分辨率，实测准确度还受碰撞网格、物理查询和场景标定影响。若车体已经重叠，查看 contact_paths，不能把重叠解读成正净距。到达前扫掠锁停时可能没有 arrival.json，请看 isaac_result.json 的 fault。扫掠被拦截代表本趟失败，不等于模型实际穿透。

| 文件 | 应核对的内容 |
| --- | --- |
| 根目录 fleet.json | 车队成员及每份 manifest 的哈希，单车无此文件 |
| case.json | 生效车型、坐标、地图、插件组合、任务分配与交通区 |
| manifest.json | 输入哈希、地图签名、证据版本、参数与行为树校验 |
| nav2.yaml、replan.xml | 本趟实际使用的导航参数与重规划行为树 |
| isaac.started、ros_trial.started | 一次性运行标记。车队的 Isaac 标记只在根目录创建 |
| io.sock | 单车通信端点，进程退出时移除，不能复制后复用 |
| observer.rviz | 启用 RViz 时生成的实例配置 |
| isaac_preflight.json | 场景依赖、配准、探针、激光高度及 Carter 证据 |
| raw_gt.jsonl | 逐步 USD 位姿、原始反馈、执行速度、轮组状态、放行与让行记录 |
| arrival.json | 四面净距、命中路径、包络重叠和安全余量检查。evaluation.json 中单车看 arrival，车队看 robots 下各车的 arrival。离线复算核对采样位姿和每次查询记录，不重新运行 PhysX |
| isaac_result.json、ros_trial.json | 两端结束状态、失败原因、序号、目标记录、计划与时序诊断 |
| evaluation.json | 离线复算结论，车队根目录包含各车结果和同步帧数 |

精停以零误差为目标。控制原点的数值停止阈值为 0.05 mm、0.01°，中心偏置会影响实际几何中心误差。40 仿真秒精停时限的最后一秒，若几何中心和偏航已在验收容差内，允许制动并在停稳后复核。ros_trial.json 的 fine_exit 记录退出方式。查看 evaluation.json 的 position_error_mm 和 shortest_yaw_error_deg 获取实测误差。

### 多车联调时检查哪些记录

1. 在小车已进入导航后暂停物理反馈，确认超过 0.75 秒墙钟时间会锁停。相同源时间戳的重复指令不能续期，允许同时间戳制动。5% RTF 下先检查每步墙钟间隔，再检查仿真时间的指令年龄。宿主机和容器须共享单调时钟基准。
2. 启用避让位时重新准备运行目录。多车 Nav2 的无进展时间至少为 50 仿真秒，给 45 仿真秒的避让过程留出余量。检查退让车进入避让位、另一车通过、退让车恢复任务的原始记录。每步仍检查静态和车间扫掠。
3. 下一轮的起点应等于上一轮通过验收的实测中心。任务目录和插单目录需位于支持文件锁的同机共享挂载。通过命令行插单，避免手工改写运行中的任务清单。
4. 批测报告中出现 `incomplete` 时先核对 `evaluated.json` 是否已写入。若出现 `invalid`，保留原目录排查原始样本、车型尺寸、载荷和任务归属。动力学回放需要新的运行目录，重复挂载会被拒绝。

每车最终停稳窗口至少 0.5 仿真秒，几何中心误差不超过 3 mm、最短偏航误差不超过 3°，全程零碰撞。车队还必须有一致的帧数、时间戳、复位顺序及无交叠的车间扫掠。失败时优先看首个故障，其他车辆可能因联锁而退出。

| 现象 | 先查哪里 |
| --- | --- |
| 模板不能准备 | null 是待填现场数据。不要把测试夹具改名充当正式输入 |
| 找不到地图或哈希不符 | 核对两端同路径挂载、地图 YAML 的 image 与实际图片。仅 carter_test 需检查官方工作区 |
| Isaac 报缺材质或 USD | 检查引用链、纹理和版本，尤其是 Carter。只复制入口文件不够 |
| Nav2 没有激活 | 检查 ROS 域、插件、当前节点的参数、地图和 TF。确认只启动一个车队入口 |
| RViz 无数据 | 检查 observe 选择、对应实例命名空间、TF 话题、时钟和 QoS |
| 车队停住 | 区分 ready、yield、nav_stop、fine 和 fault。查看是否有其他车占住通道，检查 zones 和绕路空间 |
| 退出码为 2 | 检查是否拿错 RUN、证据缺失、版本不匹配或快照被修改 |

建议在目标机保存以下用例的原始证据。先单车直线与转弯，再两车平行、同向跟随、十字交叉、对向可绕行、不可绕行、断流锁停、低 RTF 对照，最后五车和九车。不可通行的负例应安全失败。离线测试不能替代这些试验。
