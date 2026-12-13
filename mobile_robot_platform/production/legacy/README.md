# 移动机器人选型平台 · 单车导航与离线筛查

从 `mobile_robot_platform/` 根目录使用下列入口。

- **默认导航：NVIDIA Carter Small Warehouse 与官方 RViz**。`bash ros/carter_baseline.sh check` 核对项目内的官方工作区，Linux 上由同一脚本构建和启动 ROS 侧。 [基线说明](ros/mrp_nav/README.md#nvidia-carter-仓库基线)
- **自建仓库五车九点**。`sim.warehouse_loop` 搭配 `ros/mrp_nav` 的 launch、桥接和任务机，车型及目标位于 `config/warehouse_01/`。历史 45 条路径来自离线几何复核，Nav2 闭环待实测。 [九点试验](ros/mrp_nav/README.md#自建仓库九点试验) · [历史产物索引](runs/README.md)
- **Mac 选型工作台与预览**。`python3 -B -m studio` 启动工作台，`python3 -B -m preview --manifest config/fixture.json` 生成平面预览。 [工作台](studio/README.md) · [预览](preview/README.md)

`core/` 提供配置与运动学，`sim/` 和 `warehouse/` 提供车辆、场景与几何复核，`config/` 和 `assets/` 保存本地试验输入。闭环结果写入 `runs/nav2/`。 [场景和车辆](sim/README.md)

## 空场样例

**仅供合成筛查。** 四个样例共用空场景、空白栅格、虚构起点和九个合成目标。真实场景、配准、车辆实测参数和正式点位尚未交付。加载器拒绝 `formal`，没有隐式回退。预览演示直通道运动，不能证明九点可达、无碰撞或停准。

## 从复制目录运行

复制整个 `mobile_robot_platform`，在副本根目录执行。配置、运动学、几何检查与平面预览使用 Python 3.9+ 标准库，无需父仓库、联网、ROS 或 Isaac Sim。根包版本见 `__init__.py`，配置版本为整数 1。

```sh
python3 -B -m core validate --manifest config/fixture.json \
  --manifest config/fixture_mecanum.json --manifest config/fixture_omni4.json \
  --manifest config/fixture_dual_steer.json
python3 -B -m unittest discover -s tests -p test_config.py -v
python3 -B -m unittest discover -s tests -v
python3 -B -m preview --manifest config/fixture.json \
  --manifest config/fixture_dual_steer.json --aisle-mm 1200 --headless
```

去掉 `--headless` 生成独立的 HTML 与 JSON。见[预览说明](preview/README.md)和[运动学说明](docs/kinematics.md)。

## 调整车辆与场景

复制一份清单和它指向的车辆文件，调整清单的 `vehicle`、`run_id`。各变体共用场景、任务、速度与试验条件，便于分离尺寸和轮系的影响。

|清单|底盘|样例布局|
|---|---|---|
|config/fixture.json|diff|左右差速|
|config/fixture_mecanum.json|mecanum|四角，滚子手性依次为 −、+、+、−|
|config/fixture_omni4.json|omni4|四角安装，驱动轮向为 ±45°|
|config/fixture_dual_steer.json|dual_steer|左前、右后，仅为一种可修改的安装方式|

- `config/vehicles/` 中的 `envelope_mm` 是包含所有启用部件的整车最大长、宽、高，初值 810 × 510 × 650 mm。改尺寸时同步核对轮位、轮对、安装件和地面高度。实体四角取 `vehicle.footprint()`，导航取 `vehicle.footprint(navigation=True)`，每侧只增加一次 `padding_mm`。轮组按圆柱检查，舵轮校验全转向范围，要求至少 180° 可转范围以支持反转等价解。差速控制原点位于轮轴线上。
- `wheels.items` 逐轮填写 `xyz_mm`、轮径、宽度、滚动方向和关节参数。轮轴为滚动方向的左法向，符号由关节 sign 指定。麦克纳姆投影的侧向系数为手性乘滚子角余切。轴距与轮距按同轴对齐的两轮 ID 配对检查，不适用时距离和轮对同时填 null。双舵轮使用逐轮位置，无固定轴距或对称假设。
- `sensors` 与 `payload` 在此阶段只表达基座轴对齐包围盒，每项填写 `id`、`xyz_mm`、`size_mm` 和布尔值 `enabled`。示例均为空。可选 `dynamics` 为 null 表示未建模，或提供 `mass_kg`、`com_m`、对称正定且满足主惯量三角条件的 `inertia_kg_m2`、`static_friction`、`dynamic_friction`、`restitution`。这里只校验参数，执行模式限单车 kinematic。
- `config/limits.json` 统一限制前进、倒退、横移、精停合速、偏航、加减速与舵转。差速禁止横移。各上限必须为正。单轮驱动上限用 rad/s，舵转上限用 °/s。`config/profile.json` 的步长、超时、停稳等值为合成试验建议值。
- 全部 JSON 路径相对复制根，地图图片相对 YAML。禁止绝对路径、远程资源和解析后越界的符号链接。场景仅接受独立、米制、Z 向上的 ASCII USDA，禁止外部资产引用；文本检查不解析完整 USD 语法。地图仅接受平坦 trinary YAML，字段见 `assets/fixtures/grid.yaml`，数字和数组按 JSON 字面量填写，PGM 支持 8 位 P2/P5。校验栅格数据长度和阈值，未执行占用分析。
- `config/scene.json` 中的 `world_T_map` 与至少三个不共线平面控制点应一致，合成残差容许 1 微米。地图 origin 的第三项按 ROS 地图约定用弧度。其余姿态采用 `x_m, y_m, yaw_deg`，+x 向前、+y 向左，逆时针为正。平面变换与 z 高度分开处理，不支持倾斜基座或坡面。
- `config/mission.json` 仅接受 independent。起点和九个不同 ID 的目标默认以 center 为参考，也可指定 base_link 或具备 `base_T_reference` 平面外参的自定义参考。可选 `pre_pose` 沿用同一参考。成对填写 `approach_yaw_deg` 与 `approach_length_m` 可反推预位，同时给出时必须匹配。差速仅允许同向姿态下的直线前进或倒退接近。

## 公共 API 和联调

`core.config.load_manifest(manifest, *, root=ROOT)` 读取根相对路径，返回 `core.models.Config`。失败抛出 `ConfigError`。默认根由包文件定位，显式 root 供隔离试验使用。数据模型冻结，内部统一为米、秒、弧度。目标的 `pose`、`base_pose`、`center_pose` 分别为参考点、基座和几何中心在 map 中的位姿。地图像素中心用 `scene.pixel_center(i, j)` 计算。

以下命令对每份清单使用同一加载结果检查后三模块。USD 几何检查无需 OpenUSD。

```sh
python3 -B - <<'PY'
from pathlib import Path
from core.config import load_manifest
from core.kinematics import Kinematics
from sim import check_geometry
from preview.trajectory import simulate

for manifest in sorted(Path("config").glob("fixture*.json")):
    cfg = load_manifest(manifest)
    step = Kinematics(cfg.vehicle, cfg.limits).step((.1, 0, 0), .1)
    print(manifest, step.actual, check_geometry(cfg.vehicle), len(simulate(cfg)["frames"]))
PY
```

在已安装 OpenUSD Python 绑定的环境中，逐一为四种底盘创建内存场景并打印默认 prim 路径。`build_stage(v)` 直接读取车辆模型中的 Carter 资产声明和动力学参数。若配置了动力学参数，还需安装 NumPy。

```sh
python3 -B - <<'PY'
from pathlib import Path
from core.config import load_manifest
from sim import build_stage

for manifest in sorted(Path("config").glob("fixture*.json")):
    v = load_manifest(manifest).vehicle
    stage = build_stage(v)
    print(v.drive, stage.GetDefaultPrim().GetPath())
PY
```

Carter 限 diff，需将 source 设为 carter 并增加同名对象，含 asset_id、version、usd、root_prim 和 joint_map（驱动关节名映射到相对 prim 路径）。公共层只查声明、本地文件和映射完整性，实际引用、单位、轮轴与包络需交由 USD 适配器检查。本地 assets/external 有 Nova Carter 文件，完整依赖及关节仍待核实。

## 待验证

正式资产来源及摘要、实际控制点、三维干涉、关节和接触、传感器、Isaac Sim 5.1.0、ROS 2 Jazzy、Nav2、GT 定位与独立验收均需在目标 Linux 断网环境取证。阶段 2 未执行正式九点任务。详见[需求](docs/01-需求规格.md)、[架构](docs/02-架构与目录设计.md)、[接口](docs/03-配置及接口规范.md)及[验收](docs/04-测试验收规范.md)。
