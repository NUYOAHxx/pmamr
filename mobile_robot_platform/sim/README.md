# 阶段 2 · USD 车辆模型与资产加载

在复制后的 `mobile_robot_platform/` 根目录执行。公共入口为 `core.load_manifest`，所有车型均读取同一份 SI 单位的 `cfg.vehicle`。默认根目录由包位置推导。若加载时指定 `root`，请把同一根目录传入生成和导出接口。

## 生成与检查

```python
from core import load_manifest
from sim import check_geometry, build_stage, export_vehicle

cfg = load_manifest("config/fixture_dual_steer.json")
print(check_geometry(cfg.vehicle))  # (0.81, 0.51, 0.65)
stage = build_stage(cfg.vehicle, mode=cfg.profile.mode)
print(stage.GetDefaultPrim().GetPath())  # /base_link
print(export_vehicle(cfg.vehicle, "runs/check/dual.usda", mode=cfg.profile.mode))
```

- `check_geometry(vehicle)` 仅需标准库。返回无余量整车长宽高，按实际轮位、车轮圆柱全转向区间的投影极值及已启用附件检查越界。几何中心允许平移和偏航。配置校验由公共加载器负责。
- `build_stage(vehicle, *, mode="kinematic", root=ROOT)` 延迟导入 OpenUSD，返回独立内存 Stage。质量惯量非空时还需 NumPy。内存中的 Carter 路径为解析后的本机路径。
- `export_vehicle(vehicle, output, *, mode="kinematic", root=ROOT)` 返回文件 Path，要求输出为根目录内新建的相对 `.usda` 文件。自动创建目录、重写相对引用、拒绝覆盖。搬迁时连同依赖复制整个子项目。
- `sim.isaac_check` 是单独的无界面加载检查，只在入口启动 SimulationApp 并新建空 Stage。不会启动 ROS、执行任务或驱动关节。

## 模型口径

米、千克、Z 向上。默认 prim `/base_link` 为唯一启用的运动学刚体，原点按车型定义，加载时未施加场景位姿。合成基线轮底为 z = −0.325 m，放在水平地面上时基座需高出地面 0.325 m。实际场景需按配置换算。以下路径均相对默认 prim。

|路径|含义|
|---|---|
|`center/envelope`|guide 用途的整车碰撞盒，与 `vehicle.footprint()` 同源。导航余量只由 `footprint(navigation=True)` 添加。|
|`center/body`|与工作台共享车架、上装及被动脚轮网格。脚轮以偏心随动零位显示，不计入驱动关节。选型和碰撞均以 envelope 为准。|
|`wheels/<id>/tire`|隐藏的名义尺寸圆柱沿局部 Y 轴，轮座按实际位置和零位偏航布置。麦克纳姆存储滚子角与手性，全向轮按滚动方向安装，双舵轮可调整逐轮坐标。|
|`wheels/<id>/rotor`、`mount`|可见转子及驱动安装件。转子随驱动轴转动，舵轮固定板单列于 `steer_mounts`。滚子、压紧机构及电机仅作几何表达。|
|`joints/<name>`|预留的 RevoluteJoint，驱动沿局部 Y，转向沿 Z，保留符号、零偏、角限位与速率。命令角按 sign × (q − zero) 换算机械增量。关节禁用，轮组不参加独立接触。|
|`sensors/<id>`、`payload/<id>`|基座系安装点。启用时添加轴对齐 bounds。禁用时保留安装点，不计外廓。当前公共模型仅有位置与包围盒，未实现传感器数据、外参旋转或自动合并上装质量。|
|`contact`|提供 dynamics 时写入静摩擦、动摩擦及恢复系数，并通过 physics 材质绑定碰撞盒。整车质量含所选上装，质心相对基座，质心处惯量在基座轴系表达，分解为主惯量与主轴四元数。缺省时标注 dynamicsModeled=false。|

名称无法直接用作 USD 标识符时采用 `_id_` 加 UTF-8 十六进制，原名保留在 vehicle 属性中。模型用于运动学选型，未实现滚子接触、动力学驱动、接触过滤、连续扫掠或物理模式。传入 physics 会报错。

## 接入本地 Nova Carter

使用自己的差速车清单，设置 `source="carter"`，按实物填写 `envelope_mm`、`base_T_center`、`wheels` 和 `carter`。后者包含 `asset_id`、`version`、子项目根相对 `usd`、绝对 prim 路径 `root_prim`，以及从每个 drive_joint 到该 prim 下相对关节路径的 `joint_map`。测试中的 Nova 是现场生成的合成夹具，另有 assets/external 中的本地资产快照，完整性见 assets/external/carter-audit，导航用声明见 config/vehicles/carter.json。

源文件须显式声明米和 Z 向上，引用根应已对齐所声明的 base_link。加载前递归检查本地 USD 层和常见位图依赖，拒绝外部 URI、越界、缺失和未支持的格式。包含 MDL、UDIM 或自定义解析器的资产需要现场整理为受支持的本地依赖。只在可信、断网的目标环境加载现场资源。

引用位于 `Carter`，原始层保持只读。覆盖层关闭源刚体、碰撞和关节，避免重复物理响应。按默认时间的可见 default、render、proxy 包围盒比较中心系六个边界，并核对两端关节锚点、轴向和无限旋转能力。位置容差 0.00001 m，单位轴向量差容差 0.00001。源模型自身应匹配声明外廓，新增附件不得超出。复杂网格包围盒可能保守，真实轮胎尺寸、内部可动部件和完整传感器布局仍需目标机复核。

## 验证

Mac 标准库可执行几何测试。缺少 pxr 时，生成用例显示 skipped。完整测试在隔离的 Python 3.11、usd-core 26.11、NumPy 2.4.6 环境验证过，使用下面同一命令。不要将独立 usd-core 装入 Isaac 环境。

```sh
python3 -B -m unittest discover -s tests -p 'test_sim_usd.py' -v
```

Linux 目标机预装 Isaac Sim 5.1.0，将 ISAAC_SIM_PATH 指向其安装目录。从项目根运行，逐项检查退出码与 `USD_LOAD_OK`，记录版本、加载告警和资产摘要。

```sh
set -e
for manifest in config/fixture.json config/fixture_mecanum.json config/fixture_omni4.json config/fixture_dual_steer.json
do
  "$ISAAC_SIM_PATH/python.sh" -m sim.isaac_check --manifest "$manifest"
done
# 提供本地 Carter 清单后，把 CARTER_MANIFEST 设为根相对路径
"$ISAAC_SIM_PATH/python.sh" -m sim.isaac_check --manifest "$CARTER_MANIFEST"
```

当前公共加载器只允许 fixture。上述命令只检查 Kit 组合和碰撞 API。L01/L02 的目标机搬迁、断网引用、实测包络、真实 Carter 关节和仿真运行均待验，不能据此判定导航或毫米级精度。

## 仓库闭环入口

[warehouse_loop.py](warehouse_loop.py) 由 Isaac 5.1 独立 Python 解释器运行，按 [mrp_nav 说明](../ros/mrp_nav/README.md) 配合 ROS 端使用。读取 assets/scenes/warehouse_01 的固定场景和 config/warehouse_01 的清单。运动学碰撞与理想激光仅支持该静态场景。
