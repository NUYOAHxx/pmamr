# 内网现场尺寸搜索与闭环复核

[Full Kit 工作台操作手册](WORKBENCH.md) · 任务编辑、连续测试恢复、三维筛选和选型报告。

**内网从自己的地图重新计算。** 只复制最新的 `dist/production-copy.txt`，整份保存为 `mrp.py`。下面给出同机共享目录示例。请换成宿主和 Nav2 容器都能访问的实际绝对路径。每次解包、预筛、准备和重测都用新目录。

```bash
python3 -I mrp.py /work/mrp/production-v2
export MRP=/work/mrp/production-v2
export INPUT=/work/mrp/input
export RUNS=/work/mrp/runs
cd "$MRP"
mkdir -p "$RUNS"
python3 -B -m unittest discover -s tests -q
```

预筛可以在宿主或容器本地运行，不需要网络、ROS 或 Kit。PNG 读取需本地 Python 已安装 Pillow。用新版本重新构建 ROS 工作区并在 Full Kit 重新加载该版本扩展，避免旧 ROS 节点无法识别 turn 和 depart。具体命令见 [内网迁移手册](GUIDE.md#4-内网迁移清单)。

## 1　准备现场输入

已有场景配置可直接使用。缺少时参考 [course.example.json](configs/course.example.json) 填写 `warehouse.json`。该文件指向内网 Full Kit 打开的正式 USD、现有的整场切片 YAML 和 PNG 或 PGM。使用 `map_source = site`，核实米制地图、原点、配准锚点、地面、起点、机台碰撞体和探针。机台应在静态地图内。停放小车填在 `parked` 中，勿重复画到地图。静态净距 `clearance_m.static` 至少 0.10 m，车间净距单独设 `vehicle`。10 mm 地面修整由 floor_clearance_m 管理。

### 已有九点或多工位批测文件

```bash
python3 -B -m vehicle_core.site_search --course "$INPUT/warehouse.json" \
  --targets "$INPUT/nine.json" --out "$INPUT/site-scan.json"
```

命令从九点文件的 variants 读取每种车型的 vehicle 基础定义。无 variants 时使用现场 course 的 vehicle。尺寸矩阵在新文件内设置，原文件不改。多种不同标定的同名底盘需拆分测试。若只有一种已标定，默认只搜索这一种。要增加车型，按模板同时添加 scan.models 和 site_search.base_vehicles 条目。

- **目标为停车中心**。全部目标是 goal_center_map 时，只检查指定中心姿态及通道，实测到站停稳结束。中心坐标不能推断机台表面。不同尺寸的车头间距会变化。
- **目标为机台表面**。使用 station_map、machine_root、side 和 gap_mm，允许车体中心随实际包络尺寸变化。全为 front 时启用切入和转出。两个模式请拆开。引用已有工位表后，修改工位应改 targets_file 指向的原文件并重新预筛。
- 载荷矩阵和算法组合不会从九点文件自动继承。先按车型几何搜索，再用 [选型配置](configs/selection.example.json) 对候选测载荷与算法。静态尺寸筛选不能证明算法优劣。

### 没有批测文件

复制 [site-scan.example.json](configs/site-scan.example.json) 到现场输入目录，填入自己的工位列表。每个工位指定唯一 ID、已审核的 USD 机台路径、杆面点 X/Y 和车头朝向。单位为米和弧度，角度相对于地图 +X 逆时针。turn_direction 取 auto、left 或 right，表示绕控制轴转向的方向，随后沿车尾方向倒出一车长。车头默认目标 120 mm，可按现场要求修改，但要大于静态净距并为地图分辨率和控制误差留空间。没有实测点位时不应填入示意坐标。

```bash
cp -n configs/site-scan.example.json "$INPUT/site-scan.json"
```

模板的模型和尺寸都是起始示例。按实际车辆核对 overrides 中的 center_x、center_y、wheels、安装位置、轮径、舵角限位和车速。模型尺寸联动按比例缩放轴位和偏置，轮径不会同比缩放。现场若安装关系不能同比缩放，请按每种实际设计单独建立 variants 批次。官方 Carter 只支持固定资产基线。

## 2　搜索与细筛

修改 scan 的 length_mm、width_mm、height_mm，各为 [下限,上限,步长]。先固定车高，粗扫长宽。建议首次仅一个工位和小范围。内网模板默认长 840–950、宽 510–670、高 612 mm。若贵方车辆不同请先改范围。输入点越多耗时越长。为了对比可重复，程序不会根据结果自动缩小 100 mm 硬净距或移动工位。

```bash
python3 -B -m vehicle_core.batch screen --config "$INPUT/site-scan.json" --root "$RUNS/site01"
```

用浏览器打开 site01/results.html。预筛看完整外廓、切入扫掠、带偏置转向、倒出、已知停放车辆和二维静态通道必要条件。路线中途的动态绕行、定位误差、上方突出物和真实转舵时延仍需实测。现场输入、机台和停放位置发生变化时必须重新扫描。地图快照和回放文件包含现场信息，应留在内网。

- `finalists.json` 每款底盘、每个载荷选全部工位都满足条件且底面积最大的组合。相同面积时以车高和枚举顺序处理平局。无共同解时不生成文件。先看逐工位结果、失败原因，再调整尺寸范围或核查实测数据。
- `refine.json` 用 refine_mm 在所有不被其他组合同时超越长宽的候选附近各扩一个粗步长，并限制在原范围内。保留原边界候选。默认步长 10 mm，仅支持固定高度的纯尺寸搜索。想保留离散的可行区域时，用更小步长做全范围搜索。报告给出的最大值只对实际检查的样本有效。
- `site-inputs.json` 记录现场 course、USD 主文件、地图、工位文件和搜索参数的 SHA-256。现场变更后旧结果拒绝准备，需新建预筛目录。依赖层和真实几何另由 Kit 核验。

```bash
BEST="$RUNS/site01"
if test -f "$BEST/refine.json"; then
  python3 -B -m vehicle_core.batch screen --config "$BEST/refine.json" --root "$RUNS/site01-fine" || exit 1
  BEST="$RUNS/site01-fine"
fi
python3 -B -m vehicle_core.batch prepare --config "$BEST/finalists.json" --root "$RUNS/site01-test"
```

**Full Kit 图形入口**。也可在停止时间线时填入 site-scan.json 和全新的输出目录，点 Screen map。后台处理，Monitor 显示已处理数量。可选 Load finer scan 后再次 Screen map。点 Use finalists from screen，再点 Prepare batch。核对生成目录后 Attach、Play。CLI 已准备好则直接 Attach 测试目录。筛选目录不能 Attach。不要同时启动 CLI 和 GUI 写同一目录。

## 3　复盘与重测

批测完成后打开测试目录的 results.html。切换工位及车辆，拖动滑块或播放。预筛方案只画预停至倒出。已完成和有完整中断证据的试验使用原始 GT 降采样轨迹，可看车头、外包络、净距虚线、时间、阶段和中断原因。轨迹采样只用于显示。正式验收按全部原始样本复算。

- results.csv 的 failure_code、failure_label 和 reason 对应分类、中文说明和原始原因。结合 failed_phase、blocked、static_min_mm 和 peer_min_mm 定位问题。
- nav_short_yaw_changes 和 nav_short_drive_changes 分别统计导航中每个方向持续不超过 0.5 仿真秒就发生的偏航反向及前后换向。与 RTF、消息延迟、转向耗时、实际轨迹一起看，不能单独判为故障。
- selection.json 的 station_maxima 为每工位最大底面积组合。screen_frontier 保留不同长宽取舍。ranking 只对相同工位、重复次数、同载荷且有完整成功和净距证据的组合推荐。重试子集单独留证。
- 只重测已确认失败点时，等待整批完成，在面板输入失败的运行编号（空格分隔，留空为所有失败点）和新目录，点 Prepare failed runs。也可用下面的命令，编号换成实际值。

```bash
python3 -B -m vehicle_core.batch retry-failed --root "$RUNS/site01-test" \
  --new-root "$RUNS/site01-retry" --runs r00003 r00007
```

## 文件索引

| 文件 | 用途 |
|---|---|
| vehicle_core/site_search.py | 现场配置生成、输入校验和局部细筛 |
| vehicle_core/experiments.py | 展开尺寸、载荷和算法组合 |
| vehicle_core/slot.py | 搜索并检查预停、转向和倒出，按反馈控制 |
| vehicle_core/batch.py | 批次准备、证据汇总、重试和入围文件 |
| evaluation/selection.py | 检查比较范围、失败分类、逐工位和长宽边界 |
| evaluation/comparison.py | 选型排名与多轨迹叠加 |
| evaluation/replay.py | 内嵌栅格和离线回放界面 |
| tests/test_site_search.py | 现场模型传递、改图失效、细筛、停车避让和报告回归 |
