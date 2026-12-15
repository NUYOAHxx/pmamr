# Full Kit 工作台 · 从现场地图到选型报告

适用 Isaac Sim 5.1.0 扩展模式，同机容器运行 Jazzy。保留现有 Full Kit 工作区，MRP Monitor 在左，操作面板在右。中间仍为 Kit 视口。RViz 是独立程序，需要容器具备图形权限。以下操作均在内网进行。

## 先跑两点

1. 将单文件 TXT 全文保存成 mrp.py。选择不存在的新目录，执行以下命令。宿主与容器必须挂载相同绝对路径，包括任务、现场资产、生成的高度数据和运行目录。不要混用旧的扩展与新的 ROS 包。

```bash
python3 -I mrp.py /work/mrp/production-p01
cd /work/mrp/production-p01
sha256sum -c SHA256SUMS
python3 -B -m unittest discover -s tests -q
```

2. 参照 [GUIDE](GUIDE.md) 的扩展加载、ROS 工作区构建与共享目录检查。若依赖已在容器中就绪，在干净终端执行下列命令，保持 station 运行。目录仅允许可信测试人员写入。

```bash
export MRP=/work/mrp/production-p01
source /opt/ros/jazzy/setup.bash
cd "$MRP/ros2_ws"
colcon build --symlink-install --packages-select mrp_bringup
source install/setup.bash
cd "$MRP"
export PYTHONPATH="$MRP${PYTHONPATH:+:$PYTHONPATH}"
mkdir -p /work/mrp/runs
python3 -B -m vehicle_core.station --runs /work/mrp/runs
```

3. 在 Full Kit 手动打开现场 USD，加载完成后保持时间线停止。启用新目录下的 mrp.fullkit。用 [现场配置](SITE_SEARCH.md) 中的已切片地图、覆盖审核、锚点、起点和机台工位。不要把 FAB 坐标用于现场。
4. 用 Browse JSON 选择比较任务后点 Load project。也可选原始 warehouse.json，输入新 JSON 绝对路径，选好预览车型和尺寸，点 New from course + preview size。新任务还没有点位。文件选择器不可用时可直接粘贴本地绝对路径。
5. 输入两个目标。中心目标可用 Map editor，在本地浏览器输入唯一 ID，从车体几何中心拖向车头，下载任务副本，重新 Browse JSON 和 Load project。地图编辑器保存原图栅格和路径信息，请留在内网。也可在面板填地图 X、Y（米）和偏航（度），点 Add map target。JSON 偏航用弧度。机台杆面目标请按实测编辑 station_map、朝向、machine_root、gap_mm，单独做任务。不要用中心点覆盖机台标定。
6. RUN 填新的 /work/mrp/runs/b01。点 Diagnose，核对当前 USD、地图、临时 socket、站点路径、6 秒内心跳、包索引和显示环境变量。该检查无法确认图形授权、DDS 发现或插件成功加载。station 会在共享父目录每两秒更新 .mrp-station.json。若缺失，检查服务版本和挂载。
7. 点 Prepare batch，确认有效条目数，保留 Auto ROS + RViz，点 Attach 后按 Play。站点收到请求时打开 RViz。先看第二点是否复用 Nav2，再扩至九点。保持时间线播放。相邻任务仅目标和比较元数据变化时共用 Nav2，逐点清旧目标和代价地图、复位、等新扫描。更换车型、导航配置、地图或批次会重新启动。结束后保留程序，Stop 后可准备下一批。

## 任务与恢复

- Recent # 左侧的编号从 1 开始，1 为最近记录。历史文件 ~/.mrp/recent.json 只保存最近 12 组路径。历史加载不会自动发车。Save copy 新建副本。Read、Update、Earlier、Later、Remove 按 ID 操作，保存后会修改当前可编辑任务，请先另存。原始场景、冻结任务、入围名单与旧证据保持独立。
- Save settings 写入重复次数和算法。Keep 保留任务设置，Default 移除统一覆盖。单车型自带 navigation 时勿同时选择统一算法。RPP 仅选差速或 Carter。多种组合仍可配置 algorithms 矩阵。
- Pause after target 等当前点结束且验收落盘后暂停，Resume 启动下一点。仅适用于独立批测。不要按 Kit 时间线的暂停键，物理反馈断流会触发锁停。若已是最后一点，正常结束。
- 单点受阻或超时须有完整隔离证据才能继续。整批结束后选新目录并用 Prepare failed runs 重试失败编号。出现 halt.json 时先排查断流、时钟、场景等故障，选新目录后用 Recover unfinished 重新验证剩余项，再手动 Attach。局部重试不会产生全场排名。地图或依赖改变后应重新切片或确认配准，再重新采集和筛选，不能手动改哈希。
- 窄道预览：选择 fleet 或 mission JSON，把 RUN 填成新的空目录，点 Preview fleet aisles。它只写该目录的 traffic.json 和 traffic.svg，打开交通区 SVG 供审核，不改原图也不发车。绿色点为候选临停点，不是已批准车位；先在三维场景、高度覆盖和静态净距中复核，再把选定姿态人工写入 pullouts。需要让识别结果进入运行时，编辑配置顶层 `auto_zones: true` 并重新准备到新目录，已有运行目录和冻结文件不热更新。
- Monitor 显示进度与误差。Auto 视角在跟随和俯视之间切换。Apply view 可重新接管。RViz 的 diagnostics_view 显示分阶段轨迹、静态净距框、轮速、舵角、当前阶段误差、RTF、导航缩放和振荡标记。scan mm 为三层射线在四面条带内的投影估计，-- 代表没有有效回波。min 是截至当前的扫掠净距下界。最终机台距离看 arrival.json。前视 RGB 需显式配置 native_sensors.rgb，见 GUIDE 的视角和图像说明。

## 现场三维尺寸预筛

1. 用可编辑 site-scan.json 加载现场输入，展开 Scan ranges，选择车型及长宽高的最小、最大、步长，单位整数 mm。点 Save scan ranges。首次只选一型、一个点和两档高度。
2. 清除临时预览，在原始 warehouse.json 同目录填入新的项目路径，例如 /work/mrp/input/height01.json，点 Capture 3D。它从打开的米制 Z 向上静态 USD 提取启用碰撞体的世界轴对齐包围盒，在旁边生成 height01.height.json、height01.course.json 和 height01.json。检查已审核的地面、障碍分组、静态性和依赖。大场景遍历和哈希可能暂时占用 Kit 主线程。几何存在实例、刚体、未加载载荷或审查区临时修改时请先处理。保存场景后须重采。
3. 选新的筛选目录，Screen map。按载荷和车体的垂直包络筛选相交碰撞体，按配准角投影到独立栅格，计算起终点、通道瓶颈、切入、旋转及退出。只有审核过的地面会被排除，近地障碍保留。原图占用不会清除，/map 保持原样。大包围盒可能填平凹槽，建议现场按杆和高度拆分碰撞体。保守粗筛可能误拒绝，不能保证实际路径可达。未采集高度文件时仅做二维筛选。
4. Report 打开 recommendation.html，另有可打印的 recommendation.md、逐趟 results.csv、轨迹 results.html 和 selection.json。先看各工位失败分布、最高候选和整场组合。没有运行证据时实测优选为空。最高候选仅代表已扫组合，不能把独立最大长宽高拼成新车。固定高度时可按 SITE_SEARCH 细筛，Use finalists from screen 后另选新目录 Prepare batch。
5. 预停备选在准备时生成并冻结。导航阶段连续两次扫描发现地图空闲区的异常回波时，撤销原目标、停稳、复扫，再从已经检查过的方案重发目标。全向车型可以选斜向进退。停靠后仅可在原预停位换用已验证的反向转弯。进退中遇阻先减速等待，无法清除则超时。实际每步车体扫掠与精停制动检查始终有效，已锁停的车不会自行脱困。扫描有遮挡及高度盲区，不支持随意移动正式静态机台。
6. 低 RTF 在场景配置设 low_rtf 为 true，默认启用 adaptive_control。按实测 RTF 调整 Nav2 速度比例，1.5 仿真秒内累计三次方向反转会额外降速并延长确认时间。STOP 直接传递，保留实际制动约束。相同时间戳的冲突命令被拒绝。观察 results.csv 的 min_nav_scale、oscillating_samples、reversal_brakes 与每米换向次数。可设 adaptive_control 为 false 复测基线。5% RTF 下先关闭原生采集，若仍断流需检查机器负载与物理步长，切勿取消看门狗。

## 目标机验收

先验证文件选择器、面板停靠、视口恢复和数值输入。比较高度快照与现场已知低梁和地面，确认重存 USD 后旧快照被拒绝。两点试跑中验证点间暂停、继续、故障隔离和新目录恢复，核对 RViz 轮组和 RGB 时间戳。再验证九点、动态换点和低 RTF，逐项留存每趟原始 GT、机台间距与制动证据。仅在车辆实际满足停稳、位置误差 ≤3 mm、最短偏航误差 ≤3°、零碰撞以及任务规定的退出要求时判定通过。
