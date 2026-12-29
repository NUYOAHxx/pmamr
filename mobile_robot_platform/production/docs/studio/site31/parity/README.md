# fab_map_true 正式准备与二维预演核对

**67 项均未获运行授权或正式签收。** 其中 63 项在两侧保留了原目标和站序，另 4 项在同一受限位姿因净距不足被拒绝。57 份冻结草稿全部保留原始摘要、任务键和 456 次访问。它们都要求正式自由点当前无法执行的追加精停，其中 8 份巡回还要求切入与退站。没有用参数一致代替动作一致。

本轮只核对现场地图、编译输入、正式预检及离线验收函数。未启动 ROS、Isaac、服务或真实车辆，未读取用户项目，未核验 USD 配准、机台面、运行轨迹或节点实测读回。预检测试在隔离临时目录中替代了依赖 USD 的 RUN 验证，精停边界和读回使用合成样本。现场通过率无法据此推算。

## 证据与前后差异

以 `afa6b0022de1f42e85b3cd9a1bb59c0f542e539c` 为基线。收尾时共享 HEAD 为 `ea6d845`，两者之间本分工的三个源码文件和测试文件没有提交差异。基线 [四份报告](../../site30/parity/) 已在独立目录逐字节复现。新报告使用相同顺序的 10 个内置案例、49 份矩阵草稿和 8 份正反向巡回。校验器逐项核实 SHA-256 和 [锁定工位](../../site29/positions.json)，没有搜索或替换工位。

|检查项|基线|本次|
|---|---:|---:|
|目标与顺序双侧核对|63/67|63/67|
|全量目标记录与净距拒绝|480 行，4 项拒绝|完整文件相同|
|冻结草稿可读的二维 YAML 摘要|41/57|57/57|
|冻结草稿可双侧比较、参数一致|41、38|41、38|
|巡回切入和退站次数，二维 / 正式|64 / 0、56 / 0|不变，阻止漏动作|
|Nav2 差异原值|85 条|完整文件相同|
|专项反例在对应检查点被识别|0/34|34/34|
|正式侧 250 ms 同口径心跳证明|缺失|仍缺失，明确列为签收阻断|
|可运行、正式签收|0、0|0、0|

- [summary.json](summary.json) 记录地图、工位摘要、验收阈值及阻断原因。[parity.csv](parity.csv) 逐项列出 67 个案例、输入摘要和两侧 YAML 摘要。相对基线只新增心跳标记和 16 份 Graceful 的二维摘要。空白字段表示未比较。
- [targets.csv](targets.csv) 列出坐标、航向、可用净距、切入、退站和精停。[nav2.csv](nav2.csv) 保留 DWB 12 条、NMPC 9 条、车队扫描 64 条原值。四个受限案例中三个底盘最多可外扩约 1.465 mm，双舵轮未外扩即冲突。
- [contracts.csv](contracts.csv) 将任务到位条件、基座检查器、末段范围、全局和局部外扩按车分列。63 项中双车占两行，共 64 行，39 行参数一致、9 行有差异、16 行正式控制器不可用。Graceful 行的正式终点限值来自通用验收标准，正式 YAML、外扩和检查器均留空。普通单点的 `planar_final_*` 是二维任务比较条件，平台统一验收另见下节。
- [before-after.csv](before-after.csv) 记录 7 个测试方法、34 个故障注入子例。相同测试分别加载基线或本次的三个模块，其余依赖使用共享工作区。漏检指对应检查点没有报错或没有标注该异常。基线离线报告本就阻止授权，不能把漏检数解读为真实误放行次数。
- [tests.csv](tests.csv) 记录 35 项专项测试及收尾增量联检 1 项，全部通过。未重新执行导航实验。

## 阈值与无法安全合并的行为

|项目|核验结果和处理|
|---|---|
|静态净距|两侧下限均为 0.100 m。单车、禁行区和车队二维编译拒绝 0.099999 m，0.100 和 0.110 m 在两侧全局、局部代价地图按原值保留。正式冻结与挂载、启动预检独立校验生成的外扩。|
|终点与停稳|二维精停和正式验收均要求车身中心 ≤0.01 mm、最短航向误差 ≤0.01°、停稳 ≥0.5 s。调用两侧验收函数，0.00999 mm、0.00999° 和 0.5 s 通过，0.01001 mm、−0.01001° 或 0.49999 s 均被拒绝。正式直接到达还复核导航停止帧，后续修正不能覆盖先前误差。|
|普通点与平台判定|普通点保留 3 mm、3° 任务比较。当前 `studio/planar_evidence.py:167 project_verdict` 单独判定 `platform_passed`。增量联检中，2.99 mm、2.99° 可通过任务比较，却不能通过平台判定。缺少独立验收标记、读回、净距证明或心跳超限也不会产生平台通过。平台结果不能授予正式签收。|
|心跳|二维 `studio/planar_evidence.py:74 navigation_stop` 与平台判定接受 250 ms，拒绝 250.001 ms。正式 `vehicle_core/protocol.py:110 Ownership.check_clock` 对仿真时间跳步的上限为 50 ms，墙钟反馈超时为 750 ms。固定仿真步长 50 ms 时，墙钟间隔 250.001 ms 仍未触发反馈超时。正式侧没有等价的 250 ms 墙钟证据，保留 `heartbeat` 签收阻断，不改通信协议或时限。|
|Graceful|16 份草稿。二维 `tools/nav2_planar.py:146 sample_final_segment` 沿实际折线在距末端 1.2 倍检查半径处按需插点，保留原终点。正式 `configs/nav2/replan.xml` 直接把规划输出交给 FollowPath，缺少每次重规划后的插点步骤。保留 `controller`，未假造正式参数或换用其他控制器。|
|NMPC|双舵轮 NavFn、Lattice、Smac 共 3 份。二维的 3 mm、3° 是追加精停前的交接条件。正式直接到达保持 0.01 mm、0.01°，默认末段范围 0.00001 m。正式侧独立检查插件、末段范围及请求的检查器预算，禁止把二维交接默认值写回正式严格请求。保留 `post_nav_motion`。|
|切入与退站|二维巡回 8 × 8 次切入、8 × 7 次退站。正式 `vehicle_core/routes.py:compile_visits` 按中心编译，缺少同一套逐站动作。独立切入案例两侧接管位相同，二维末站停留，正式仍退出。保留 `route_entry` 和 `entry_exit`。独立正式选型矩阵只有明确要求进退且冻结方案完备才可继续预检。|
|车队扫描|二维使用每车合并 scan。正式 `ros2_ws/src/mrp_bringup/mrp_bringup/bridge.py:694 _publish_scan` 分开发送场景 scene_scan 与车辆 planning_scan。保留每车 32 个差异，检查命名空间、两个代价地图、标记与清除开关。合并层会损失独立避障信息，保留 `fleet_scans` 签收阻断。|

`formal_run_blockers` 只列正式运行无法执行的项目要求。`blocked` 还包含运行环境、授权、心跳等缺证项。预检不会把二维与正式的差异一概当作独立正式试验的禁令。任何空列表都不代表允许启动。

## 代码和测试定位

- [vehicle_core/course.py](../../../../vehicle_core/course.py) 第 480 行在二维足迹检查前校验现场净距，禁行图按原图识别。第 617、634、642、666 行分别是 `direct_arrival`、`formal_navigation`、`check_site_costmaps`、`formal_parameters`。未修改 `nav_config.py`、验收标准或历史回放。
- [studio/preflight.py](../../../../studio/preflight.py) 第 94、131、152、186、244、266 行核对外层快照、任务依赖、车队成员与分配、项目意图、冻结方案、挂载和启动。对异步固定点多站、优先级漂移、缺少成员、后续站新增进退或依赖跳站明确拒绝。
- [studio/execution_review.py](../../../../studio/execution_review.py) 第 116 行按正式固定任务分配和排程投影，第 209 行独立核对二维生成参数，第 274 行从草稿重核精停、巡回、切入位与退站意图，第 347、624 行审查及导出。摘要重算不能掩盖选项消失。
- [studio/tests/test_execution_review.py](../../../../studio/tests/test_execution_review.py) 第 104、118、135、205 行覆盖净距、重算摘要、扫描和 Graceful。第 495、516、569 行分别检查心跳、最新平台判定、两侧精停验收。第 686、704、724、758、783、816 行覆盖 NMPC、代价地图、车队、巡回及独立选型矩阵。正式原始采样验收位于 `evaluation/verify.py:377 verify_stop`，动作执行位于 `ros2_ws/src/mrp_bringup/mrp_bringup/trial.py:245 navigate` 和 `:370 precise_stop`。

## 复核方式

在 production 目录运行以下只读检查即可核对交付表、当前阈值和阻断。检查脚本不会启动 ROS。

```sh
export PYTHONPATH="$PWD" TMPDIR=/tmp/mrp-stage31/parity
mkdir -p "$TMPDIR"
"$HOME/.mrp/studio-venv/bin/python" -B docs/studio/site31/parity/check.py
```

如需从源重建，`check.py --regenerate` 按上一轮案例顺序读取 `/tmp/mrp-site29` 下 57 份原始 JSON，先检查摘要，再写入新的临时子目录。可用 `--draft-root` 指定同结构的原始草稿目录。内部 `--require-ready` 必须返回 2，随后对五份输出逐字节比较。该重建已在本轮完成。复核反例用同一解释器运行 `-B docs/studio/site31/parity/probes.py`，只读 Git 中三个基线模块。专项测试入口为 `-B -m unittest -v studio.tests.test_execution_review`。
