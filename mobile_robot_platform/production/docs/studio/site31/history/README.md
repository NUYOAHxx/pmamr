# fab_map_true 历史到位判据复核

基线 `afa6b0022de1f42e85b3cd9a1bb59c0f542e539c`，2026-12-29。只读核对 site29、site30 的历史二维真值仿真。未运行 ROS，未调整地图、坐标、预设或验收条件，未覆盖旧结论。

**首轮矩阵 392 项中，动作成功 226 项，导航验收通过 215 项，平台最终通过 263 项。** 差额来自 11 项动作返回成功后导航超差，以及 48 项确认取消 FollowPath、由平台接管后通过。按记录逐层核对，两期共有 24 项动作成功但导航验收失败，其中 10 项末帧为 4.x°。另有 12 项使用 0.005 mm 检查器，最终中心误差大于 0.005 mm 却通过。两组均可从对应的参考点、比较时刻与读回参数解释。

**车队另有停稳证据缺口。** 按共同时间严格要求 ≥0.5 s，site29 原判通过的 41 个实际到站中 21 个不足，site30 的 edge 有 4 个不足。另存的早期巡回 JSON 有 8 个不足。后续 joint 的 27 个实到站均满足。旧记录保留原判，不能用后测覆盖早期缺口。

## 查表

| 文件 | 记录与用途 |
|---|---|
| [inputs.csv](inputs.csv) | 20 张原表、3,317 条数据，逐表给出原文件 SHA-256 和行数。路径为 `docs/studio/site{site}/{table}.csv` |
| [rows29.csv](rows29.csv) · [rows30.csv](rows30.csv) | 1,075 + 556 条主记录。含原始站次、补测、失败、未执行、驻车、通道及事件，1,256 条有 JSON 轨迹成员和配置读回 |
| [refs29.csv](refs29.csv) · [refs30.csv](refs30.csv) | 953 + 733 条其他原表记录。按原行追踪几何、压力、绕行、失败、巡回汇总、正式侧投影。与主记录合计恰好覆盖 3,317 行，每行一次 |
| [criteria.csv](criteria.csv) | 11 种检查器和平台导航窗口。按实际读回与预留量组合编号，同号共享判据 |
| [actions.csv](actions.csv) | 756 个原生动作成功记录。对照控制路径终点、原导航目标、返回帧和停稳帧，保留角度正负号 |
| [focus.csv](focus.csv) | 156 条重点复查记录，含导航拒绝、5 μm 对照、返回快照差异、停稳不足、心跳、日志、接管及精停后的失败。标签可重叠 |
| [rates.csv](rates.csv) | 按原表、批次组和单车组合分开统计。筛选 `split=全部` 或 `原48批`，不可把分组与总计相加 |
| [patrol.csv](patrol.csv) | 独立补查 [fleet/metrics.json](../../site30/fleet/metrics.json) 的 21 个早期车次。只在该表中，row 为各批 visits 数组从 1 开始的序号，不加进 3,317 行 |

用 `site + table + row` 回查 CSV。**row 含表头，首条数据为 2**，无表头的数据序号为 row−1。line 给原文件实际行号或范围。矩阵的五段日志含换行，如 row=92 对应物理行 100。文件名中的 29、30 指定 site。单元格空白表示该阶段未发生、缺证或不适用，不能按零误差解释。原始值计算后才格式化为最多 12 位有效数字。

- `group/batch/leg/robot/station` 确定条件、批次、段、车和站。单车 `model/planner/controller` 来自任务，`plugin` 为运行读回的规划器与 FollowPath 类名。用类名区分 Smac 2D 与 Hybrid。车队按成员实际配置，不能读车队顶层模板替代。五条纯日志和未执行站无实际读回，留空。
- `role` 区分到站任务、驻车、未执行、未放行、仅退让和事件。「到站」标识目标任务，是否成功看 `outcome`。单车为原站判定，车队为当段判定。事件行的 outcome 保存事件原因。派发、模拟回执、清场、拒绝及取消不重复计站。
- `raw` 相对 site29 的 `/tmp/mrp-site29/` 或 site30 的 `/tmp/mrp-stage30/`。单车同名 `.result` 给退出码和原判，routes 要带 series 目录。车队按 robot 选 `fleet.json.members`，核对相邻 `project.json`。dispatch 原表的摘要指向 `events.jsonl`，再从 verified 事件取 `trace_sha256` 验证成员轨迹。派生表 `sha` 显示所指文件摘要前 16 位，`key` 为项目键前 12 位。程序核验完整摘要。共享一份轨迹的多车各占一行。
- `link` 指原任务或关联表。矩阵补测按项目键、车型、规划器、控制器、站和原目标配对。巡回另核对批名和旧结果。投影表中的 link 可指两批原始目录内的明细文件。不同时间的同名批次不合并。
- `marks` 标记需要解释的差异，`yaw4=1` 选出导航末帧绝对航向在 [4°,5°) 的任务。`精停超5μm` 只作数值对照。若确实用了 5 μm 检查器，单独标为 `5μm检查器与精停`。不能据此重判失败。

## 从控制路径到原工位

下面行号引用 **afa6b00**，共享工作树后续修改可能移动行号。[复算程序](../../../../studio/criteria_history.py) 的 `bands`、`action_check`、`navigation_hold`、`final_check`、`joint_hold` 分别核查各层。

1. **检查器。** 这批有读回的成员均为 `nav2_controller::StoppedGoalChecker`，`stateful=false`。用 `navigation_readback.observed.controller_server.goal_checker.*` 逐项对照 `checker`。它检查 base_link 到 FollowPath 控制路径末端的距离和航向，同时检查平移与转动速度。读回值见 `check_mm/check_deg`、`criteria.csv` 的 `check_rad/speed_mps/angular_rps`。配置生成见 [vehicle_core/nav_config.py](../../../../vehicle_core/nav_config.py) 1024–1041、1122–1136、1216–1217。进展半径、全局规划容差、控制器自己的参数各有用途，不代替检查器。
2. **动作返回。** `action=1` 对应 `nav2_action_succeeded=true` 且有 `at_success`，`0` 为轨迹显式否定。异常中止时轨迹可没有这个键，派生表保留空值，计数只取 1。旧单车表对缺键使用 bool，显示为 False。动作成功只表示 FollowPath 的返回状态。用 `elapsed_s` 之前最后一帧核对返回位姿。日志没有检查器内部决定成功的精确采样帧，不能从返回帧逆推出其全部内部状态。见 [tools/nav2_planar.py](../../../../tools/nav2_planar.py) 880、1047–1073、1174–1214。
3. **平台导航复核。** `goal` 是导航目标基座位姿。有切入段时它对应入口，`destination` 始终为原工位中心。平台用**动作返回和停稳两个时刻**的基座位姿分别对 goal 检查。存在路径预留时，检查器使用扣掉预留的窗口，平台相对原导航目标仍用申请值 `nav_mm/nav_deg`。NMPC 还检查导航目标中心，本批双舵轮的中心与基座重合。`nav=1` 取自 navigation_passed。详见 [tools/planar_project.py](../../../../tools/planar_project.py) 115–137、[tools/planar_matrix.py](../../../../tools/planar_matrix.py) 264–290、294–344、347–372。导航连续零速跨度另列 `nav_hold_s`。
4. **主动接管。** 有效接管需冻结任务适用，末段、进展、指令和制动安全检查通过，且取消对应动作得到确认。复算核对 `near_handoff.passed`、状态 5、错误码 0、同一目标 ID、确认取消、请求及停稳距离。`capture_mm` 是候选距离，200 mm 是上限，既非停靠容差也非通过条件。`handoff=1` 时 action、nav 均为 0，仍须独立精停。候选失败的行保留试算距离。见 [tools/planar_handoff.py](../../../../tools/planar_handoff.py) 15–24、63–97、168–241 和 [vehicle_core/course.py](../../../../vehicle_core/course.py) 25。
5. **最终精停。** 差速车的中心在基座后 0.120 m，另三种车型中心与基座重合。对位姿 (x,y,θ)，中心为 (x+d cosθ,y+d sinθ)，差速 d=−0.120 m。位置误差取中心与原目标的欧氏距离乘 1000，航向先按 atan2(sinΔ,cosΔ) 归一化再转度。精停起点必须接上导航末帧，按 `precision.final_base` 复算，要求中心 ≤0.01 mm、绝对航向 ≤0.01°、连续静止 ≥0.5 s。60 Hz 的 30 个完整间隔含两端共 31 帧，逐帧核对位姿、速度和序号。`final_ok` 仅表示本地精停合格，`corrected` 标记是否实际移动纠偏。见 [vehicle_core/model.py](../../../../vehicle_core/model.py) 52、186、244–248、342–347，[vehicle_core/nav_config.py](../../../../vehicle_core/nav_config.py) 16–17、463–490，[tools/planar_field.py](../../../../tools/planar_field.py) 147–180、246–318 和 [studio/planar_evidence.py](../../../../studio/planar_evidence.py) 123–163。
6. **任务段。** 读回、心跳、精停和适用的后续规划、退站、全队与释放条件还可能阻断通过。`stage` 保留原失败阶段，`outcome` 保留原判。`metric=导航末帧` 的 center_mm/yaw_deg 是失败时对原工位的偏差，可能尚在途中。`精停末帧` 才是完成精停后的中心误差。多车无精停时不填停车误差。详见 [studio/site_matrix.py](../../../../studio/site_matrix.py) 82–137、166–211。

### 判据索引

| 编号 | 读回位置 mm / 航向 rad | 平台导航位置 mm / 航向 ° | 对应记录 |
|---|---|---|---|
| C01、C02 | 0.005 / 0.00004 或 0.00001 | 0.005 / 0.002292 或 0.000573 | Graceful 两种窄窗口 |
| C03 | 0.01 / π÷18000 | 0.01 / 0.01 | Graceful 另一配置 |
| C04、C05 | 50 / 0.08 | 50 / 4.583662 | 停速阈值分别为 0.01 m/s、0.02 rad/s 和 0.03 m/s、0.05 rad/s |
| C06、C09 | 30 或 14 / 0.08 | 50 / 4.583662 | RPP 预留 20 mm，DWB 预留 36 mm |
| C07 | 50 / 0.05 | 50 / 4.583662 | MPPI 航向预留 0.03 rad |
| C08 | 3 / π÷60 | 3 / 3 | 双舵轮 NMPC |
| C10、C11 | 100 / 0.15 或 80 / 0.12 | 100 / 8.594367 或 80 / 6.875494 | 多车到位窗口，另查共同时间 |

`actions.csv` 中 control 为返回基座相对 `control_endpoint`，path 为该路径末端相对 goal，return 为返回基座相对 goal，end 为导航最后基座相对 goal。角度有符号，位置为距离，两段距离不能直接相加。`nav_center_mm` 为末帧中心相对导航目标中心。`checker_delta` 在返回快照上对照检查器，`return_delta/stop_delta` 分别对照平台两个时刻。D 表示位置、Y 航向、V 平移速度、W 角速度超出，空白表示未发现该项差异。

## 4.x° 为何有过有拒

主表中 `yaw4=1` 共 285 行，256 行动作成功后通过，19 行接管后通过，10 行导航拒绝。下表列出全部 10 条拒绝。角度取绝对值，位置为基座对导航目标。括号内为不同于逻辑行号的物理行号。对照 [重点行](focus.csv) 和 [动作表](actions.csv) 可看到对应的有符号原数。

| 原表行 | 批次、车型、规划器、控制器、站 | 编号 | 末位置 mm | 末航向 ° | 实际越界 |
|---|---|---|---:|---:|---|
| 29 matrix 92（100） | matrix 差速 Smac 2D + DWB A3 | C05 | 60.992487 | 4.470323 | 两帧均位置超 50 mm |
| 29 matrix 115（123） | matrix 差速 Lattice + RPP A2 | C05 | 45.124414 | 4.954393 | 两帧航向 |
| 29 matrix 120（128） | matrix 差速 Lattice + RPP C2 | C05 | 46.193956 | 4.971562 | 两帧航向 |
| 29 matrix 171（205） | matrix 麦轮 NavFn + MPPI A2 | C05 | 14.367018 | 4.621389 | 仅停稳时航向 |
| 29 matrix 264（332） | matrix 正交全向 Lattice + MPPI C2 | C07 | 15.275926 | 4.754367 | 两帧航向 |
| 29 matrix 392（486） | matrix 双舵轮 Lattice + NMPC C2 | C08 | 0.825442 | 4.299251 | 两帧航向超 3° |
| 29 retries 15 | retry1 双舵轮 Lattice + NMPC A2 | C08 | 1.101168 | 4.298064 | 两帧航向超 3° |
| 30 routes 159 | rest30/mecanum-fwd3 麦轮 NavFn + MPPI C1 | C05 | 9.401475 | 4.681969 | 两帧航向 |
| 30 routes 371 | rest30/mecanum-lattice-mppiback-1 麦轮 Lattice + MPPI C2 | C07 | 31.296359 | 4.937330 | 两帧航向 |
| 30 heartbeat 16 | heartbeat31 双舵轮 Lattice + NMPC A2 | C08 | 1.526520 | 4.309645 | 两帧航向超 3° |

- **位置超差的例子。** `/tmp/mrp-site29/matrix/differential-smac2d-dwb-A3.json` 在动作返回时距控制路径末端 44.245624 mm，末端距原导航目标约 20 mm。返回和停稳时基座距原目标均为 60.992487 mm，转换成车身中心后为 65.547782 mm。4.470323° 仍在 0.08 rad 内。对照 matrix 173，同一 C05 的麦轮 NavFn + MPPI B1 导航停稳 10.285428 mm、4.399989°，随后精停至 0.009596 mm、0.009734°。
- **时刻不同。** matrix 171 的返回航向 4.554447° 尚在窗内，停稳后 4.621389°。routes 159 的 `/tmp/mrp-stage30/rest30/mecanum-fwd3/mecanum-navfn-mppi-C1.json` 则在返回时已为 4.617819°，停稳后 0.081715781 rad。其入口离原工位 80 mm，基座对入口 9.401475 mm，车身中心对原工位 74.394265 mm。对应 failures 15 还给出途中最近 5.677 mm，三个距离都不能充作精停成绩。
- **路径末端朝向不同。** routes 371 的控制末端相对 goal 偏 −6.565046°，返回时相对控制末端 +1.723419°，合成 −4.841627°，停稳后 −4.937330°。检查器 0.05 rad，平台相对 goal 仍为 0.08 rad。原工位偏差 86.289906 mm。matrix 392 与 retries 15、heartbeat 16 则用了 3°，三条都不能套 4.583662°。后两次来自同一 matrix 387 心跳失败任务，属于不同批次。
- **接管的对照。** matrix 178 麦轮 Lattice + MPPI A1 在 11.259724 mm 处申请接管，导航末帧航向绝对值 4.932497°，action=0、nav=0。平台确认取消后完成精停，原目标 0.009636 mm、0.009586°。matrix 31 在 32.856061 mm 附近试算无法安全收敛，matrix 28 未持续停稳，均失败。
- **检查器快照的局限。** 756 个动作返回里，751 个返回快照在检查器位置、航向及停速范围内。另有 routes 159 的 Y，及 tours 166、342 和 routes 22、389 的 W，角速度绝对值分别约 0.054623、0.067037、0.074555、0.053610 rad/s，读回为 0.05 rad/s。后四者原导航和任务均通过。751/756 只衡量事后快照吻合，无法给出检查器内部成功率。
- **完整导航拒绝索引。** matrix 4、92、115、120、171、184、203、208、264、288、392，retries 15、28、38、41，tours 419、467、475，routes 159、323、362、371，heartbeat 14、16。24 条中 21 条两帧航向越界，1 条两帧位置越界，1 条仅返回航向越界，1 条仅停稳航向越界。均未开始精停。

## 0.005 mm 该和哪个数比

0.000005 m = 0.005 mm = 5 μm，0.00001 m = 0.01 mm = 10 μm。Graceful 预设里的 `progress_radius_m=.005` 则是 **5 mm**，比 0.005 mm 大一千倍，用于进展判断。不能把这个半径用作停车精度。地图 25 mm/格同样不代表真值仿真坐标的数值步长。

实际读回 C01、C02 的 142 条均为 Graceful，原判通过 108 条。其中 103 条动作成功，5 条通过接管。其余 34 条包括跟踪或心跳中止 31 条、导航拒绝 1 条、退站前规划失败 2 条。另有 55 条 Graceful 用 C03，不能按控制器名称给整列套 5 μm。

**以下 12 条的检查器为 5 μm，原判通过且最终中心大于 5 μm。** 每行从左到右给出导航末帧基座对 goal 的距离、精停末帧中心对 destination 的距离，单位均为 mm。完整精度见 `marks` 含「5μm检查器与精停」的行。

| 原表行 | 批次、车型、插件、站 | 导航基座 mm | 最终中心 mm | 纠偏 |
|---|---|---:|---:|---|
| 29 matrix 2 | 差速 Hybrid + Graceful A1 | 0.002195 | 0.005314 | 否 |
| 29 matrix 5 | 差速 Hybrid + Graceful B1 | 0.003331 | 0.005652 | 否 |
| 29 matrix 6 | 差速 Hybrid + Graceful B3 | 0.002716 | 0.006042 | 否 |
| 29 matrix 7 | 差速 Hybrid + Graceful C1 | 0.002516 | 0.005989 | 否 |
| 29 matrix 9 | 差速 Hybrid + Graceful C3 | 0.002767 | 0.006030 | 否 |
| 29 retries 6 | retry1 差速 Hybrid + Graceful A2 | 0.003029 | 0.005955 | 否 |
| 30 heartbeat 31 | heartbeat31 差速 Hybrid + Graceful A2 | 0.003057 | 0.006006 | 否 |
| 29 tours 444 | mecanum-graceback-1 麦轮 NavFn + Graceful C1 | 0.004132 | 0.005932 | 是 |
| 29 tours 445 | 同批 B3 | 0.004342 | 0.005835 | 是 |
| 29 tours 500 | mecanum-detour-grace-rev 麦轮 NavFn + Graceful C1 | 0.004179 | 0.005940 | 是 |
| 30 routes 348 | rest30/mecanum-graceback-1 麦轮 NavFn + Graceful C1 | 0.004030 | 0.005871 | 是 |
| 30 routes 349 | 同批 B3 | 0.004363 | 0.005848 | 是 |

- **差速车的参考点。** `/tmp/mrp-site29/matrix/differential-smac-graceful-A1.json` 返回时基座对控制末端 0.002546 mm，对 goal 0.002195 mm。停稳后航向 −0.002070415°，120 mm 偏置使中心相对基座多出约 0.004336 mm 的旋转位移。按向量变换后中心误差 0.005313652 mm，已在最终 0.01 mm 内，精停阶段只确认静止。不能把两个距离标量直接相加。
- **相同插件的拒绝。** matrix 4 对应 `matrix/differential-smac-graceful-A3.json`。返回时对控制末端 0.002289994°，转到原 goal 为 0.002292499°，即 0.00004001165 rad，超过 0.00004 rad。停稳后降到 0.002198764°，基座 0.002607829 mm，中心 0.005880775 mm。触发拒绝的是返回瞬间对原目标的航向，中心值来自导航末帧，未做精停。只显示三位小数会掩盖差异。
- **麦轮的入口与切入。** routes 348 对应 `/tmp/mrp-stage30/rest30/mecanum-graceback-1/mecanum-navfn-graceful-C1.json`。导航基座对入口 0.004030408 mm，此时离原中心仍有 80.002178 mm。切入后在目标坐标系的纵向偏差 −0.004887550 mm，横向 +0.003252802 mm，平方和开根得到 0.005871019 mm，航向 0.000098974°。这是原 48 批通过站的最大中心误差。[vehicle_core/slot.py](../../../../vehicle_core/slot.py) 204–220 的直线插入停止带取 `FINE_XY_M/2`，用于纵向余量，最终仍按二维中心范数验收。
- **大数和小数均可能是途中数据。** 142 条中有 24 条末帧基座距离大于 0.005 mm，14 条跟踪中止，10 条心跳中止。matrix 3 因心跳超限中止，基座距目标 5425.338 mm，中心 5527.796 mm。反过来，matrix 138 麦轮 NavFn + Graceful A1 的末帧仅 0.000115 mm，航向仍差 36.555°，FollowPath 105。均无精停成绩。
- **不宜套用的统一分界。** 以全部主表原判通过且非驻车的 971 个站次为样本，645 个最终中心大于 0.005 mm。分表为 matrix 132、retries 17、near 20、tours 177、fleet 20、routes 253、heartbeat 22、dispatch 0、自动通道 4。仅上表 12 条使用了 5 μm 检查器，645 是对照计数，未改写任何通过率。

## 统计分母和原判

动作、导航、严格导航、接管、精停和通过均为计数。表中百分比按该行分母计算，明细 [rates.csv](rates.csv) 另给它们各自的比例。单车分母为实际尝试，含失败和缺轨迹，不含前序失败后的未执行。车队分母为原表可观察的非驻车目标记录，包含全段失败、暂停退让。自动通道以全部 16 个目标成员计，另分放行数。各批的目的不同，不能合并推算未来成功概率。

| 组别 | 分母 | 动作 | 导航 | 严格导航 | 接管 | 精停 | 原判通过 | 原判率 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 29 matrix 首轮 | 392 | 226 | 215 | 71 | 48 | 263 | 263 | 67.092% |
| 29 retries | 49 | 34 | 30 | 11 | 9 | 39 | 39 | 79.592% |
| 29 near 各批合计 | 54 | 32 | 32 | 0 | 5 | 37 | 37 | 68.519% |
| 29 tours 原位 | 168 | 92 | 89 | 11 | 34 | 123 | 123 | 73.214% |
| 29 tours 全部 | 264 | 163 | 160 | 14 | 50 | 210 | 210 | 79.545% |
| 29 fleet | 51 | 18 | 18 | 0 | 24 | 42 | 41 | 80.392% |
| 30 routes 原 48 批 | 285 | 215 | 211 | 11 | 52 | 263 | 261 | 91.579% |
| 30 routes 含 4 批另测 | 317 | 243 | 239 | 11 | 56 | 295 | 293 | 92.429% |
| 30 heartbeat | 47 | 32 | 30 | 10 | 10 | 40 | 40 | 85.106% |
| 30 fleet/dispatch 已核验目标 | 42 | 2 | 2 | 0 | 40 | 42 | 42 | 100% |
| 30 traffic/nav2 | 16 | 6 | 6 | 0 | 3 | 8 | 6 | 37.500% |

- **原生的含义。** `action` 统计动作接口成功，含自有 `mrp_terminal::NmpcController`。按 [tools/planar_matrix.py](../../../../tools/planar_matrix.py) 179–232、[vehicle_core/nav_config.py](../../../../vehicle_core/nav_config.py) 477–490，`action_official` 只取 DWB、MPPI、RPP、Graceful，首轮 210/392。动作接口成功率为 226/392=57.653%，导航验收率 215/392=54.847%。`strict_nav` 取运行证据 strict_navigation_passed，要求官方控制器、无接管且导航阶段的目标中心已达严格精度等，首轮 71/392=18.112%。有入口时此目标是入口。更严格的 `native_target_passed` 还排除追加精停、入口、干预等，本批无一为真。不能把 263/392 写成原生直接精停率。
- **补测不回填。** retries 为 retry1 36/45、retry2 3/4，合计覆盖首轮 47 条心跳及 2 条缺轨迹。保留其余 343 项再取补测，得到 302/392=77.041% 的跨批覆盖。heartbeat 单独对原 47 条复测，heartbeat30 为 12/12，heartbeat31 为 28/35，另有跟踪 4、导航拒绝 2、接管试算 1。两批复测有重叠，不能把 39 和 40 一并加给首轮。
- **贴近。** 极限首轮 25/32，near 32 正交全向 NavFn + MPPI C2 心跳 313.339 ms，near 34 补测 69.956 ms 后通过。其余分组为偏移筛选 5/8、换 DWB 1/5、换 Hybrid 0/3、入口一格 3/3、绕行 2/2。目标和条件有变化。
- **巡回。** 29 tours 计划 512 站，通过 210、失败 54、未执行 248，按计划为 41.016%。完整 10/64 批，原位 3/48、绕行 6/8、贴近 0/7、入口一格 1/1。30 routes 的 reset30 和 rest30 合计 48 批、30 个不同冻结键。计划 384 站，通过 261、失败 24、未执行 99，按计划为 67.969%。通过段由 209 个动作成功段和 52 个接管段构成。完整 24/48 批，原通道 7、绕行 17。axis30 和 final30 各 2/2，单列。routes 356、383 麦轮 Hybrid + Graceful A3 精停分别为 0.004899、0.004927 mm，退站前规划报 208，原判均失败。故 263 次精停合格只对应 261 次任务段通过。
- **跟踪与到位分开。** routes 162 差速 Smac 2D + RPP C3 最近基座距离约 46.64 mm，C06 的 30 mm 检查器针对路径末端，50 mm 导航窗针对原 goal。failures 7 的距离量的是后者，不能只凭这一列反推路径末端判定。该次 FollowPath 104，末帧仍差 42.415°，没有动作成功或精停证据。

## 心跳、车队和通道

### 250 ms 心跳

[tools/nav2_planar.py](../../../../tools/nav2_planar.py) 395–415 在超限步进入运动前记录最长间隔并报错。因此最后两帧之差可能小于中断的那一步。主表 `gap_ms` 取本次 JSON 的 longest_step.gap_ms，`previous_ms` 指所关联旧任务，`log_ms` 是只剩日志时的文本值。原 heartbeat.csv 的 failed_heartbeat、gap_ms、previous_gap 描述旧任务，max_gap_ms 和 outcome 描述本次复测。

- 首轮 47/392 超限，44 条有 JSON，均在 follow_path。最大为 matrix 285 正交全向 Lattice + DWB B1 的 4156.381215 ms，heartbeat 4 同任务复测 30.803202 ms。复测 47 条无心跳失败，最大为 heartbeat 26 的 73.431238 ms。不推断主机停顿的唯一原因。
- matrix 148、181、331 只有日志，出现 1319.1、705.9、1062.6 ms，分别对应 heartbeat 46–48。三条缺结构化最长步、读回和位姿，原样留空。matrix 59、179 同样无轨迹，日志有参数查询 `response timeout` 和 `Configuration audit failed`，原归类为缺轨迹。retries 11 通过，28 导航拒绝。
- 另有 tours 23 次和 near 1 次心跳中止。与首轮合计 71 次，不重复统计 heartbeat 表中的旧失败字段。离线 traffic 的 world_ms_max 表示世界单步耗时，不能代替在线心跳。

### 本地停稳与共同时间

车队用 `fleet_precision_samples` 从末帧向前寻找同一位姿、v/w/vy 全零、相邻时间不超过 0.250 s 的连续窗口，取首尾时间差为 joint_s。该列独立于 precision.hold_s。旧版缺 `channel_hold_ticks` 时，[studio/planar_evidence.py](../../../../studio/planar_evidence.py) 694–729 会核对本地积分及帧一致性，条件分支不会强制补齐旧轨迹共同时间。本次按 **实际 ≥0.5 s** 另列不足，未将 0.499… 四舍五入为通过。见 [tools/nav2_planar.py](../../../../tools/nav2_planar.py) 97–108、1248–1265 和 [tools/planar_routes.py](../../../../tools/planar_routes.py) 408–418。

| 来源 | 复算结果与原始行 |
|---|---|
| 29 fleet | 68 行含 17 个驻车。42 个本地精停合格，41 个整段通过。共同时间不足的 22 行为 2、3、8、11、15、17、19、22、23、25、26、32、33、34、37、43、47、51、53、59、63、67。第 8 行 fixed-mppi A1 同伴 C1 失败，整段本就失败。剩余 21 条原判通过，最短为 53 的 0.497622813 s |
| 30 fleet/dispatch | 77 行含 54 个 verified 成员，其中驻车 12、实到 42，另 23 条事件。edge 15 个实到中 16、21、25、27 四行不足。joint 三车 9、四车 12、补料 6 共 27 个均满足，最短 0.500002677 s。两次补料的 blocked 行 18、72 是拒绝后停稳，不是到站。第 34 行为取消事件。42/42 只反映已核验成员 |
| 30 fleet/metrics.json | 另一次早期三车和四车，均为接管。patrol3-01 的 visits 序号 3、5、7 和 patrol4-01 的 2、4、6、11、12 共 8 个不足。最短 0.499911873 s。与 joint 文件夹不同，不能互相补证 |
| 30 traffic/nav2 | 16 个目标中 4 个未放行、3 个仅进入退让流程、9 个获目标放行。成功释放目标 6/9，按全部目标 6/16，整批 2/5。6 个动作成功与 6 个任务通过仅计数相同，后者含 4 个动作成功及 2 个接管 |

自动通道 auto1 第 2、4 行的本地精停均满 0.5 s，共同时间分别为 0.499998432、0.499951840 s，缺约 1.568、48.160 μs，均报 Incomplete channel stop。第 6 行动作成功且导航通过，同伴失败，未完成本地精停。auto2 的第 8、9 行前车在 13.655129552 s 释放，后车在 13.655190469 s 获准，两车均由接管完成。第 11 行退让段 FollowPath 105，其余三车未放行。auto3 的第 14–17 行四车均通过，1、3、4 号各补一帧。退让位清场与目标释放分列为 bay_clear_s、release_s，退让位没有原目标精停成绩。

## 其余历史表和证据边界

- site29 的 geometry 按车型、尺寸、模式、站号、坐标关联 `/tmp/mrp-site29/geom/*maneuvers.csv` 的 2,688 次局部试算。384 行各 7 次，original、closest、robust、studio 依次通过 672、654、672、672 次。只比较成功试算的最大精停误差。geometry.yaw_deg 是目标方向。入口净距、机台距离和退站误差均不能当作导航终点误差。参见 [studio/site_maneuvers.py](../../../../studio/site_maneuvers.py)。
- site29 的 detours 8 行分别关联合格或失败的新草稿及触发绕行的旧失败。site30 的 tours 52 行按 series、batch 链接 routes 八个原行，failures 24 行按摘要复算最近与末帧基座距离，reroutes 25 行按摘要关联扫掠结果。它们都是已有站次的摘要或诊断。site29 的 traffic 14 行核对离线压缩轨迹摘要、最长步和采样车间距，制动压力例不计到站率。
- 两期各有 parity 67 例和 targets 480 行，site30 另有 parity/nav2 85 条参数差异。按 [studio/execution_review.py](../../../../studio/execution_review.py) 区分固定目标、参数和正式许可。正式侧配置差异是离线投影，不能用它覆盖历史节点读回。两期正式可运行均为 0/67，无现场授权、设备标定或硬件精度结论。
- 地图只用 fab_map_true，1502 × 974，0.025 m/格，PGM SHA-256 为 `53a66f522f73d0c9732a784e808e560fd5f1b3644d1c007937b8bba8145fc4c6`。核对两期投影和离线压力摘要的地图标识、原草稿来源、轨迹键和静态 0.100 m，车队另核对车间 0.050 m。单车轨迹不内嵌整幅 PGM。此审计未重跑轨迹或重算全程碰撞，不提供新的安全许可。缺失的五份 JSON 和检查器内部时刻无法从后测补回。

## 只读复核

从 production 目录运行。第一条对照 10 份派生 CSV 逐字节复核，第二条包含相同的内存重建及边界测试。原始目录清理后只能核对仓库内的索引与摘要，完整重建测试会标记跳过。生成器缺原始文件会报错，不回退到旧百分比。

```sh
export PYTHONPATH="$PWD" TMPDIR=/tmp/mrp-stage31/history
"$HOME/.mrp/studio-venv/bin/python" -B -m studio.criteria_history
"$HOME/.mrp/studio-venv/bin/python" -B -m unittest -v studio.tests.test_criteria_history
```

[测试源码](../../../../studio/tests/test_criteria_history.py) 的 13 项测试涵盖跨行日志、表行覆盖、读回篡改、参考点变换、角度回绕、返回与停稳分离、5 μm 对照、精停静止帧、心跳复测配对、全队时钟和退站失败。完整原始证据在本机时，最后一项重建比较无需写文件。仅显式传入 `--write` 才重建本目录的派生 CSV。
