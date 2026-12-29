# 现场多车巡回和补料验证

基线 `afa6b00`，仅限 `fab_map_true` 的二维联合仿真。所有路径均相对 `production/`。每段建立一次联合世界，交接上一段实测底盘位姿和舵角。段与段之间全队停稳。没有实车动作、外部签收或正式试验授权。

## 自动通道补料与五车追加试验

[逐车证据](channel.csv) 和 [冻结草稿与每次派发](channel.json) 为追加试验。与下文原批分开统计。地图、目标和验收要求保持不变，未向节点注入速度或成功标志。

|试验及域号|批次结论|派发 / 成功|精停到站|最短停稳 s|最大共同采样间隔 ms|
|---|---|---:|---:|---:|---:|
|首次自动补料 76|失败|5 / 4|4|0.500006|28.576|
|原草稿自动补料复测 77|互锁退让后完成|7 / 6|6|0.500002|61.442|
|五车等长巡回 79|完成|3 / 3|15|0.500008|125.242|

- 自动补料两次草稿摘要相同。首次第 5 段 A 起点附近可转动圆盘半径约 528 mm，小于含外扩的整车旋转半径约 732 mm，258 点的实际路线未获准。该段没有完整共同采样，不计停稳，未派发退让或重试。原日志保留。
- 复测保留同一张图、起终点、100 mm 静态和 50 mm 车间净距。只在有驻车同伴、恰好一辆车行驶、起终航向相同时，允许检验有方向的通行空间。`tools/planar_routes.py` 的 `_parallel_sweep` 沿整条规划路径及连接段平移带净距的完整包络。每步提交前 `_check_turn` 检查完整转动圆盘，空间不足时按偏航弧长加本步位移上界扩大包络。复核会从每帧速度和时间重新计算上界。任一检查失败即中止，无权绕过原有静态制动、相对扫掠和驻车互锁。
- 复测第 5 次派发在运动前被 B 阻挡。系统重建互锁并核对共同停稳，才允许第 6 次派发 B 到备用位。仿真重新确认清场后 A 第 7 次重新规划并到站。该批第 5 次仍单列为互锁拒绝，未计入到站。两批的回执均为模拟。
- 五辆差速车 NavFn / DWB 在主通道不同区段同时行驶，三个连续工位，每段 1.2 m。最大车身中心误差 1.05×10⁻¹⁰ mm 以内，航向 3.11×10⁻¹⁴° 以内，属理想真值下的数值残差。未覆盖五车换位、复杂交叉、行驶中突然封路或实车响应。五车仅限等长自动通道巡回且禁止退让位。点到点车队仍限 2–4 辆，6 辆及以上巡回不支持。
- 实验目录在 `/tmp/mrp-stage31/{channel/auto-supply,channel2/supply-02,five/five-01}`。对后两份完整批次用 `python -B -m studio.fleet_tour --verify 目录` 重算。首次失败只能查看记录和复核已完成的四段。
- [Edge 159 复核](browser.json) 使用隔离组件、实际 API 和五组冻结 ROS 轨迹，覆盖切换自动通道、四车取消重启、双车交叉等待、补料确认、退让和五车分轮结果。1024 与 390 px 无横向溢出，脚本错误 0。原生截图等待超时，未以截图作验收。API 测试只回放文件，未在浏览器额外启动机器人。

## 原三组实跑

原始 ROS 2 / Nav2 记录来自 2026-12-29 的独立域 80。三组共派发 12 次，11 段通过，1 次因互锁在运动前被拒。22 次到站通过平台验收。另有 7 次全段驻车，仅核验驻车。原始记录保留在 `/tmp/mrp-stage31/fleet/{auto4-01,cross-01,supply-01}`。原三组仅重放已有轨迹。新增批次单列于上表。

|实验|派发 / 通过段|到站|最大中心误差 mm|最大航向误差 °|最短实测停稳 s|最大采样间隔 ms|
|---|---:|---:|---:|---:|---:|---:|
|四车三轮自动通道 auto4-01|3 / 3|12|< 0.000001|< 0.000001|0.500012|48.656|
|双车交叉往返 cross-01|2 / 2|4|0.0097211|0.0098092|0.5000098|66.891|
|双车模拟补料 supply-01|7 / 6|6|< 0.000001|< 0.000001|0.500103|25.015|

- 交叉往返的两个方向均由实际路径生成 `robot01:arrived` 依赖。第一轮车 1 在 14.510961 s 释放，车 2 在 14.511029 s 获准。第二轮分别为 17.325578 s 和 17.325692 s。各段时钟独立。
- 补料第 1 至 4 段 B 依次取料、等候、交接和待命。退出交接位后才产生仿真测得的 `clear`。第 5 次 A 的实际规划路径被 B 阻挡，退出码为 1。重建 258 点路径确认互锁，双车停稳 0.500179 s，未跟踪、未发运动指令。第 6 次 B 退到已配置的 spare，重新核验清场。第 7 次 A 重新规划并到站。通过段号为 1、2、3、4、6、7。
- [逐车逐次结果](rounds.csv) 使用原始轨迹重算。每车一行，保留申请、放行、释放时间和冻结输入、原始轨迹的 SHA-256。`platform_passed` 为 true 表示到站通过，为 false 表示本次未通过，驻车留空。静态净距 0.100 m，车间净距 0.050 m，中心误差 ≤ 0.01 mm，航向误差 ≤ 0.01°，连续停稳 ≥ 0.5 s，心跳 ≤ 0.250 s。计算使用未舍入数据。
- [证据及完整尝试记录](evidence.json) 含同步结果、每次启动和退出、原批次与重放批次摘要、回执来源、互锁及浏览器检查。每组实跑前使用 `bash /tmp/mrp-site28/sync.sh`，同步与每次工作进程调用均经 `studio.batch_admission.admission(container)` 默认共享锁。容器为 `nav-jazzy-check-01`，根目录为 `/tmp/mrp-stage31-fleet`。共享检出在实验间有其他模块更新，具体同步数量见记录。

## 功能边界和代码入口

1. `studio/fleet_tour.py` 的 `_visits`、`Tour.leg` 和 `preview` 支持 2–4 辆车同轮行驶。可在巡回面板开启自动通道，或对示例使用 `--auto-channel`。预检给出起终点冲突、等待环及退让候选，每轮按实测状态重算 `channel_reservations`。实际放行和独立重放由 `tools/planar_routes.py` 的 `RouteCoordinator`、`verify_routes` 执行。未按坐标调整参数。
2. 当前自动通道支持 2–4 车不等长巡回和双车模拟补料。驻车车辆保留原编号、扫描、占位和碰撞复核，不能申请路线或发布到达事件。有驻车的轮次禁止通道换位，模拟补料备用退让单独派发。五车附加限制见上表。
3. `studio/fleet_tour.py:review_leg` 要求行驶车辆的 `studio.planar.fleet_rows` 返回严格布尔值 `platform_passed=True`，同时复算中心、航向、共同时间停稳和心跳。缺列、假值和整数 1 均拒绝。新日志 `verdict_version=1` 在车、轮、批次提供平台结果。首次实跑早于新增列，重放时保持原日志及摘要结构，仍须重新通过统一验收。浏览器测试按相同冻结输入和原始轨迹另建了带新列的复核批次。
4. `studio/fleet_tour.py:RunControl` 与 `studio/fleet_tour_api.py:FleetTours` 共用取消状态。停止必须匹配批次，运行中关闭工作进程输入，回执、复核及段间均检查取消。已派发未复核和未派发分列。完成事件写入后进入 verifying，只读重放全部原始记录才显示 finished。重启通过 `restart_of` 校验前一批次和预检键，重新分配目录、回执批次，从草稿起点执行，不续用旧授权。
5. `studio/frontend/src/FleetTour.tsx` 和 `fleetTour.css` 显示计划冲突、实际放行窗口、依赖、停稳、最大采样间隔、逐车和逐轮判定及轨迹摘要。补料重启需要重新勾选模拟回执。

## 补料回执契约

`vehicle_core/supply.py:ReceiptAdapter.confirm(request)` 返回 `ReceiptReply`。请求由 `challenge` 构造，包含版本 `mrp.supply.receipt.v1`、批次、草稿键、序号、动作、可选动作、已完成段数、上一段证据、备用位、来源和请求摘要。响应严格限于 `contract`、`request_id`、`source`、`action`。超出选项、跨批次重放、越权来源、附加字段、空响应或适配器异常均停止派发。请求摘要只关联上下文，不能证明外部身份。

`studio/fleet_tour.py:_confirm` 只允许注入模拟适配器。兼容的字符串回调也标为 simulated。operator 仅来自交互终端的逐步输入，不能代表真实物料交付。external 为预留接口，尚无可信接入，预演拒绝它。回执依次为 request、pickup、ready、admit、deliver、receive、reserve，最后一步可选已配置的 alternate。只有 `SupplyGate.finish` 能根据实测退出生成 measured 清场。自动退让仅允许模拟模式在已复现的首次互锁后执行一次。

## 可复核测试

从 production 运行以下命令，无需启动 ROS 或重启服务。

```bash
export PYTHONPATH="$PWD" TMPDIR=/tmp/mrp-stage31/fleet
PY="$HOME/.mrp/studio-venv/bin/python"
"$PY" -B -m unittest -v studio.tests.test_fleet_tour studio.tests.test_fleet_tour_api \
  studio.tests.test_execution_review.ExecutionReview.test_supply_dispatch_requires_receipts_and_measured_clearance
for name in auto4-01 cross-01 supply-01; do
  "$PY" -B -m studio.fleet_tour --verify "$TMPDIR/$name"
done
(cd studio/frontend && node_modules/.bin/tsc --noEmit)
```

38 项测试通过，TypeScript 类型检查通过。重点用例包括 `test_automatic_four_recomputes_grants_and_rejects_edited_evidence`、`test_automatic_crossing_all_requests_precede_grant`、`test_missing_or_false_platform_verdict_never_advances`、`test_receipt_contract_binds_batch_action_and_stop`、`test_cancel_before_receipt_restart_mints_fresh_batch_rejects_late_stop`。四车两圈回起点共 8 轮及双等待环退让只做 CPU 轨迹测试，未计入 ROS 实跑。

Edge 159 使用隔离目录，加载本次组件与 Studio 样式、真实 FleetTours API。测试工作进程仅核对冻结输入并读取原始 ROS 轨迹与退出码。验证了启停自动通道、取消和新批次重启、交叉等待、模拟回执勾选、退让与重新清场、摘要展开。三组在 390 和 1024 px 宽度均无横向溢出，页面脚本无报错。临时页面的单段路径处理器对未匹配的附带请求抛出 StopIteration，三组巡回接口均返回预期状态。首次指针自动化等待超时，改用 DOM 点击，并用键盘验证摘要展开。本地另留有 Edge 打印渲染，源码包不含截图。未连接运行中的 Studio 服务。原始日志和测试脚本在上述临时目录，清理临时目录后需另存原始记录才能执行逐帧复核。
