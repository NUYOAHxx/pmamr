# P1 三车与四车连续巡回

2026-12-29，fab_map_true，栅格 25 mm，静态净距 100 mm。域 79，隔离根 /tmp/mrp-stage30-fleet。两个 Nav2 Jazzy 批次串行执行，均为差速底盘、NavFn 和 DWB。各段重启联合 worker，段内车辆共用时钟，下一段按同车号、车型配置、上一段实际停稳基座位姿与舵角交接。两个批次各 2 次全队跨段交接。

| 批次 | 本机时间 | 已核验 / 计划到站 | 失败 | 未执行 | 各段全队同时运动帧数 | 最长步间隔 |
| --- | --- | --- | --- | --- | --- | --- |
| patrol3-01 | 09:48:22 至 09:49:37 | 9 / 9 | 0 | 0 | 411、406、415 | 47.010 ms |
| patrol4-01 | 09:50:11 至 09:51:32 | 12 / 12 | 0 | 0 | 416、412、405 | 40.985 ms |

全部 21 次到站通过原验收口径。车身中心偏差 ≤ 0.01 mm，航向绝对偏差 ≤ 0.01°，连续停稳 0.5 s。复算误差仅在仿真浮点数值量级，不能外推硬件精度。所有车次均由真实 Nav2 规划、跟踪至近点并确认取消，再由独立精停完成，原生跟踪动作成功数为 0。全部车次的参数读回均匹配，每车每段 171 项。没有发生心跳中断。未启动 Isaac、正式系统或实车，未执行正式物料交接。

各车位于主通道不同区段，y 为 6 m，朝向为 0，中心起点 x 为 1.5、8、14.5、21 m。三车取前 3 个起点，每车向前 1.5 m 一站，依次访问各自 3 个有名称的自由工位。四车使用全部起点。此次实测覆盖同向并行巡回，不证明交叉互锁、多重退让、设备面切入或连续保留 ROS 世界。

## 证据和只读复核

每个批次的 draft.json 与对应的 *-plan/draft.json 逐字节相同。每段 legNNNN 含 project.json、fleet.json、worker.log 和 exit.txt。events.jsonl 记录派发、交接与核验，summary.json 保留最终状态。metrics.json 列出每车每段、共同时钟、实测误差和全队同时运动帧数。脚本会先运行 verify_tour，按冻结任务、实际路线、联合制动、参数、精停和哈希复核，再按末帧重新计算中心与航向误差。若工作区预设、地图或编译逻辑变化，重建可能不再匹配。

```bash
cd /Volumes/Eric2/Code-programs/pm/mobile_robot_platform/production
root=/tmp/mrp-stage30/fleet
export PYTHONPATH="$PWD" TMPDIR="$root/tmp"
py="$HOME/.mrp/studio-venv/bin/python"
"$py" -B "$root/verify.py" | cmp - "$root/metrics.json"
"$py" -B -m studio.fleet_tour --verify "$root/patrol3-01"
"$py" -B -m studio.fleet_tour --verify "$root/patrol4-01"
```

## UI 调用

```python
from studio import fleet_tour as ft
from vehicle_core.supply import SimulatedReceipts

tour = ft.Tour(store, draft)
legs = ft.preview(tour)
adapter = SimulatedReceipts() if tour.plan.supply else None
result = ft.run_tour(tour, new_run_directory, domain, worker=dispatch,
                     receipt_adapter=adapter, on_event=publish_snapshot)
```

调用使用后台线程和新目录。worker 可省略以调用默认 Nav2 worker。示例草稿可用 ft.example(store, 'patrol3')、'patrol4' 或 'supply'。兼容原有 simulated=True。自定义 receipt_adapter 接受含 action、choices、label、completed、standby、previous、source 的字典，仅返回 choices 中的字符串。业务回执固定记录为 simulated，测量清场由后端产生。模拟层拒绝无回执、越序、伪造身份和伪造清场，异常时停止后续派发。on_event 每次接收已写入记录的独立副本，订阅异常会解除订阅。失败摘要中 dispatched 是已发起的段号，verified 是验收过的段号，not_executed 是未派发的原计划段及目标。交互终端仍支持原有人工输入，禁止以程序回调冒充真人。
