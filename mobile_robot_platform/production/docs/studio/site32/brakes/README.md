# site32 联合制动与换位互锁

独立树基线 dd1dbed8，fab_map_true 二维仿真。真实 ROS 2 / Nav2 进程在 nav-jazzy-check-01、域 68、独立根 /tmp/mrp-stage32-brakes 运行。每次同步和运行共用 studio.batch_admission.admission 默认锁。三次均无扫描扰动，未注入速度、制动标志或伪造放行。静态净距 100 mm，车间净距 50 mm，精停 0.01 mm、0.01°、0.5 s，心跳上限 250 ms。实测范围不包括物理设备、正式现场验收或所有巡回轮次。

## 结果

|实验|真实决策与复核|结论|
|---|---|---|
|east 双车 NavFn + DWB|6.837057 s 同帧两车仍收到正向输出 1.17639、1.15834 m/s。若按原提案继续，心跳截止后制停的预测分离轴净距为 6.643 mm。分别撤销 01、02 制动仅余 48.373、27.924 mm。联合制动后预测为 69.654 mm。|通过|
|ring 三车 NavFn + MPPI|预约意图构成 01→02→03→01。03 先入退让位，17.639 s 实测停稳清场。02、01 分别于 32.380、51.895 s 到位，03 于 52.876 s 重新授权，66.781 s 到达原目标。|通过|
|west 双车 NavFn + DWB|02 于 6.957701 s、01 于 6.990881 s 先后制动。进程退出码 0，但 01 第 746 帧和 02 第 931 帧（零起算）在制动窗口外与 ROS 输出重放不符。|严格复核失败，原因未定，保留前后帧和预期、实测速度|

east 由真实控制器输出引发预测冲突，车队 BrakeInterlock 选择执行器 STOP。Nav2 继续发布命令。触发原因为 blocked watchdog stop，未发生实体接触。11.536569 s 双车速度归零，保持 0.500204 s，12.036773 s 解锁，12.053488 s 两车在原授权内恢复。采样分离轴净距最小 253.382 mm，最大帧间隔 236.645 ms。两车终点最大误差 0.009696 mm、0.009687°。

ring 重算地图、环、冻结预约，按真实 FollowPath 折线、停车证据和放行时间复核。终点最大误差 0.009823 mm、0.009765°，最大帧间隔 48.279 ms。两组通过实验全员终点保持 0.5 s。ring 是规划阶段识别换位环、运行中实测放行。未在 ROS 中复现新增的普通巡回软优先级环或单独由中间扫掠触发的制动。

## 代码与验证边界

- tools/planar_fleet.py 的 _watchdog_progress、_watchdog_clear、check_watchdog_stop 和 select_brakes 保留原终态检查，对共同延迟 250 ms 再连续减速的假设补查中途轨迹。按共同时间二分包围两车运动，先停者持续作为障碍。256 个区间或深度 18 内无法证安全时拒绝该提案，可能保守制动。原 50 ms 反应保护和逐帧扫掠仍独立执行。
- tools/planar_routes.py 的 RouteCoordinator.__init__、_priority_cycle 和 verify_routes 将原有软优先级解环扩至全员运动、身份与实测起点匹配的协议 2 三四车普通精停巡回。仅在实际路径产生优先级环且硬依赖可排序时增加先后约束。原预约、停驻障碍和硬环均保留。此扩展在 ROS 采集后完成，双车和自动通道不进入该分支。离线用三车合成路径验证，未覆盖实测普通四车解环。
- tools/planar_brake_trial.py 的 compile_trial、run、review、review_intervention、review_ring、review_sample 分别负责场景、共享锁、全量复核和关键帧复核。双车严格复核专门要求可重现终态冲突，不能用仅扫掠冲突冒充该结论。
- tests/test_planar_stage32_brakes.py 新增 8 项。Watchdog 验证终态分离但途中相撞、先停障碍和同向跟车。TourCycle 检查真实折线的优先级顺序、身份、伪造放行、冻结硬环及删除证据。Recorded 验证两份摘录。合成几何与离线命令重放不计入 ROS 次数。

## 离线复核

在独立 production 目录执行。实测汇总.json 存原始 SHA-256、项目键、地图摘要和失败记录。联合制动关键帧保存前一帧、全部制动窗口和恢复后 40 帧。三车换位关键帧保存原始路线、授权附近帧、运动帧和停车尾段。摘录只能验证局部，完整复核需要临时目录仍在。以下单测共 107 项通过。

```sh
export PYTHONPATH="$PWD" TMPDIR=/tmp/mrp-stage32-brakes
py="$HOME/.mrp/studio-venv/bin/python"
"$py" -B -m tools.planar_brake_trial --sample docs/studio/site32/brakes/联合制动关键帧.json
"$py" -B -m unittest -v tests.test_planar_stage32_brakes tests.test_planar_brake_trial tests.test_planar_routes tests.test_planar_channels tests.test_planar_traffic_stress tests.test_planar_peer_guard tests.test_planar_guard studio.tests.test_fleet_tour
"$py" -B - <<'PY'
from tools.planar_brake_trial import ROOT, review
from pathlib import Path
from hashlib import sha256
import json
doc = Path('docs/studio/site32/brakes')
report = json.loads((doc/'实测汇总.json').read_text())
for base,key in [(ROOT,'原始SHA256'),(doc,'摘录SHA256')]:
    for file,digest in report[key].items():
        assert sha256((base/file).read_bytes()).hexdigest() == digest, file
for case in ('east','ring'):
    assert review(ROOT/case) == report[case]
try:
    review(ROOT/'west')
except ValueError as exc:
    assert str(exc) == report['west']['原因']
else:
    raise AssertionError('未复现西侧失败')
PY
```

如需新采集，先确认域 68 空闲，使用全新子目录。下例仅示范 east，其他场景可选 ring、west。先将当前生产源码、地图与 ROS 工作空间同步至容器专用根。运行器在共享锁内执行 tools.check_planar --sources-only，核验通过后才启动 worker，禁止复用既有证据目录。

```sh
export ROS_DOMAIN_ID=68 MRP_PLANAR_ROOT=/tmp/mrp-stage32-brakes MRP_PLANAR_CONTAINER=nav-jazzy-check-01
"$py" -B -m tools.planar_brake_trial --case east --output "$MRP_PLANAR_ROOT/east-new"
```
