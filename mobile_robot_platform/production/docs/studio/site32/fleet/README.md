# Site32 自动通道巡回与补料

独立工作树基线 dd1dbed8，2026-12-29 至 30 日。只用 fab_map_true。真实 ROS 2 / Nav2 平面仿真，未接实车或真实收料设备。共享容器 nav-jazzy-check-01 的独立根 /tmp/mrp-stage32-fleet，首次同步检查 85 项匹配。每次启动均在 studio.batch_admission.admission(container) 默认共享锁内。各轮新建联合世界，交接上一轮实测位姿与舵角。

|域|示例与成功批次|核验轮数|移动精停|最大心跳 ms|
|---|---|---:|---:|---:|
|76|unequal4 / parked1|3|9|225.758|
|77|exchange5 / swap2|2|10|164.961|
|78|unequal5 / unequal2|3|15|195.430|
|79|exchange / exchange1|1|2|35.813|
|80|supply / supply1|6|6|199.692|

五批均通过 verify_tour 重算。42 次移动精停全部 platform_passed，7 次 Nav2 动作成功，35 次经近点接管，驻车 9 条平台列留空。最大中心误差 0.009808 mm、最大航向误差 0.009806°，最短精停 0.5 s。维持静态 100 mm、车间至少 50 mm、0.01 mm、0.01°、0.5 s、心跳 250 ms。表内上限向上取整。

## 实现和边界

- studio/fleet_tour.py 的 example、_visits、_synchronize 和 _intermediate 保持业务目标、顺序及圈号。五车各 1/3/2/3/1 站，短路线在到站前平分最长段，航向取短弧，增加 5 次同步精停。相邻距离不足或预检失败就拒绝。四车示例则保留先完成车辆在场驻车，依次派发 4/3/2 辆。
- Tour.__init__、_compile、leg 使用自动通道计算退让车和配置的安全退让位。五车换位首轮 robot02 退让、另四车同步精停。次轮实际路径放行要求 robot02 等待 robot01:arrived。重新编译后禁止轮内再退让，残余等待环拒绝。遵守 tools/planar_fleet.py 的全员移动限制，未修改执行器。五车不支持提前结束后原地驻车，也不支持五车补料。
- studio/frontend/src/FleetTour.tsx 展示中间停靠类别与坐标，Advanced.tsx、Guide.tsx 同步说明。studio/fleet_tour_api.py 的 prepare 沿用冻结预检，review_leg 和 round_result 复核逐车结果。
- 双车补料采用模拟回执。第 5 次恢复因 robot02 占道互锁，退出码 1，两车停稳后第 6 次另派备用位，第 7 次复查放行。拒绝不计通过。首次 swap1 第二轮心跳 258.8 ms，unequal1 第二轮 robot04 规划 208，两批停止。保持各自草稿键、参数和判据，从头串行复测通过。失败原因未进一步定位，不能据此推定并发稳定性。

## 复核

[全部尝试](attempts.jsonl) 包含域、批次、草稿键、每次启动、退出、失败及成功事件摘要。[逐车表](members.csv) 分列平台、动作、接管、心跳、放行依赖和轨迹哈希。[回放结果](replay.json) 保留各批摘要及拒绝记录。原始目录保留在本工作树本地 .tmp/批次名，未纳入版本控制。

在 production 根目录执行以下 CPU 检查。独立依赖副本执行 TypeScript 5.9.3 的 tsc --noEmit 通过，未构建 dist。单元测试 [45 项通过](tests.txt)，新文件覆盖业务站序和回放、退让位缺失和实测起点残余环、短段拒绝及跨 ±π 航向。修正测试夹具元组类型后另复跑新增 4 项通过。

```sh
export PYTHONPATH="$PWD" TMPDIR="$PWD/docs/studio/site32/fleet/.tmp"
PY="$HOME/.mrp/studio-venv/bin/python"
"$PY" -B -m unittest -v studio.tests.test_fleet_tour_site32 studio.tests.test_fleet_tour studio.tests.test_fleet_tour_api
for run in parked1 swap2 unequal2 exchange1 supply1; do
  "$PY" -B -m studio.fleet_tour --verify "$TMPDIR/$run"
done
```
