# fab_map_true 双车联合制动与动态互锁

## 结论与边界

在 ROS 2 Jazzy 域 78 的二维仿真中，两个 NavFn / DWB 实例分别执行真实 FollowPath。两车各自持有有效路线授权，相向驶向相距 1.10 m 的不同终点。两车速度来自各自的 Nav2 控制器、速度平滑器和碰撞监测器。**决定同时制动的是车队保护层**。它拒绝了实际命令对应的运动提案，用各车执行器的限加速度 STOP 候选替换，再校验全车队并提交。没有注入交叉路径、速度、停车命令或冲突标志。未在 ROS 话题上伪造零速。

新增检查考察一种可能的迟响应情况。若当前提案速度维持到心跳上限 0.250 s，再按底盘限制减速到零，两车最终包络能否保持 0.050 m 净距？检查使用恒定车体速度积分，制动等效时间为线速度与角速度各自减至零所需时间较大者的一半。它只增加一个终态冲突判据，原有每步相对扫掠、50 ms 反应制动扫掠、静态保护、预约和心跳超时拒绝继续执行。

触发证据是实时速度推算出的**停车净距冲突**。本轮没有发生 250 ms 超时、实际碰撞或实车急停，也没有证明 Nav2 自己发布双车急停指令。原 50 ms 扫掠在两个同帧案例的触发帧均通过。新增判据不覆盖迟响应期间所有可能的中间姿态。

## 无扰动主样本 final_west

两辆麦克纳姆车使用同一组参数，车长 0.84 m，宽 0.51 m，限速 1.2 m/s，线加减速度 0.25 m/s²。使用较慢的执行器响应检验长制动距离。Nav2 碰撞监测预测期自动生成并读回为 5.0 s。西、东两组只平移起终点，行程均为 8 m。静态净距 0.100 m，地图分辨率 0.025 m。未按坐标改变任何阈值或控制器参数。

| 共同时钟 / s | 实测或复算结果 |
|---|---|
| 0.033592 / 0.027711 | robot01 / robot02 分别取得路线授权，均保留至精停完成 |
| 6.766349 | 两车 Nav2 输出为 1.176389 / 1.175714 m/s，原提案预测净距 26.901 mm |
| 6.766349 | 去掉 robot01 或 robot02 的制动，分别仅有 47.384 / 47.395 mm。两车一起制动后预测净距 67.878 mm，通过 50 mm 门限 |
| 6.766349 | 提交速度 1.172253 / 1.171578 m/s，按执行器限制逐帧减速 |
| 11.466347 至 11.966403 | 双车三轴速度为零，位姿不变，共同保持 0.500056 s |
| 11.983314 | 两车均重新移动，沿用原授权，未重发目标 |
| 11.999751 / 12.033221 | 各车均已收到解除保持后更新的三段非零命令并继续接近目标 |
| 22.267515 / 22.856955 | 两车分别精停并释放，中心误差 0.009767 / 0.009627 mm，航向误差 0.009757 / 0.009552°，终点各保持 0.5 s |

这里的 26.901 mm 和 67.878 mm 是不同命令下的预测值。全程采样时刻的车间分离轴净距下界最小为 247.764 mm。两车首次 FootprintApproach 事件分别出现在 6.885525 和 6.870260 s，均晚于联合制动。停止保持期间控制器可持续给出非零命令，复核依据是共同仿真时钟上的实际提交速度与位姿。

## 全部试次与未达目标的案例

[实测汇总.json](实测汇总.json) 保留 14 组原始项目和轨迹 SHA-256、项目键、退出码、失败字段、车队触发次数及预约。全部进程退出码为 0。新增检查的 6 组均通过原始轨迹全程复核，最大采样间隔 44.798 ms 以内，最大终点中心误差 0.009796 mm 以内，最大航向误差 0.009775° 以内。两车均完成原导航动作与独立精停。

| 试次 | 触发及恢复 | 共同停稳 / s |
|---|---|---:|
| final_west | 无扰动，同帧双车 | 0.500056 |
| guard_stress | 标准扫描扰动，同帧双车 | 0.517007 |
| final_west2 | 无扰动，先 02 后 01 | 0.514576 |
| final_east | 无扰动，先 02 后 01 | 0.500097 |
| guard_clean | 无扰动，先 02 后 01 | 0.516358 |
| guard_east | 无扰动，先 02 后 01 | 0.516447 |

四次先后触发相差约 17 至 33 ms。调度时序会影响最小安全制动集合，同一配置无法保证每次同帧触发。标准扫描扰动由 Studio 生成，参数为 10 mm 标准差、100 ms 延迟、5% 丢包和种子 42。扰动只作用于扫描。

其余 8 次保留作对照。baseline_crossing 在授权处串行等待。baseline_mecanum_dwb、baseline_mecanum_mppi、rated_.25、rated_.30、long_clean 和 long_stress 均未触发车队制动。east_stress 在增加心跳终态检查前由原有制动扫掠触发，仅 robot02 被替换，未达到双车联合制动目标。单独的碰撞监测降速、预约等待、静态限速和离线合成命令均不计为双车制动。

## 四车巡回中的动态互锁

[互锁汇总.json](互锁汇总.json) 对应 fab_map_true 离线世界步进，使用合成路线与速度，未运行四车 ROS 巡回。三车请求行驶，第四车全程驻车。实际请求形成 01 → 03 → 02 → 01 等待环。仅当硬依赖无环且驻车包络不阻挡请求时，按拓扑序重新排列软优先级，并新增等待条件。原有 02 等 01 到达的预约保持不变。仍须等驻车车确认、所有行驶车提交请求、真实前序释放及通道校验通过。

共检查 4,469 帧、26,814 个车对帧。03、01、02 分别在 7.033、36.017、74.483 s 到达。04 始终驻车，无请求、授权或释放。物理阻挡和冻结依赖环仍拒绝放行。不支持在行驶中撤销已有授权或自动拆解任意硬互锁。

## 代码与复核

以下路径相对 production。基线为 afa6b00。收尾时共享工作区 HEAD 已为 ea6d845，三个既有责任文件在两版本间没有提交差异。

| 位置 | 职责 |
|---|---|
| tools/planar_fleet.py:31、50、115、163、190 | 心跳终态检查、最小制动组合、停稳保持、原子提交、车队级 brake_events |
| tools/planar_routes.py:248、284、369、473 | 三动一停的等待关系、授权前检查和证据重建 |
| tools/planar_traffic_stress.py:47、241、350、497 | parked_priority 试件、同步驱动、驻车完整性和重放 |
| tools/planar_brake_trial.py:40、59、117、211 | 现场任务、共享 admission、逐帧反事实复算、全程核验 |
| tools/planar_brake_trial.py:296、318、358 | 提取小样本、局部重放和完整归档核验 |
| tests/test_planar_brake_trial.py:22、89、148 | 原始关键帧及篡改、合成保护边界、驻车与优先级环 |

[关键帧.json](关键帧.json) 取自 final_west，包含每车触发前 1 帧、313 帧完整干预和随后 40 帧。触发帧保留原提案与提交提案。其他保持帧从实测输出和执行器重新计算。局部复核可验证冲突、停止与恢复。全程授权、ROS 参数读回、终点精度与地图一致性需使用临时目录中的原始记录复核。

在 production 下执行以下离线命令。测试不依赖临时压缩包，95 项通过，其中新增 13 项。

```sh
export PYTHONPATH="$PWD"
export TMPDIR=/tmp/mrp-stage31/brakes
mkdir -p "$TMPDIR"
PY="$HOME/.mrp/studio-venv/bin/python"
"$PY" -B -m tools.planar_brake_trial --sample docs/studio/site31/brakes/关键帧.json
"$PY" -B -m unittest -v tests.test_planar_brake_trial tests.test_planar_routes \
  tests.test_planar_channels tests.test_planar_traffic_stress tests.test_planar_peer_guard \
  tests.test_planar_guard studio.tests.test_fleet_tour
```

原始包 ros78.zip 保持原字节。ros78-all.zip 补入随后完成的 final_east 和 final_west2。两包和原始目录均只在 /tmp/mrp-stage31/brakes 下，可能被系统清理。可将以下摘要与实测汇总的原包、全包和关键帧 SHA256 对照。全包核对全部文件摘要，再逐帧重建 6 组联合制动试次。

```sh
shasum -a 256 "$TMPDIR/ros78.zip" "$TMPDIR/ros78-all.zip" docs/studio/site31/brakes/关键帧.json
"$PY" -B -m tools.planar_brake_trial --archive "$TMPDIR/ros78-all.zip"
"$PY" -B -m tools.planar_brake_trial --verify "$TMPDIR/final_west"
"$PY" -B -m tools.planar_traffic_stress --parked-priority --verify "$TMPDIR/parked"
```

只有 tools.planar_brake_trial 的 --output 模式启动新实验。该入口要求 ROS_DOMAIN_ID=78、MRP_PLANAR_ROOT=/tmp/mrp-stage31-brake、MRP_PLANAR_CONTAINER=nav-jazzy-check-01，且使用 studio.batch_admission.admission 的共享默认锁包住 bash /tmp/mrp-site28/sync.sh 和完整 worker 生命周期。收尾只做离线复核，没有重复启动 ROS。
