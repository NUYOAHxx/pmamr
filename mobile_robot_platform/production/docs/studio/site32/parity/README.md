# site32 正式与二维输入核对

独立树基线 `dd1dbed84a51cd5f185d77f8dd7e6f6f4b7f01ec`，含工作区新版普通点补丁。仅核对 fab_map_true。**正式签收 0，授权 0**。离线检查要求可运行时按预期返回 2。没有启动 ROS、Isaac 或服务，没有节点回读、USD 配准、机台实测或真实心跳记录。

| 核对项 | site31 | site32 |
|---|---|---|
| 正式现场反馈超时 / 二维步进上限 | 750 / 250 ms | 250 / 250 ms |
| 关闭精停的普通单点任务 | point-3mm-v1，3 mm / 3° | point-1mm-v2，1 mm / 1°，旧版仍按 3 mm / 3° 解释 |
| NMPC 二维精停交接 | 3 mm / 3° | 3 mm / 3° |
| 正式 NMPC 自由点直达 | 默认严格，显式宽容差可穿过生成检查 | 显式请求也不能放宽至普通点或交接带 |
| 现场车队巡检换站前位置 / 角度 | 3 mm / 3° | 0.01 mm / 0.01° |
| 双侧平台精停、停稳、静态净距 | 0.01 mm / 0.01°、≥0.5 s、≥0.100 m | 同左 |

## 结果与边界

- 67 项含 10 个示例、49 个矩阵草稿、8 个连续路线草稿。63 项固定目标与顺序一致，4 项外扩包络不合格，继续拒绝。480 行 targets.csv 与 site31 逐字节相同。57 份草稿的 456 个目标和二维输入键全部保持。仅 site-point 的二维键、YAML 和三个 DWB 原值变化。
- 57 份草稿中 41 份可比，38 份生成参数一致，3 份 NMPC 交接不同。16 份 Graceful 缺正式 FollowPath 前末段重采样，保留冻结与预检阻断。新版四底盘预设均去掉微米目标，原草稿内显式参数原样保留。57 份均要求正式自由点不支持的导航后追加动作，禁止静默改成直达。
- contracts.csv 共 64 个车辆记录，参数一致 39、不同 9、未比较 16。planar_final 为任务判据，planar_platform 与 formal_final 为平台和正式精停判据。nav2.csv 保留全部 85 个差异字段，车队分层扫描 64、DWB 12、NMPC 9。正式 scene_scan 与 planning_scan 分层，不合并避障。草稿二维切入 64、退站 56，正式投影均为 0，保留路线与进退阻断。正式行为树与二维分步执行仍不同。
- parity.csv 的 differences 记录输入差异，63 项的时间上限已对齐。blocked 仍含 heartbeat，二维步进时钟不能证明正式墙钟连续。正式全帧回放也检查阶段切换，旧现场记录若缺时间戳、缺活动段扫掠证据或间隔超限会拒绝。其他地图反馈默认仍为 750 ms。未做真机负载测试，低实时率下可能更早安全停车。

## 代码与测试

- `vehicle_core/course.py:635,705` 按现场地图或禁行区原图选超时并限制 NMPC 直达。冻结和 `studio/preflight.py:244` 重算同一份正式参数。`vehicle_core/patrol.py:91` 在换站前核对中心与角度，完整停稳窗口仍由 evaluation/verify.py 验收。
- `isaac_runtime/run.py:49` 注入反馈期限，`vehicle_core/protocol.py:118,148,249` 校验物理步、反馈确认及续期，`isaac_runtime/hosted.py:29,65,132` 约束宿主物理回调。`ros2_ws/src/mrp_bringup/mrp_bringup/bridge.py:95,250,379,727` 覆盖首次连接、热切换和轮询期间迟到反馈。`vehicle_core/telemetry.py:67` 逐帧核对 wall_ns，输出 site_heartbeat_max_ns。
- `studio/execution_review.py:175,453,631` 独立核对 NMPC 交接、实际超时与车辆参数。测试详见 tests.csv，40/40 通过。`studio/tests/test_execution_review.py:495–570,624,741` 覆盖 250 ms 边界、超出 1 ns、迟到确认、时钟倒退、缺证、换站超差、新旧 profile、Graceful 预设、双侧停稳及 NMPC 显式放宽。code.csv 包含本次代码和相关共享依赖摘要，均已做内存语法检查。桥接和宿主未联机测试。

## 复核

从本独立树 production 执行。默认只核验保存数据与当前常量。加 `--regenerate` 后在角色临时目录重新生成，已验证六份数据逐字节一致。

```sh
export PYTHONPATH="$PWD" TMPDIR=/tmp/mrp-stage32-parity
mkdir -p "$TMPDIR"
"$HOME/.mrp/studio-venv/bin/python" -B -m unittest -v studio.tests.test_execution_review
"$HOME/.mrp/studio-venv/bin/python" -B docs/studio/site32/parity/check.py --regenerate
```

check.py 先校验 site31 清单、课程、地图及固定点摘要，再逐份校验 /tmp/mrp-site29 下的原始 JSON。Projects 的模板键含绝对路径，仅临时副本替换一次 source 并验证其余内容相同。sources.csv 记录原始与临时摘要及两套键，parity.csv 使用实际编译副本摘要。换工作树路径后键会变化，逐字节复现需同一根目录。全程未修改原草稿及历史报告。
