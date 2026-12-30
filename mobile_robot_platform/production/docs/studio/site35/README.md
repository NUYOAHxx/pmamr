# site35 P0/P1 继续复核

## 范围和结论

本轮从 `6af7fe6` 继续，只使用 `fab_map_true`、ROS 2 Jazzy 隔离容器和独立运行目录。验收门槛保持不变，关闭精停普通点为 1 mm / 1°，开启精停为 0.01 mm / 0.01°，静态净距 100 mm，连续停稳 0.5 s，心跳 250 ms，平台连续末段接管上限 200 mm。

关闭精停默认行为的固定直线矩阵仍为 45/49。4 个失败全部是差速 MPPI 的 FollowPath 105，末帧中心误差约 40–50 mm。不同终点样本中差速 DWB 出现目标平面越界，差速 RPP 出现 104/105。这些结果证明 MPPI 的末段锁存条件和差速换向几何仍未满足平台合同，未通过放宽接管范围或取消碰撞、扫掠、制动检查来处理。

## 正式 Graceful 行为树

新增 `configs/nav2/graceful.xml`。规划器输出先写入 `raw_path`，`MrpResampleGoal` 按实际目标检查半径插入末段样本，再把结果交给 FollowPath。`vehicle_core.course.formal_tree()` 会按项目 `goal_xy_m` 写入重采样半径。`formal_navigation()` 不再以 Graceful 作为永久禁止项，预检和依赖清单会包含 `nav2_graceful_controller` 与 `mrp_resample_goal_bt_node`。

在 Jazzy 隔离容器中重新构建 `mrp_terminal`，CTest 结果为 2/2 通过。两个半径的正式树 XML 生成和解析通过。正式签收仍需要现场 USD、资源摘要、运行授权、控制组件回读和逐帧碰撞/扫掠/制动证据，本轮没有伪造这些条件。

## 动态互锁

`tools/planar_traffic_stress.py` 在 fab_map_true 上完成离线 world-step 压力样本，数据见 `interlock-stress.json`。包括 8 车环形等待、双通道交会、停驻优先、优先级环、8/16 车同时冲突。样本均使用 100 mm 静态净距和 250 ms 合同。8 车环、通道交会、停驻优先和优先级环完成离线调度。8/16 车 burst 在第 141 tick 触发全车制动干预，未伪称为现场运行通过。该工具是确定性离线验证，仍不能替代任意运动的 live ROS 运行时验证。

## 未闭环

- 4 个差速 MPPI 默认末段 105
- 差速 RPP C3 104 碰撞和麦轮 Graceful B1 的轨迹碰撞/净距侵入
- 弯道历史 105、心跳超限和高并发 live 心跳
- 正式进退站、自由点精停和 67 项正式/二维一致性签收
- 真实物料信号、现场 USD、实车验证

纯 Nav2 首轮结果、动作成功但验收失败、补测和保护性未启动记录继续分开保留在 site33/site34 数据中。
