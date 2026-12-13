# 运动学模块与 M03

从复制后的 mobile_robot_platform 根目录执行 `python3 -B -m unittest discover -s tests -p test_kinematics.py -v`。模块仅依赖 Python 3.9+ 标准库和本项目 core.models。测试直接构造该模型的合成输入，独立于资产加载。

## 接入

```python
from core.config import load_manifest
from core.kinematics import Kinematics

cfg = load_manifest("config/fixture_dual_steer.json")
solver = Kinematics(cfg.vehicle, cfg.limits)
previous = None
for _ in range(120):
    previous = solver.step((0., .2, 0.), cfg.profile.dt_s, previous)
    vx, vy, wz = previous.actual
```

输入须经过共同配置校验。车速为 base_link 的 (vx, vy, ω)，单位 m/s、m/s、rad/s。轮组按 vehicle.wheels 顺序排列。每车独立保存上一步 Step，复位至静止和舵零位后传 None。求解器不读时钟，不积分位姿。

- `inverse(twist, steer_rad=None)` 返回 (wheel_radps, steer_rad)，分别是驱动关节速度和目标转向关节角。默认从舵零位选解。固定轮的舵角为空元组。此方法仅做几何换算。
- `forward(wheel_radps, steer_rad=())` 由关节量恢复车速。双舵轮须提供两关节角。取绝对行列式最大的三行求解，逐行核对全部约束，任一速度残差超过 1e-8 m/s 时拒绝。适用于无滑动模型，不对实测噪声做拟合。
- `step(twist, dt_s, previous=None, fine=False)` 生成受限 Step。仅用 actual 积分。wheel_radps 和 steer_rad 为本步可执行关节量，status 取 ok、limited（限速或加减速）、braking（转舵前制动）、steering（静止转舵）。时间步必须为正。
- 不可行指令、非法数值、退化映射及不一致轮速抛出 KinematicsError（ValueError 子类）。调用方应关闭输出并记录错误，不沿用上一帧驱动。

## 方向、布局与限幅

轮心速度为 (vx − ωy, vy + ωx)。固定轮的滚动方向 e = (cos yaw, sin yaw)，其左法向为 n。差速和正交全向按 e 投影，差速额外要求 vy = 0。麦克纳姆按 e + handedness × cot(roller_angle) × n 投影，与配置校验一致。投影线速乘 drive_sign 再除轮半径得到驱动关节速度。逐轮使用 xyz_m 平面分量和 yaw_rad，更改车身尺寸时应在车辆描述中同步调整轮位。

双舵轮允许任意两个不同平面安装点，假设舵轴穿过轮心。实际滚动方向角为 yaw_rad + steer_sign × (关节角 − steer_zero_rad)。在机械范围内按 π 间隔搜索最近等价解，奇数次翻转时反转轮速。单轮静止保持原舵角。换向需要转舵时先按原运动方向制动到零，再按全车与单关节速率上限的较小值转舵，对准后的下一步起驱动。此保守策略会增加频繁变向的用时。

车体分量和轮速超限均按共同系数缩放，精停还限制平面合速。按平面速度差的模施加加减速限制，插值时同步调整偏航分量。进入精停前应先正常减速，若一步内无法同时满足精停和减速限制则拒绝。偏航没有额外角加速度假设。

离线 M03 不涉及动力学、碰撞或导航验收。Linux L02 仍需核对真实关节轴与符号、滚子手性、舵角标定、仿真步长及执行轨迹。
