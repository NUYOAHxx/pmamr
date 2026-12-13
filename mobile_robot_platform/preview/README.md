# Mac 平面预览

从复制后的 mobile_robot_platform 根目录运行。Python 3.9 标准库即可，无需网络、ROS、Kit 或图形库。

```sh
python3 -m preview --manifest config/fixture.json \
  --manifest config/fixture_mecanum.json --manifest config/fixture_omni4.json \
  --manifest config/fixture_dual_steer.json --aisle-mm 1200
```

打开终端返回的 folder 下的 index.html。可离线切换车辆、播放、拖动时间轴、定位净距下界最小的区间末帧。旁边的 preview.json 保存全帧数据。每次新建 runs/preview-*，不会启动浏览器或覆盖历史输出。重复传入 --manifest 可比较不同外廓或舵轮布局。复制清单和对应车辆配置，调整 envelope_mm、wheels.items 等并同步更新相关配对和边界，由公共加载器校验。

## 无界面验证

```sh
python3 -m preview --manifest config/fixture.json \
  --manifest config/fixture_mecanum.json --manifest config/fixture_omni4.json \
  --manifest config/fixture_dual_steer.json --motion spin --aisle-mm 1000 --headless
python3 -B -m unittest discover -s tests -p 'test_preview*.py' -v
```

上方第一条命令会生成摘要。初始 810 × 510 × 650 mm 外廓原地转向时，四型横向扫掠宽度上界均约 957.20 mm，最小单侧净距下界约 21.40 mm。前三型转过 135°，双舵轮对舵约 0.683 s 后实际转过 104.25°。结果仅对各自实际走过的轨迹有效。

--headless 只打印 JSON。退出码 0 表示计算完成，触边或越界也会保留完整轨迹。配置或命令错误退出码为 2。可用 --motion straight 检查直行，spin 检查原地转向，lateral 检查横移（差速拒绝）。默认 demo 依次前进、转向、横移（差速跳过）、倒退，动作间插入 1 s 零指令。按 profile.dt_s 向上取整步数。定时指令不保证对舵完成或末帧停稳，比较前核对实际行程和转角。

## 接口与边界

- preview.trajectory.simulate(config, aisle_m=1.2, motion="demo") 接收 core.config.load_manifest 返回的 Config，返回可 JSON 序列化的字典。车身取 vehicle.footprint()，不加导航 padding。合成直通道以初始中心为原点、初始外廓朝向为 +x、左侧为 +y，两壁无限延伸。场景与任务随清单校验，本演示不读取地图做测距，不执行九点导航。
- 每步复用 core.kinematics.Kinematics.step 和上一步状态。用实际车速乘步长，以 Pose2D.compose 更新基座，再复合 base_T_center。帧内假设基座位置线性变化、偏航匀速。frames 包含 t_s、command 和 actual（m/s、m/s、rad/s）、base 和 center（m、m、rad）、轮速 wheel_radps、关节角 joint_rad、相对零位滚动方向的转角 steer_rad、实体四角 body、区间包络 sweep 和当前左右净距。轮序与配置一致。
- preview.geometry.swept_segment 取相邻四角的凸包并按插值误差上界向四面扩张。若基座行程为 d，转角绝对值为 a，最远角点距基座 r，扩张量取 a(d + ar)/8。依据为二阶导模上界乘步长平方再除以 8，覆盖旋转途中角点外突。展示全程各段并集，含初始位姿。
- summary 中 clearance_lower_m 为保守净距下界，side、interval_s、frame 指向瓶颈区间与末帧，sample_contact 表示至少一个采样外廓触边或越界。下界非正且采样未触边时需缩小步长复核。span_upper_m 为全程横向跨度上界，centered_width_upper_m 为保持当前通道中线时所需的对称宽度上界。零净距算触边。
- 这里的几何筛查仅覆盖平面合成通道。真实地图、三维障碍、接触阻断、GT 精度和 Nav2 可达性仍需 Linux 环境独立验证。
