"""Jazzy parameter bindings. Bounds are editor limits, not vehicle calibration."""
# owner, ROS suffix, label, unit, reference, bounds, step, effect
EXTRA = {
    'mppi_axis_weight': ('mppi', 'MrpAxisCritic.cost_weight', '直道车头朝向权重', '×', 8., (0., 100.), .5,
                         '沿直线路径优先让车头指向行进方向，对预测航向偏差、横移与倒行综合评分。短距离挪车、弯道与到站对正不加此代价。'),
    'dwb_axis_scale': ('dwb', 'MrpAxis.scale', '直道车头朝向倍率', '×', 32., (0., 300.), .5,
                       '按预测车头偏角和横向偏移评分，偏角大时优先减速对正。设为 0 关闭该评分。'),
    'lattice_rotation_penalty': ('lattice', 'rotation_penalty', '原地旋转惩罚', '×', 5., (1., 30.), .05,
                                 '提高使用原地旋转运动基元的代价。只有提供此类基元时才影响路径。'),
    'lattice_change_penalty': ('lattice', 'change_penalty', '转向变化惩罚', '×', .05, (0., 2.), .01,
                               '调节连续运动基元改变转向方向的代价。'),
    'dwb_oscillation_angle_rad': ('dwb', 'Oscillation.oscillation_reset_angle', '防振荡方向重置角', 'rad', .2, (.01, 3.14), .01,
                                  '自上次速度换向起，航向变化超过该角度时清除防振荡方向标记。较小可更早重新转向，也可能增加往复摆动。'),
    'dwb_rotate_lookahead_s': ('dwb', 'RotateToGoal.lookahead_time', '到点旋转评分前视', 's', -1., (-1., 5.), .05,
                               '负值按预测轨迹末端朝向评分，非负值按指定前视时间评分。'),
    'graceful_min_yaw': ('graceful', 'v_angular_min_in_place', '原地转向最低速度', 'rad/s', .25, (.000001, 1.), .000001, '影响小角度对正。'),
    'graceful_rotation_scale': ('graceful', 'rotation_scaling_factor', '旋转缩放系数', '', .5, (.01, 4.), .01, '控制转向速度随角度的变化。'),
    'graceful_initial_yaw': ('graceful', 'initial_rotation_tolerance', '初始转向阈值', 'rad', .75, (.01, 3.14), .01, '超过阈值时先对正路径。'),
    'graceful_final_rotation': ('graceful', 'prefer_final_rotation', '优先末端旋转（0 关 / 1 开）', '', 1, (0, 1), 1, '关闭时跟踪路径末端朝向。'),
    'graceful_min_speed_mps': ('graceful', 'v_linear_min', '最低线速度', 'm/s', .000001, (.000001, .5), .000001,
                               '二维实验下限。极低速度可能低于执行器分辨率或触发进展超时。'),
    'graceful_speed_mps': ('graceful', 'v_linear_max', '巡航速度上限', 'm/s', .5, (.01, 3.), .01,
                           '不超过车辆前进上限，车辆限幅会在参数核对中标明。'),
    'graceful_yaw_rps': ('graceful', 'v_angular_max', '转向角速度上限', 'rad/s', 1., (.01, 5.), .01,
                         '降低可减缓转向，过低可能无法跟踪弯道。'),
    'graceful_slowdown_m': ('graceful', 'slowdown_radius', '减速半径', 'm', 1.5, (.01, 3.), .01,
                            '增大会更早减速接近目标。'),
    'graceful_min_m': ('graceful', 'min_lookahead', '最小前视距离', 'm', .25, (.01, 2.), .01,
                       '影响近距离跟踪，不能大于最大前视距离。'),
    'graceful_max_m': ('graceful', 'max_lookahead', '最大前视距离', 'm', 1., (.01, 4.), .01,
                       '前视越远转弯越平滑，但可能提前切弯。'),
    'navfn_final_heading': ('navfn', 'use_final_approach_orientation', '终点朝向', '', 0, (0, 1), 1,
                            '按末段切线到达会改变路径末端朝向；有对接姿态要求时优先保持目标朝向。'),
    'smac_iterations': ('smac', 'max_iterations', '搜索迭代上限', '次', 1000000, (100, 5000000), 1,
                        '增加搜索预算可能提高复杂区域的可达性，仍受最长规划时间约束。'),
    'smac_non_straight': ('hybrid', 'non_straight_penalty', '非直线惩罚', '×', 1.2, (1, 10), .01,
                          '提高转弯代价，可能减少弯折，也可能使路径绕远。'),
    'dwb_path_forward_m': ('dwb', 'PathAlign.forward_point_distance', '路径对齐前伸距离', 'm', .1, (.01, 1), .01,
                           '用车前的点衡量路径对齐程度；增大会提前响应转弯。'),
    'dwb_goal_forward_m': ('dwb', 'GoalAlign.forward_point_distance', '目标对齐前伸距离', 'm', .1, (.01, 1), .01,
                           '影响候选轨迹朝向目标的评分，不是到点容差。'),
    'dwb_slowing': ('dwb', 'RotateToGoal.slowing_factor', '到点减速惩罚', '×', 5., (.1, 30), .1,
                    '提高靠近目标时对平移速度的惩罚，不改变底盘制动能力。'),
    'mppi_constraint_weight': ('mppi', 'ConstraintCritic.cost_weight', '运动约束权重', '×', 4., (.1, 100), .1,
                               '提高超出运动约束的代价，不能代替底盘限速。'),
    'mppi_cost_weight': ('mppi', 'CostCritic.cost_weight', '代价地图权重', '×', 3.81, (.1, 100), .01,
                         '提高对膨胀区的惩罚，可能改善净距，也可能限制窄通道通过。'),
    'mppi_goal_angle_distance': ('mppi', 'GoalAngleCritic.threshold_to_consider', '目标航向评分距离', 'm', .5, (.01, 3), .01,
                                 '进入此距离后才评分终点朝向。差速车过早对正可能留下横向误差，过晚则可能来不及转向。'),
    'mppi_goal_angle_weight': ('mppi', 'GoalAngleCritic.cost_weight', '目标航向权重', '×', 3., (.1, 100), .1,
                               '提高接近目标时朝向误差的代价；不改变目标检查器容差。'),
    'mppi_path_align_weight': ('mppi', 'PathAlignCritic.cost_weight', '路径对齐权重', '×', 10., (.1, 100), .1,
                               '提高偏离参考路径的代价，过高可能限制局部绕障。'),
    'mppi_path_angle_weight': ('mppi', 'PathAngleCritic.cost_weight', '路径航向权重', '×', 2.2, (.1, 100), .1,
                               '提高候选轨迹朝向路径前方的倾向，与路径对齐共同影响转弯。'),
    'mppi_prefer_forward_weight': ('mppi', 'PreferForwardCritic.cost_weight', '前向偏好权重', '×', 5., (0., 100), .1,
                                   '鼓励前进轨迹，减少无必要的倒车；倒车需求高时可降低。'),
    'mppi_temperature': ('mppi', 'temperature', '采样温度', '', .3, (.01, 2), .01,
                         '较低时更偏向低代价轨迹，较高时混合更多候选控制。'),
    'mppi_gamma': ('mppi', 'gamma', '控制代价系数', '', .015, (.001, 1), .001,
                   '调节控制序列与采样扰动相关的代价；应结合采样标准差评估。'),
    'mppi_iterations': ('mppi', 'iteration_count', '每周期优化次数', '次', 1, (1, 5), 1,
                        '计算量随优化次数、轨迹数量和预测步数增加；检查控制周期是否超时。'),
    'rpp_rotate_speed': ('rpp', 'rotate_to_heading_angular_vel', '对正角速度上限', 'rad/s', 1.8, (.01, 3.), .01,
                         '原生转向时的角速度，受底盘能力限制。允许倒车时不启用原地对正。'),
    'rpp_rotate_accel': ('rpp', 'max_angular_accel', '对正角加速度', 'rad/s²', 3.2, (.05, 3.2), .01,
                         '过大会加重末段摆动，过小会延长转向和占道时间。'),
    'rpp_rotate_angle': ('rpp', 'rotate_to_heading_min_angle', '路径对正触发角', 'rad', .785, (.01, 3.14), .01,
                         '减小可更早原地转向，也可能在微小偏差下反复切换。'),
    'rpp_curve_radius_m': ('rpp', 'regulated_linear_scaling_min_radius', '曲率减速半径', 'm', .9, (.05, 5), .01,
                           '转弯半径低于此值时减速；增大会让更多弯道触发减速。'),
    'rpp_approach_dist_m': ('rpp', 'approach_velocity_scaling_dist', '末段减速距离', 'm', .6, (.05, 2), .01,
                            '沿剩余路径提前降速；过大可能拖慢工位接近过程。'),
}

PLANNER = 'planner_server.GridBased.'
CONTROL = 'controller_server.FollowPath.'
BINDINGS = {
    'travel_mode': ('平台策略 → controller_server.FollowPath.critics', '开启时在长直道上优先调头正行，关闭时可保持自由朝向。两者均可倒车和横移。'),
    'progress_timeout_s': ('controller_server.progress_checker.movement_time_allowance', '放宽可减少等待误判，也会推迟卡滞恢复。'),
    'window_m': ('local_costmap.width / height', '增大滚动窗口会增加栅格数量和更新开销。'),
    'local_resolution_m': ('local_costmap.resolution', '栅格越小越精细，面积不变时计算量近似按边长平方反比增长。'),
    'mark_range_m': ('{local,global}_costmap.obstacle_layer.<source>.obstacle_max_range', '障碍标记不能超出有效量程和清除范围。'),
    'clear_range_m': ('{local,global}_costmap.obstacle_layer.<source>.raytrace_max_range', '沿有效观测清除旧障碍；盲区不代表自由空间。'),
    'collision_horizon_s': ('collision_monitor.FootprintApproach.time_before_collision', '预测时间不等于制动能力，需覆盖响应延迟和制动时间。'),
    'scan_timeout_s': ('collision_monitor.source_timeout', '观测过期保护；过短会把正常抖动误判为断流。'),
    'velocity_timeout_s': ('velocity_smoother.velocity_timeout', '失去上游速度命令后触发减速，不能替代独立急停。'),
}
for scope in ('local', 'global'):
    for key, suffix, effect in (
        ('inflation_m', 'inflation_layer.inflation_radius', '扩大障碍周围的代价区域，窄通道代价可能上升。'),
        ('decay', 'inflation_layer.cost_scaling_factor', '增大使代价随距离下降更快，可能更贴近障碍。'),
        ('update_hz', 'update_frequency', '提高内部更新频率，受传感器频率与算力限制。'),
        ('publish_hz', 'publish_frequency', '提高对外发布频率会增加带宽，不提高内部更新频率。')):
        BINDINGS[scope+'_'+key] = (scope+'_costmap.'+suffix, effect)

for key, suffix, effect in (
    ('tolerance', 'tolerance', '目标不可达时允许规划终点偏离；不是精停验收阈值。'),
    ('use_astar', 'use_astar', 'A* 用启发式引导搜索，Dijkstra 按累计代价扩展。'),
    ('max_planning_time', 'max_planning_time', '放宽搜索时间可减少超时，但会延迟重规划。'),
    ('smac_cost', 'cost_travel_multiplier（2D） / cost_penalty（Hybrid）', '提高对高代价栅格的惩罚，可能增加绕行。'),
    ('minimum_turning_radius', 'minimum_turning_radius', '留空时按当前最远包络角点距离相对参考车型等比例换算。手动覆盖后保持固定。增大会让搜索曲线更平缓，也可能妨碍窄通道转向。'),
    ('reverse_penalty', 'reverse_penalty', '提高倒车代价，不等于禁止倒车。'),
    ('angle_quantization_bins', 'angle_quantization_bins', '分区越多航向越细，搜索状态也越多。')):
    BINDINGS[key] = (PLANNER+suffix, effect)

for key, suffix, effect in (
    ('dwb_sim_time_s', 'sim_time', '延长预测视野会增加每条轨迹的检查开销。'),
    ('dwb_linear_step_m', 'linear_granularity', '缩小平移间隔有助于检查窄障碍，计算量上升。'),
    ('dwb_angular_step_rad', 'angular_granularity', '缩小角间隔可细化旋转轮廓检查。'),
    ('mppi_time_steps', 'time_steps', '步数乘以模型时间步长得到预测时域。'),
    ('batch_size', 'batch_size', '增加每轮候选数会增加计算开销；低实时率模式有限制。'),
    ('rpp_speed_mps', 'desired_linear_vel', '期望巡航速度仍受底盘上限、曲率和障碍调速限制。'),
    ('rpp_lookahead_m', 'lookahead_dist', '固定距离会关闭速度缩放；过大可能切弯，过小容易摆动。'),
    ('rpp_time_s', 'lookahead_time', '随速度模式按纵向速率乘时间计算前视距离。'),
    ('rpp_min_m', 'min_lookahead_dist', '限制低速时的最短前视距离，固定模式不使用。'),
    ('rpp_max_m', 'max_lookahead_dist', '限制高速时的最远跟踪点，固定模式不使用。'),
    ('rpp_approach_mps', 'min_approach_linear_velocity', '末端接近速度下限过高可能导致过冲。'),
    ('rpp_regulated_mps', 'regulated_linear_scaling_min_speed', '限制弯道和障碍调速的最低速度，不是强制起步速度。'),
    ('rpp_cost_dist_m', 'cost_scaling_dist', '障碍调速距离不得超过局部膨胀半径。')):
    BINDINGS[key] = (CONTROL+suffix, effect)
for axis in ('vx', 'vy', 'yaw'):
    BINDINGS[axis+'_samples'] = (CONTROL+('vtheta' if axis=='yaw' else axis)+'_samples', '增加该轴采样密度会乘倍增加候选轨迹总数。')
    std = ('wz' if axis=='yaw' else axis)+'_std'
    BINDINGS['mppi_'+std] = (CONTROL+std, '增大扰动可探索更多速度变化，也可能增大指令波动。')
for key, critic in [('obstacle','ObstacleFootprint'), ('path_align','PathAlign'), ('goal_align','GoalAlign'),
                    ('path_dist','PathDist'), ('goal_dist','GoalDist'), ('rotate','RotateToGoal')]:
    BINDINGS['dwb_'+key+'_scale'] = (CONTROL+critic+'.scale', '放大该项在轨迹总代价中的占比，不改变碰撞合法性检查。')
for key, critic in [('goal','GoalCritic'), ('path_follow','PathFollowCritic'), ('prefer_forward','PreferForwardCritic')]:
    BINDINGS['mppi_'+key+'_weight'] = (CONTROL+critic+'.cost_weight', '提高该项对候选轨迹的影响，需与其他评分项共同评估。')
