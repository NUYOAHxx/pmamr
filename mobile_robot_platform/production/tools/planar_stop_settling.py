"""全向车 NavFn + MPPI 工位末段制动。只限制执行器需求，保留 ROS 原始回读。"""
from tools.planar_guard import REACTION_S
from vehicle_core.model import STOP, Twist


def station_brake_enabled(case, field):
    nav = case.settings['navigation']
    return (bool(case.project) and case.precision and case.project.get('continuous', False)
            and not field.station and (field.entry or {}).get('strategy') == 'normal'
            and not case.settings['nav_tuning'].get('terminal_range_m')
            and case.model.holonomic and not case.model.steering
            and nav['planner'] == 'navfn' and nav['controller'] == 'mppi')


def station_demand(phase, demand, actual, model, errors, checker):
    """在接近验收边界时撤掉继续增大航向误差的分量，不主动纠偏。"""
    if phase == 'settling':
        return STOP
    distance, yaw = errors
    if phase != 'follow_path' or yaw * demand.w <= 0:
        return demand
    # Start before the XY boundary by one reaction interval plus braking.
    speed = max(actual.speed, demand.speed)
    approach = speed * (REACTION_S + speed / (2 * model.linear_accel))
    if distance > checker['xy_goal_tolerance'] + approach:
        return demand
    # limited_twist scales the axes together, so allow for both stop times.
    rate = max(abs(actual.w), abs(demand.w))
    stop_time = max(speed / model.linear_accel, rate / model.angular_accel)
    if abs(yaw) + rate * (REACTION_S + stop_time / 2) >= checker['yaw_goal_tolerance']:
        return Twist(demand.v, 0., demand.vy)
    return demand
