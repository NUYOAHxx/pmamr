"""Per-robot visit queues. All poses and reservations here use the map frame."""
from math import hypot, pi

from vehicle_core.course import FINE_CAPTURE_M, require, site_map, vector
from vehicle_core.model import Pose
from vehicle_core.traffic import overlap
from vehicle_core.workbench import target_center


def validate(settings, model, grid):
    group = settings['fleet']
    visits = group['patrol']
    if "standby" in group:
        require(group.get("supply") and settings["robot"]=="robot02" and len(visits)==4, "invalid standby")
        other = dict(group, patrol=visits[:3]+[group["standby"]])
        del other["standby"]
        validate(dict(settings, fleet=other),model,grid)
    require(isinstance(visits, list) and 1 <= len(visits) <= 250 and
            'shared_start' not in group, 'invalid asynchronous patrol')
    require(visits[0]['goal_center_map'] == settings['goal_center_map'] and
            visits[0]['comparison'] == settings.get('comparison'), 'wrong initial patrol target')
    previous = Pose(*settings['start_center_map'])
    checked = set()
    for visit in visits:
        comp = visit['comparison']
        target = comp['target']
        require(set(comp) == {'target', 'variant', 'repeat'} and comp['variant'] == settings['robot']
                and type(comp['repeat']) is int and 1 <= comp['repeat'] <= 10, 'invalid patrol visit')
        point = vector(visit['goal_center_map'], 3, 'patrol goal')
        goal = Pose(*point)
        require(abs(goal.yaw) <= pi and hypot(goal.x-previous.x, goal.y-previous.y) > FINE_CAPTURE_M
                and max(abs(a-b) for a,b in zip(point, target_center(model,target), strict=True)) < 1e-9,
                'invalid patrol goal or navigation distance')
        if 'station_map' in target:
            require(target['machine_root'] in settings['coverage'].get('machine_roots', []) and
                    settings['clearance_m']['static'] < target['gap_mm']/1000 <= settings['measurement_range_m'],
                    'unreviewed patrol station or invalid gap')
        if tuple(point) not in checked:
            require(grid.footprint_free(goal, model, settings['clearance_m']['static']), 'blocked patrol goal')
            checked.add(tuple(point))
        previous = goal


def select_visit(case, index):
    entry = case.settings['fleet']['patrol'][index]
    case.settings.update(goal_center_map=entry['goal_center_map'], comparison=entry['comparison'])


def reservations(channels, order, gap, permitted=None):
    """Grant disjoint destinations independently. Hold a shared goal until its occupant leaves."""
    margin = max(.03, gap)
    occupied, held = {}, {}
    for name, ch in channels.items():
        occupied[name] = ch.model.envelope_pose(ch.scene.case.map_from_world.compose(ch.previous))
        if ch.released:
            held[name] = ch.destinations[ch.control.visit]
    retreats = {k: c.model.envelope_pose(c.model.base(Pose(*c.retreat['bay'])))
                for k,c in channels.items() if getattr(c,'retreat',None)}
    for name in order:
        ch = channels[name]
        ch.reservation_wait = ""
        if ch.released or ch.control.phase != 'ready':
            continue
        if permitted is not None and name not in permitted:
            ch.reservation_wait = "等待补料流程放行"
            continue
        target = ch.destinations[ch.control.visit]
        blockers = sorted({k for boxes in (occupied, held, retreats) for k, box in boxes.items()
                           if k != name and overlap(target, box, margin)})
        if blockers:
            ch.reservation_wait = "工位被占用或已预约 · " + "、".join(blockers)
            continue
        # A final stop must never permanently occupy a later visit of another robot.
        if ch.control.visit == len(ch.destinations)-1:
            later = [k for k, other in channels.items() if k != name and any(
                overlap(target, box, margin) for box in other.destinations[other.control.visit+1:])]
            if later:
                ch.reservation_wait = "终点需留给后续任务 · " + "、".join(later)
                continue
        held[name] = target
        ch.released = True
    if permitted == set():
        return
    if all((c.control.phase == 'ready' and not c.released) or
           (c.control.phase == 'done' and c.control.visit+1 == len(c.destinations))
           for c in channels.values()) and any(not c.released for c in channels.values()):
        pending = ', '.join(f'{n}（{c.reservation_wait}）' for n,c in channels.items() if not c.released)
        raise ValueError(f'工位互相占用，所有未完成车辆均无法发车：{pending}')


def check_arrival(case, world_base, report):
    """Check the local stop before advancing. Independent full trace verification runs at fleet completion."""
    from vehicle_core.model import wrap
    from vehicle_core.workbench import docking_check
    center = case.map_from_world.compose(case.model.center(world_base))
    goal = case.goal
    from vehicle_core.nav_config import arrival_limits
    xy, yaw = arrival_limits() if site_map(case) else (.003, pi/60)
    require(hypot(center.x-goal.x, center.y-goal.y) <= xy and abs(wrap(center.yaw-goal.yaw)) <= yaw,
            f'{case.robot}: patrol stop outside pose tolerance')
    target = case.settings['comparison']['target']
    if 'station_map' in target:
        require(docking_check(target, report)['within_tolerance'], f'{case.robot}: docking gap not confirmed')
