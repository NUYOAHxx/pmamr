"""Conservative point-to-point reservations. Only Nav2 executes the legs."""
from math import hypot
from types import SimpleNamespace

from vehicle_core.course import require
from vehicle_core.model import Pose, load_model
from vehicle_core.recovery import distance, validate_bays
from vehicle_core.traffic import schedule, segments_close


def reserve(members, grid, bays):
    cases, jobs, radius = {}, {}, {}
    for i, member in enumerate(members, 1):
        name = f'robot{i:02}'
        model = load_model(member['vehicle'])
        case = cases[name] = SimpleNamespace(model=model, start=Pose(*member['start']),
            goal=Pose(*member['target']), grid=grid, settings=member['settings'])
        require(distance(case.goal, case.start) > 1e-6, f'{name} 起终点重合，不能预约零长度路段')
        jobs[name] = dict(priority=member['priority'], resources=[])
        _, w, h = model.envelope_pose(model.base(case.start))
        radius[name] = hypot(w, h)
    if bays:
        validate_bays({name: bays for name in cases}, cases)
    dependencies = schedule(cases, jobs)
    plan = {name: dict(after=[p+':arrived' for p in prior], bay=None)
            for name, prior in dependencies.items()}
    for loser, prior in dependencies.items():
        for winner in prior:
            first, second = cases[winner], cases[loser]
            margin = max(c.settings['clearance_m']['vehicle'] for c in (first, second))
            width = radius[loser] + radius[winner] + margin
            def blocks(case, point, gap=width):
                return segments_close(case.start, case.goal, point, point, gap)
            if not blocks(first, second.start) and not blocks(second, first.goal):
                continue  # crossing with free staging and parking: serialize by priority
            if not blocks(second, first.start) and not blocks(first, second.goal):
                require(len(cases) == 2, '多车起终点占用冲突，请拆分任务或移动起终点')
                plan[winner]['after'], plan[loser]['after'] = [loser+':arrived'], []
                continue
            require(len(cases) == 2, '多车互锁需要拆分任务，当前仅支持双车退让')
            # Exchange of occupied endpoints: move off the winner's corridor first.
            choices = []
            for xyz in bays:
                bay = Pose(*xyz)
                if blocks(first, bay, width + .1) or min(distance(bay, p) for p in (second.start,second.goal)) < .4:
                    continue
                if (segments_close(second.start, bay, first.start, first.start, width) or
                        segments_close(bay, second.goal, first.goal, first.goal, width)):
                    continue
                choices.append((distance(second.start, bay), xyz))
            require(choices, f'{winner} / {loser} 通道互锁，请在通道外设置可达的退让位')
            plan[loser]['bay'] = list(min(choices)[1])
            plan[winner]['after'] = [loser+':clear']
    return plan
