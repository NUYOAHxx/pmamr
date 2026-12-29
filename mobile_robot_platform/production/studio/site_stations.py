"""Find free station poses in the eight operator-marked regions of fab_map_true."""
from dataclasses import replace
from math import cos, degrees, hypot, radians, sin, sqrt

import numpy as np

from vehicle_core.course import FINE_CAPTURE_M, require, turn_space
from vehicle_core.model import Pose, load_model
from vehicle_core.slot import departure, entry, search_free, turn_clear
from vehicle_core.traffic import parked_vehicles
from vehicle_core.workspace_plan import masked_cells
from .passage import Passage
from .projects import SITE
from .site_clearance import machine_gaps, machine_v_contacts, machines


def _bases(grid):
    # Site-specific search windows, in map metres relative to the equipment
    # bases. Detect the bases BEFORE applying draft keepouts. A changed map
    # must not silently bind the operator's annotations to different machines.
    cells = np.frombuffer(grid.data, dtype=np.uint8).reshape(grid.height, grid.width)
    x, y = grid.coordinates(0., 8.2)
    u, v = grid.coordinates(15., 8.6)
    require(0 <= x < u <= grid.width and 0 <= y < v <= grid.height,
            '现场底座区域超出地图范围，请核对地图原点')
    solid = (cells[y:v, x:u] == 101).all(axis=0)
    edges = np.flatnonzero(np.diff(np.r_[False, solid, False]))
    bases = [(grid.origin[0] + (x + (a+b)/2)*grid.resolution)
             for a, b in edges.reshape(-1, 2) if 2.2 <= (b-a)*grid.resolution <= 2.7]
    require(len(bases) == 3 and all(abs(b - (2.6+5*i)) < .3 for i, b in enumerate(bases)),
            '当前栅格与标注的三组设备不符，请重新核对工位范围')
    return bases


def _regions(bases):
    # Human-calibrated V-dock poses on the A machine. B and C repeat the same
    # relative geometry at their measured five-metre base offsets.
    v_docks = (
        ('右侧', 1.647856, 8.516418, 90.),
        ('右上', 1.881057, 10.502114, 156.35817),
        ('上方', .304106, 11.647107, -148.62708),
    )
    for group, base in zip('ABC', bases):
        for i, (label, dx, y, yaw) in enumerate(v_docks, 1):
            # Only A and C have marked shoulders. B has equipment there.
            if group == 'B' and i == 2:
                continue
            yield group, i, label, Pose(round(float(base+dx), 6), y, radians(yaw))


def _candidates(region, grid, model, margin, passage, stroke):
    # Stay inside the marked neighbourhood. Prefer some room for corrections
    # over a pose right at the clearance limit. Do not lower the required gap.
    step = max(grid.resolution, .05)
    search_radius = .55
    n = int(search_radius / step)
    def ranked():
        for i in range(-n, n+1):
            for j in range(-n, n+1):
                distance = hypot(i, j)*step
                if distance <= search_radius:
                    for angle in (0, -15, 15):
                        pose = Pose(round(region.x+i*step, 5), round(region.y+j*step, 5),
                                    region.yaw+radians(angle))
                        yield distance+abs(angle)*.005, pose

    choices = []
    limit = 12
    radius = max(hypot(abs(x)+margin+.004, abs(y)+margin+.004) for x, y in model.footprint)
    for cost, pose in sorted(ranked(), key=lambda p: p[0]):
        if len(choices) == limit and (False, cost) > choices[-1][0]:
            break
        if passage.blocked(pose) or not grid.footprint_free(pose, model, margin+.004):
            continue
        # Omni controllers can arrive sideways. Rank a gate with room to
        # pivot above a nearer one that fits only at the final heading.
        restricted = model.holonomic and not turn_space(grid, model.base(entry(pose, stroke)), radius)
        for extra in (.125, .075, .025, .004):
            if grid.footprint_free(pose, model, margin+extra):
                cost += 2*(.125-extra)
                break
        choices.append(((restricted, cost), pose))
        choices.sort(key=lambda p: p[0])
        del choices[limit:]
    return [pose for _, pose in choices]


def _checks(model, grid, passage, radius, pose, plan):
    gate = Pose(*plan['gate'])
    _, end = departure(model, Pose(*plan['exit_gate']), plan['turn_rad'])
    connected = passage.component is not None and not any(passage.blocked(p) for p in (pose, gate, end))
    turnable = (turn_space(grid, model.base(end), radius)
                and (not model.holonomic or turn_space(grid, model.base(gate), radius)))
    return connected, turnable


def _gate_samples(gate):
    """Six independent offsets about the body centre of the actual, frozen gate."""
    for bias in (Pose(.01, 0, 0), Pose(-.01, 0, 0), Pose(0, .01, 0), Pose(0, -.01, 0),
                 Pose(0, 0, radians(2)), Pose(0, 0, radians(-2))):
        yield gate.compose(bias)


def _gate_clear(grid, model, gate, margin):
    # search_free already certifies the nominal gate at margin + 4 mm.
    return all(grid.footprint_free(p, model, margin) for p in _gate_samples(gate))


def _exit_filter(grid, model, radius, margin):
    """Necessary condition for automatic straight exits, never a clearance certificate.

    A blocked cell whose centre is within radius minus one cell diagonal
    rules out every pivot centre in the query cell. Use a conservative disk
    mask to skip vehicle_core.slot.search_free calls with no reachable exit.
    """
    h, w, res = grid.height, grid.width, grid.resolution
    free = np.frombuffer(grid.data, dtype=np.uint8).reshape(h, w) == 1
    disk = free.copy()
    r = max(0., radius/res - sqrt(2))
    for dy in range(int(r)+1):
        dx = int(sqrt(r*r-dy*dy))
        if dy >= h or 2*dx >= w:
            break
        # Probe the centre and two extremes of each horizontal chord.
        if dx:
            span = free.copy()
            span[:, dx:] &= free[:, :-dx]
            span[:, :-dx] &= free[:, dx:]
        else:
            span = free
        disk[dy:] &= span[:h-dy]
        disk[:h-dy] &= span[dy:]
    # The first legal automatic gate may be longer than 80 mm.
    distances = np.r_[np.arange(80, 251, 10), np.arange(300, 4001, 50)] / 1000
    turns = np.radians([90, -90, 45, -45, 30, -30])
    length = model.envelope[2] - model.envelope[0]
    offsets = {}

    def possible(pose):
        yaw = pose.yaw
        if yaw not in offsets:
            base = model.base(Pose(0., 0., yaw))
            c, s = np.cos(yaw+turns), np.sin(yaw+turns)
            x = base.x - distances[:, None]*cos(yaw)
            y = base.y - distances[:, None]*sin(yaw)
            # Probe padded corners at the pivot and halfway down the exit.
            # Passing these samples never substitutes for turn_clear.
            probes = [(-length, 0.)]
            for u, v in model.footprint:
                u += margin if u > 0 else -margin
                v += margin if v > 0 else -margin
                probes.extend(((u, v), (u-length/2, v)))
            offsets[yaw] = np.array([((x+c*u-s*v)/res, (y+s*u+c*v)/res)
                                     for u, v in probes]).reshape(len(probes), 2, -1)
        points = offsets[yaw]
        tx, ty = (pose.x-grid.origin[0])/res, (pose.y-grid.origin[1])/res
        i = np.floor(points[0, 0]+tx).astype(int)
        j = np.floor(points[0, 1]+ty).astype(int)
        indices = np.flatnonzero(disk[j.clip(0, h-1), i.clip(0, w-1)])
        if not len(indices):
            return False
        i = np.floor(points[1:, 0, indices]+tx).astype(int)
        j = np.floor(points[1:, 1, indices]+ty).astype(int)
        indices = indices[free[j.clip(0, h-1), i.clip(0, w-1)].all(axis=0)]
        if not len(indices):
            return False
        half = distances[indices[0]//len(turns)]/2
        return grid.footprint_free(entry(pose, half), model, margin+.003, longitudinal=half)
    return possible


def _retreat_reference(region, model, feasible):
    """Sweep backwards first, then forwards, minimising lateral displacement."""
    left, bottom, right, top = model.envelope
    radius = min(2., max(.55, hypot(right-left, top-bottom) + .2))
    step = .05
    n = int(radius / step)
    c, s = cos(region.yaw), sin(region.yaw)
    sides = (0, *(v for i in range(1, n+1) for v in (i, -i)))
    for direction in (1, -1):
        for side in sides:
            for distance in range(0 if direction == 1 else 1, n+1):
                back = direction * distance
                if not 0 < hypot(back, side) <= n:
                    continue
                x = round(region.x - back*step*c - side*step*s, 6)
                y = round(region.y - back*step*s + side*step*c, 6)
                for angle in (0, -2, 2, -5, 5, -10, 10, -15, 15):
                    pose = Pose(x, y, region.yaw + radians(angle))
                    plan = feasible(pose)
                    if plan:
                        return pose, plan
    return None


def _closest(region, machine, grid, model, margin, passage, find_plan, radius, *, automatic, stroke_mm, robust=False):
    """Preserve calibrated heading, then minimise displacement, then V-edge gaps."""
    if passage.component is None:
        return None

    def feasible(pose):
        if passage.blocked(pose) or not grid.footprint_free(pose, model, margin+.004):
            return None
        # Explicit strokes may shrink in 10 mm steps. Reject only when
        # every possible gate lacks the full turning disk.
        if stroke_mm and model.holonomic and not any(
                turn_space(grid, model.base(entry(pose, mm/1000)), radius)
                for mm in range(stroke_mm, 79, -10)):
            return None
        if automatic and (model.holonomic or robust):
            first = entry(pose, .08)
            if grid.footprint_free(first, model, margin+.004):
                if model.holonomic and not turn_space(grid, model.base(first), radius):
                    return None
                if robust and not _gate_clear(grid, model, first, margin):
                    return None
        try:
            plan = find_plan(pose)
        except ValueError:
            return None
        if not all(_checks(model, grid, passage, radius, pose, plan)):
            return None
        if robust and not _gate_clear(grid, model, Pose(*plan['gate']), margin):
            return None
        return plan

    plan = feasible(region)
    if plan:
        return region, plan
    # Larger bodies can outgrow the local 550 mm mesh. Keep every safety
    # check on the expanded search, including both turning disks for omni.
    if model.length > .840 or model.width > .510 or model.payload:
        result = _retreat_reference(region, model, feasible)
        if result:
            return result
    best = None
    seen = {region}
    # Probe a small cross around the reference before the coarse grid. A
    # nearby valid exit can disappear again at a 50 mm displacement.
    for step, n, angle in ((.002, 1, 0), (.05, 11, 15), (.01, 5, 5), (.002, 5, 2), (.0005, 4, 1)):
        center = best[1] if best else region
        ranked = []
        for i in range(-n, n+1):
            for j in range(-n, n+1):
                x, y = round(center.x+i*step, 6), round(center.y+j*step, 6)
                offset = hypot(x-region.x, y-region.y)
                if offset > .55+1e-9:
                    continue
                for delta in ((0, -angle, angle) if angle else (0,)):
                    yaw = center.yaw + radians(delta)
                    error = abs(degrees(yaw-region.yaw))
                    rank = round(error, 6), round(offset, 6)
                    pose = Pose(x, y, yaw)
                    if error <= 15+1e-9 and pose not in seen and (not best or rank < best[0]):
                        ranked.append((rank, pose))
        # Only evaluate the machine contour for tied feasible translations.
        ties = []
        for rank, pose in sorted(ranked, key=lambda item: item[0]):
            if ties and rank != ties[0][0]:
                break
            seen.add(pose)
            plan = feasible(pose)
            if plan:
                ties.append((rank, pose, plan))
        if ties:
            samples = [(p.x, p.y, p.yaw) for _, p, _ in ties]
            contacts = machine_v_contacts(machine, model, samples)
            best = min(zip(ties, contacts), key=lambda item: (max(item[1]), sum(item[1])))[0]
        if not angle and best:
            return best[1:]
        if angle and not best:
            return None
    return best[1:]


def site_stations(store, draft, *, closest=False, robust=False, reserve_gate=False):
    """Return proposals only. Passage is a necessary connectivity check, not a navigation run."""
    path, raw = store.source(draft.source)
    require(path == SITE and draft.mode == 'single' and draft.layout is None,
            '工位搜索仅适用于 fab_map_true 现场单车项目')
    model = load_model(store.vehicle_inputs(draft)[0])
    grid, _ = store.grid(draft.source, image=False)
    bases = _bases(grid)
    equipment = dict(zip('ABC', machines(grid, bases), strict=True))
    if draft.keepouts:
        grid = replace(grid, data=bytes(masked_cells(grid, draft.keepouts)))
    margin = draft.static_clearance_m
    if margin is None:
        margin = raw['clearance_m']['static']
    margin = max(.1, margin)
    robust = closest and robust
    start = Pose(*draft.start)
    require(not draft.missing_start and grid.footprint_free(start, model, margin),
            '请先放置满足静态净距的起点')
    passage = Passage(grid, model, start, margin)
    radius = max(hypot(abs(x)+margin+.004, abs(y)+margin+.004) for x, y in model.footprint)
    parked = [m.envelope_pose(base) for m, base in parked_vehicles(raw).values()]

    automatic = draft.entry_mm is None and not parked
    possible = (_exit_filter(grid, model, radius, margin)
                if automatic and not model.holonomic else None)

    def find_plan(pose, padding=margin):
        if possible and not possible(pose):
            raise ValueError('退站方向缺少转身空间')
        return search_free(grid, model, pose, draft.entry_mm or 250, padding, start,
                           FINE_CAPTURE_M, automatic=draft.entry_mm is None, depart=True,
                           parked=parked, gap=raw['clearance_m']['vehicle'])

    # The controller has to reach the nominal gate before the precision
    # trial starts. A sub-cell gap there can trap a rotating footprint even
    # when the seven stationary samples all fit. Only re-search those gates.
    reserved_passage = None
    def with_room(region, machine):
        nonlocal reserved_passage
        padding = margin + grid.resolution
        if not grid.footprint_free(start, model, padding):
            return None
        if reserved_passage is None:
            reserved_passage = Passage(grid, model, start, padding)
        disk = max(hypot(abs(x)+padding+.004, abs(y)+padding+.004) for x, y in model.footprint)
        args = (region, machine, grid, model, padding, reserved_passage,
                lambda pose: find_plan(pose, padding), disk)
        proposal = _closest(*args, automatic=automatic, stroke_mm=draft.entry_mm)
        if proposal and not _gate_clear(grid, model, Pose(*proposal[1]['gate']), padding):
            proposal = _closest(*args, automatic=automatic, stroke_mm=draft.entry_mm, robust=True)
        if not proposal:
            return None
        # Only the point transfers to the draft. Recompute the actual plan
        # at the project's unchanged clearance, including the exit turn.
        pose = proposal[0]
        try:
            plan = find_plan(pose)
        except ValueError:
            return None
        gate = Pose(*plan['gate'])
        if (grid.footprint_free(gate, model, padding) and _gate_clear(grid, model, gate, margin)
                and all(_checks(model, grid, passage, radius, pose, plan))):
            return pose, plan

    rows = []
    for group, number, label, region in _regions(bases):
        machine = equipment[group]
        row = dict(id=f'{group}{number}', group=group, label=label, status='blocked',
                   center=[region.x, region.y, region.yaw], margin_mm=None,
                   machine_gap_mm=None, entry_mm=None, exit_mm=None, turn_deg=None,
                   passage_ok=None, turn_space_ok=None, turn_sweep_ok=None, gate_min_margin_mm=None, gate_reserve_mm=0.,
                   reason='标注范围内未找到满足车体净距及起点连通条件的候选')
        rows.append(row)
        if closest:
            args = region, machine, grid, model, margin, passage, find_plan, radius
            result = _closest(*args, automatic=automatic, stroke_mm=draft.entry_mm)
            # Keep a passing optimum even if a coarser parent in its search
            # would have failed the offset test. Only re-search failing gates.
            if robust and result and not _gate_clear(grid, model, Pose(*result[1]['gate']), margin):
                result = _closest(*args, automatic=automatic, stroke_mm=draft.entry_mm, robust=True)
            if (reserve_gate and robust and result and not grid.footprint_free(
                    Pose(*result[1]['gate']), model, margin + grid.resolution)):
                result = with_room(region, machine)
                if not result:
                    row['reason'] = '入口余量不足一格，未找到可留出转向余量的近点'
                    continue
                row['gate_reserve_mm'] = round(grid.resolution*1000, 3)
            if not result:
                extra = '入口单项偏差、' if robust else ''
                row['reason'] = f'标注范围内未找到同时满足静态净距、{extra}进退扫掠、转身空间和起点连通条件的候选'
                continue
            pose, plan = result
            if robust:
                gate = Pose(*plan['gate'])
                samples = (gate, *_gate_samples(gate))
                minimum = min(grid.available_margin(p, model, 2.) for p in samples)
                row['gate_min_margin_mm'] = round(max(margin, minimum)*1000, 2)
        else:
            for pose in _candidates(region, grid, model, margin, passage, (draft.entry_mm or 80)/1000):
                try:
                    plan = find_plan(pose)
                    if all(_checks(model, grid, passage, radius, pose, plan)):
                        break
                except ValueError as exc:
                    row['reason'] = f'候选进退检查未通过 · {exc}'
            else:
                if not (model.length > .840 or model.width > .510 or model.payload):
                    continue
                result = _closest(region, machine, grid, model, margin, passage, find_plan, radius,
                                  automatic=automatic, stroke_mm=draft.entry_mm)
                if not result:
                    continue
                pose, plan = result
        center = [pose.x, pose.y, pose.yaw]
        exit_x, exit_y, _ = plan['exit_gate']
        gap = grid.available_margin(pose, model, 2.)
        if closest:
            # The 16-step bisection can undershoot the already checked padding
            # by 0.031 mm. Both values are certified lower bounds.
            gap = max(gap, margin+.004)
        connected, turnable = _checks(model, grid, passage, radius, pose, plan)
        sweep = turn_clear(grid, model, Pose(*plan['exit_gate']), plan['turn_rad'], margin+.004)
        require(connected and turnable and sweep, '工位进退扫掠或转身空间检查未通过')
        row.update(status='ok', turn_sweep_ok=sweep, center=center, margin_mm=round(gap*1000, 2),
                   machine_gap_mm=round(float(machine_gaps(machine, model, [center])[0])*1000, 2),
                   entry_mm=round(plan['back_m']*1000), exit_mm=round(hypot(exit_x-pose.x, exit_y-pose.y)*1000),
                   turn_deg=round(degrees(plan['turn_rad'])), passage_ok=connected, turn_space_ok=turnable,
                   reason=f'切入 {plan["back_m"]*1000:.0f} mm，退站扫掠通过')
    left, bottom, right, top = model.envelope
    return dict(clearance_mm=margin*1000, closest=closest, robust=robust, rows=rows,
                envelope_mm=[round((right-left)*1000, 3), round((top-bottom)*1000, 3)],
                turn_check='gate+departure' if model.holonomic else 'departure', turn_radius_mm=round(radius*1000, 3))


def _main():
    """Offline comparison, using a disposable store and no saved project data."""
    import argparse
    import csv
    import json
    from pathlib import Path
    import sys
    from tempfile import TemporaryDirectory
    from .projects import Projects

    models = ('differential', 'mecanum', 'orthogonal_omni', 'dual_steer')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', choices=models)
    parser.add_argument('--size', type=float, nargs=2, metavar=('LENGTH_MM', 'WIDTH_MM'))
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--closest', action='store_true', help='print closer candidates as JSON')
    modes.add_argument('--csv', action='store_true', help='compare both modes, four chassis and three sizes')
    parser.add_argument('--robust', action='store_true', help='only closest candidates with static gate offsets checked')
    parser.add_argument('--reserve-gate', action='store_true', help='add optional one-cell reserve beyond Studio offset checks')
    args = parser.parse_args()
    args.robust |= args.reserve_gate
    with TemporaryDirectory() as tmp:
        store = Projects(Path(tmp), Path(tmp)/'runs', [SITE])
        base = store.template(next(iter(store.sources)))['draft']
        sizes = [args.size] if args.size else [base.size[:2], (740, 460), (950, 600)]
        writer = None
        grid, _ = store.grid(base.source, image=False)
        bases = _bases(grid)
        refs = {g+str(i): pose for g, i, _, pose in _regions(bases)}
        equipment = dict(zip('ABC', machines(grid, bases), strict=True))
        for name in [args.model] if args.model else models:
            for length, width in sizes:
                draft = base.model_copy(update=dict(model=name, size=(length, width, base.size[2])))
                if not args.csv:
                    result = site_stations(store, draft, closest=args.closest or args.robust,
                                           robust=args.robust, reserve_gate=args.reserve_gate)
                    print(json.dumps(result, ensure_ascii=False))
                    return
                model = load_model(store.vehicle_inputs(draft)[0])
                for closest in ((True,) if args.robust else (False, True)):
                    result = site_stations(store, draft, closest=closest, robust=args.robust,
                                           reserve_gate=args.reserve_gate)
                    clearance = result['clearance_mm']
                    for row in result['rows']:
                        x, y, yaw = row['center'] if row['status'] == 'ok' else (None, None, None)
                        item = dict(model=name, body_length_mm=length, body_width_mm=width,
                                    envelope_length_mm=result['envelope_mm'][0], envelope_width_mm=result['envelope_mm'][1],
                                    mode='robust' if args.robust else 'closest' if closest else 'original',
                                    id=row['id'], group=row['group'],
                                    label=row['label'], status=row['status'], center_x_m=x, center_y_m=y,
                                    yaw_rad=yaw, yaw_deg=round(degrees(yaw), 6) if yaw is not None else None,
                                    machine_gap_mm=row['machine_gap_mm'], margin_mm=row['margin_mm'],
                                    clearance_mm=clearance, target_gate_min_mm=clearance+4, sweep_min_mm=clearance+3,
                                    entry_mm=row['entry_mm'], exit_mm=row['exit_mm'], turn_deg=row['turn_deg'],
                                    turn_check=result['turn_check'], turn_radius_mm=result['turn_radius_mm'],
                                    turn_space_ok=row['turn_space_ok'], turn_sweep_ok=row['turn_sweep_ok'],
                                    passage_ok=row['passage_ok'], reason=row['reason'])
                        ref = refs[row['id']]
                        front, side = (machine_v_contacts(equipment[row['group']], model, [row['center']])[0]
                                       if x is not None else (None, None))
                        item.update(ref_x_m=ref.x, ref_y_m=ref.y, ref_deg=round(degrees(ref.yaw), 6),
                                    shift_mm=round(1000*hypot(x-ref.x, y-ref.y), 3) if x is not None else None,
                                    front_mm=round(front*1000, 3) if front is not None else None,
                                    side_mm=round(side*1000, 3) if side is not None else None)
                        if args.robust:
                            item['gate_min_margin_mm'] = row['gate_min_margin_mm']
                        if args.reserve_gate:
                            item.update(mode='reserve', gate_reserve_mm=row['gate_reserve_mm'])
                        if writer is None:
                            writer = csv.DictWriter(sys.stdout, fieldnames=list(item), lineterminator='\n')
                            writer.writeheader()
                        writer.writerow(item)


if __name__ == '__main__':
    _main()
