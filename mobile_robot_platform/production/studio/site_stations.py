"""Find free station poses in the eight operator-marked regions of fab_map_true."""
from dataclasses import replace
from math import degrees, hypot, radians

import numpy as np

from vehicle_core.course import FINE_CAPTURE_M, require, turn_space
from vehicle_core.model import Pose, load_model
from vehicle_core.slot import departure, entry, search_free
from vehicle_core.traffic import parked_vehicles
from vehicle_core.workspace_plan import masked_cells
from .passage import Passage
from .projects import SITE
from .site_clearance import machine_gaps, machines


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
    # Upper notch, sloped shoulder, and the aisle parallel to the right edge.
    for group, base in zip('ABC', bases):
        for i, (label, dx, y, yaw) in enumerate((
                ('上方', .2, 11.8, -90), ('右上', 2., 10.7, 160), ('右侧', 1.7, 8.5, 90)), 1):
            # Only A and C have marked shoulders. B has equipment there.
            if group == 'B' and i == 2:
                continue
            yield group, i, label, Pose(round(float(base+dx), 4), y, radians(yaw))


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
    turnable = turn_space(grid, model.base(gate if model.holonomic else end), radius)
    return connected, turnable


def _gate_samples(gate):
    """Six independent offsets about the body centre of the actual, frozen gate."""
    for bias in (Pose(.01, 0, 0), Pose(-.01, 0, 0), Pose(0, .01, 0), Pose(0, -.01, 0),
                 Pose(0, 0, radians(2)), Pose(0, 0, radians(-2))):
        yield gate.compose(bias)


def _gate_clear(grid, model, gate, margin):
    # search_free already certifies the nominal gate at margin + 4 mm.
    return all(grid.footprint_free(p, model, margin) for p in _gate_samples(gate))


def _closest(region, machine, grid, model, margin, passage, find_plan, radius, *, automatic, robust=False):
    """Rank by actual machine distance, then refine within the original annotation."""
    if passage.component is None:
        return None
    best = None
    seen = set()
    # Start on the original 50 mm mesh, then refine translation and yaw.
    for step, n, angle in ((.05, 11, 15), (.01, 5, 5), (.002, 5, 2), (.0005, 4, 1)):
        center = best[1] if best else region
        samples = []
        for i in range(-n, n+1):
            for j in range(-n, n+1):
                x, y = round(center.x+i*step, 6), round(center.y+j*step, 6)
                if hypot(x-region.x, y-region.y) > .55+1e-9:
                    continue
                for delta in (0, -angle, angle):
                    yaw = center.yaw + radians(delta)
                    if abs(yaw-region.yaw) <= radians(15)+1e-9:
                        samples.append((x, y, yaw))
        gaps = machine_gaps(machine, model, samples)
        ranked = []
        for sample, gap in zip(samples, gaps):
            if gap <= margin+.004 or sample in seen:
                continue
            x, y, yaw = sample
            # Ignore sub-micron noise when comparing flat faces.
            score = round(float(gap), 6), hypot(x-region.x, y-region.y)+.005*abs(degrees(yaw-region.yaw))
            if not best or score < best[0]:
                ranked.append((score, sample))
        for score, sample in sorted(ranked):
            seen.add(sample)
            pose = Pose(*sample)
            if passage.blocked(pose) or not grid.footprint_free(pose, model, margin+.004):
                continue
            if automatic and (model.holonomic or robust):
                # When the first 80 mm gate fits, a longer ingress cannot rescue
                # a failed straight sweep. Reject an unturnable first gate before
                # spending time on the complete exit search.
                first = entry(pose, .08)
                reject = ((model.holonomic and not turn_space(grid, model.base(first), radius))
                          or (robust and not _gate_clear(grid, model, first, margin)))
                if reject and grid.footprint_free(first, model, margin+.004):
                    continue
            try:
                plan = find_plan(pose)
            except ValueError:
                continue
            if not all(_checks(model, grid, passage, radius, pose, plan)):
                continue
            if robust and not _gate_clear(grid, model, Pose(*plan['gate']), margin):
                continue
            best = score, pose, plan
            break
        if not best:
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
    if closest:
        margin = max(.1, margin)
    robust = closest and robust
    start = Pose(*draft.start)
    require(not draft.missing_start and grid.footprint_free(start, model, margin),
            '请先放置满足静态净距的起点')
    passage = Passage(grid, model, start, margin)
    radius = max(hypot(abs(x)+margin+.004, abs(y)+margin+.004) for x, y in model.footprint)
    parked = [m.envelope_pose(base) for m, base in parked_vehicles(raw).values()]

    def find_plan(pose, padding=margin):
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
        proposal = _closest(*args, automatic=automatic)
        if proposal and not _gate_clear(grid, model, Pose(*proposal[1]['gate']), padding):
            proposal = _closest(*args, automatic=automatic, robust=True)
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

    automatic = draft.entry_mm is None and not parked
    rows = []
    for group, number, label, region in _regions(bases):
        machine = equipment[group]
        row = dict(id=f'{group}{number}', group=group, label=label, status='blocked',
                   center=[region.x, region.y, region.yaw], margin_mm=None,
                   machine_gap_mm=None, entry_mm=None, exit_mm=None, turn_deg=None,
                   passage_ok=None, turn_space_ok=None, gate_min_margin_mm=None, gate_reserve_mm=0.,
                   reason='标注范围内未找到满足车体净距及起点连通条件的候选')
        rows.append(row)
        if closest:
            args = region, machine, grid, model, margin, passage, find_plan, radius
            result = _closest(*args, automatic=automatic)
            # Keep a passing optimum even if a coarser parent in its search
            # would have failed the offset test. Only re-search failing gates.
            if robust and result and not _gate_clear(grid, model, Pose(*result[1]['gate']), margin):
                result = _closest(*args, automatic=automatic, robust=True)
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
                    break
                except ValueError as exc:
                    row['reason'] = f'候选进退检查未通过 · {exc}'
            else:
                continue
        center = [pose.x, pose.y, pose.yaw]
        exit_x, exit_y, _ = plan['exit_gate']
        gap = grid.available_margin(pose, model, 2.)
        if closest:
            # The 16-step bisection can undershoot the already checked padding
            # by 0.031 mm. Both values are certified lower bounds.
            gap = max(gap, margin+.004)
        connected, turnable = _checks(model, grid, passage, radius, pose, plan)
        row.update(status='ok', center=center, margin_mm=round(gap*1000, 2),
                   machine_gap_mm=round(float(machine_gaps(machine, model, [center])[0])*1000, 2),
                   entry_mm=round(plan['back_m']*1000), exit_mm=round(hypot(exit_x-pose.x, exit_y-pose.y)*1000),
                   turn_deg=round(degrees(plan['turn_rad'])), passage_ok=connected, turn_space_ok=turnable,
                   reason=f'切入 {plan["back_m"]*1000:.0f} mm，退站扫掠通过')
    left, bottom, right, top = model.envelope
    return dict(clearance_mm=margin*1000, closest=closest, robust=robust, rows=rows,
                envelope_mm=[round((right-left)*1000, 3), round((top-bottom)*1000, 3)],
                turn_check='gate' if model.holonomic else 'departure', turn_radius_mm=round(radius*1000, 3))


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
    parser.add_argument('--reserve-gate', action='store_true', help='use Studio gate reserve and offset checks')
    args = parser.parse_args()
    args.robust |= args.reserve_gate
    with TemporaryDirectory() as tmp:
        store = Projects(Path(tmp), Path(tmp)/'runs', [SITE])
        base = store.template(next(iter(store.sources)))['draft']
        sizes = [args.size] if args.size else [base.size[:2], (740, 460), (950, 600)]
        writer = None
        for name in [args.model] if args.model else models:
            for length, width in sizes:
                draft = base.model_copy(update=dict(model=name, size=(length, width, base.size[2])))
                if not args.csv:
                    result = site_stations(store, draft, closest=args.closest or args.robust,
                                           robust=args.robust, reserve_gate=args.reserve_gate)
                    print(json.dumps(result, ensure_ascii=False))
                    return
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
                                    turn_space_ok=row['turn_space_ok'], passage_ok=row['passage_ok'], reason=row['reason'])
                        if args.robust:
                            item['gate_min_margin_mm'] = row['gate_min_margin_mm']
                        if args.reserve_gate:
                            item.update(mode='studio', gate_reserve_mm=row['gate_reserve_mm'])
                        if writer is None:
                            writer = csv.DictWriter(sys.stdout, fieldnames=list(item))
                            writer.writeheader()
                        writer.writerow(item)


if __name__ == '__main__':
    _main()
