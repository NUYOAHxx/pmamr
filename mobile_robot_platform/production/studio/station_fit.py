"""Explain FAB docking feasibility without editing the project or weakening clearance."""
from dataclasses import replace
from math import ceil, hypot, radians

from vehicle_core.course import FINE_CAPTURE_M, require
from vehicle_core.model import Pose, load_model
from vehicle_core.nav_config import travel_policy
from vehicle_core.slot import search
from vehicle_core.traffic import overlap
from vehicle_core.workbench import target_center
from vehicle_core.workspace_plan import masked_cells
from . import scenes
from .passage import Passage
from .projects import FAB


def contact(box, solids):
    """Physical plan-view geometry, independent of raster size. Units in metres."""
    center, a, b = box
    for solid in solids:
        pose = Pose(solid.x/1000, solid.y/1000, radians(solid.yaw))
        if solid.round_tip:
            delta = center.inverse().compose(pose)
            hit = hypot(max(0., abs(delta.x)-a), max(0., abs(delta.y)-b)) <= solid.w/2000
        else:
            hit = overlap(box, (pose, solid.w/2000, solid.h/2000))
        if hit:
            return solid.group+'/'+solid.name
    return None


def _inspect(store, draft, model, raw, margin, layout):
    _, _, _, solids, _ = scenes.geometry(layout)
    grid, _ = store.grid(draft.source, layout, image=False)
    if draft.keepouts:
        grid = replace(grid, data=bytes(masked_cells(grid, draft.keepouts)))
    start = Pose(*draft.start)
    start_ok = not draft.missing_start and grid.footprint_free(start, model, margin)
    passage = Passage(grid, model, start, margin) if start_ok else None
    allow_side = travel_policy(model, dict(navigation=dict(planner=draft.planner, controller=draft.controller),
                                          nav_tuning=draft.navigation_options())) != 'no_strafe'
    limit = raw.get('measurement_range_m', 3.)*1000
    specs = scenes.targets(draft.stops, raw, True, layout)
    required = margin + (.003 if draft.entry_mm else 0.)

    def assess(spec, gap, diagnose=False):
        pose = Pose(*target_center(model, dict(spec, gap_mm=gap)))
        item = dict(gap_mm=gap, center=[pose.x, pose.y, pose.yaw])
        if diagnose:
            value = grid.available_margin(pose, model, required)
            item['margin_mm'] = None if value is None else round(value*1000, 2)
        hit = contact(model.envelope_pose(model.base(pose)), solids)
        if hit:
            return dict(item, status='contact', reason=f'该停靠位姿的车体包络与 {hit} 实体相交，请改工位或设备布局')
        if not margin*1000 < gap <= limit:
            return dict(item, status='range', reason=f'目标间距须大于 {margin*1000:g} mm 且不超过 {limit:g} mm')
        if not grid.footprint_free(pose, model, required):
            if not grid.footprint_free(pose, model):
                return dict(item, status='occupied', reason='未外扩时已碰到占用格、禁行区或地图边界')
            extra = '（含切入跟踪余量 3 mm）' if draft.entry_mm else ''
            text = f'栅格可外扩约 {item["margin_mm"]} mm，需 {required*1000:g} mm{extra}' if diagnose else '栅格净距不足'
            return dict(item, status='clearance', reason=text)
        if not start_ok:
            return dict(item, status='start', reason='请先放置起点并确保起点满足静态净距')
        if passage.blocked(pose):
            return dict(item, status='passage', reason=passage.warning())
        if hypot(start.x-pose.x, start.y-pose.y) <= FINE_CAPTURE_M:
            return dict(item, status='distance', reason='起点与停车中心间距须大于 200 mm')
        if draft.entry_mm:
            try:
                entry = search(grid, model, pose, draft.entry_mm/1000, margin, start, FINE_CAPTURE_M,
                               direction=spec.get('turn_direction', 'auto'), allow_side=allow_side)
            except ValueError as exc:
                reason = ('有切入路径，但未找到安全的转向和倒退出站动作' if 'no turn' in str(exc)
                          else '未找到满足净距和运动限制的切入、转向、退站动作')
                return dict(item, status='maneuver', reason=reason, detail=str(exc))
            item['entry'] = entry
        return dict(item, status='ok', reason='停靠与进出扫掠通过' if draft.entry_mm else '停靠静态检查通过，未检查切入和退站')

    rows = []
    for spec in specs:
        if 'station_map' not in spec:
            continue
        gap = spec['gap_mm']
        row = dict(assess(spec, gap, True), id=spec['id'], locked=bool(spec.get('interface')))
        if not row['locked'] and row['status'] not in ('ok', 'start') and start_ok:
            # Avoid assuming monotonicity. Backing off can close the exit on the opposite claw.
            first = max(5*(int(margin*200)+1), 5*ceil((gap-100)/5))
            choices = range(first, int(min(limit, gap+100))+1, 5)
            for candidate in sorted(choices, key=lambda x: (abs(x-gap), -x)):
                if candidate != gap:
                    result = assess(spec, candidate)
                    if result['status'] == 'ok':
                        row['suggestion'] = result
                        break
        rows.append(row)
    require(rows, '请先添加 FAB 机台工位')
    return dict(grid_mm=grid.resolution*1000, start_ok=start_ok, rows=rows)


def review_stations(store, draft):
    draft = draft.model_copy(update={'entry_mm': draft.station_entry_mm()})
    path, raw = store.source(draft.source)
    require(path == FAB and draft.mode == 'single', '仅支持单车 FAB 合成场景的工位几何核对')
    model = load_model(store.vehicle_inputs(draft)[0])
    margin = draft.static_clearance_m
    if margin is None:
        margin = raw.get('clearance_m', {}).get('static', .01)
    result = _inspect(store, draft, model, raw, margin, draft.layout)
    _, a, b = model.envelope_pose(Pose(0., 0., 0.))
    result.update(envelope_mm=[2000*a, 2000*b], clearance_mm=margin*1000,
                  entry_mm=draft.entry_mm, body_mm=[1000*model.length, 1000*model.width])
    def feasible(review):
        return all(row['status']=='ok' or 'suggestion' in row for row in review['rows'])
    # A layout variant moves machine faces. Never propose it for a calibrated interface.
    if (not feasible(result) and result['start_ok'] and not any(r['locked'] for r in result['rows'])
            and all(stop.face for stop in draft.stops)):
        layout = draft.layout or scenes.Layout.model_validate(scenes.scene_info(True, raw, None)['defaults'])
        for delta in (5, 10):
            angle = layout.opening_deg+delta
            if angle > 80:
                break
            candidate = layout.model_copy(update=dict(opening_deg=angle))
            try:
                variant = _inspect(store, draft, model, raw, margin, candidate)
            except ValueError:
                continue
            if feasible(variant):
                result['variant'] = dict(layout=candidate.model_dump(), rows=variant['rows'])
                break
    return result
