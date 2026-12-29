"""Propose a separate site tour with one narrow section closed to traffic.

Only reacts to a measured mid-route FollowPath failure. The proposal is a
restriction on free space, never a change to an existing station or a relaxation
of the vehicle footprint. The original tour and its results stay untouched.
"""
import argparse
import json
from math import dist, hypot
from pathlib import Path
from tempfile import TemporaryDirectory

from vehicle_core.course import require, turn_space
from vehicle_core.model import Pose
from tools.planar_project import ProjectField
from .projects import Draft, Projects, SITE
from .rehearsal import compile_project
from .site_matrix import audit


def bottleneck(grid, radius, plan, last):
    """Find the least room for a full turn within one swept radius of the stop."""
    def lower_bound(point):
        lo, hi = 0., radius
        for _ in range(10):
            mid = (lo + hi)/2
            if turn_space(grid, Pose(*point, 0.), mid):
                lo = mid
            else:
                hi = mid
        return lo

    nearby = [p for p in plan if dist(last, p) < radius]
    if not nearby or min(dist(last, p) for p in (plan[0], plan[-1])) <= radius:
        return
    gap, xy = min((lower_bound(p), p) for p in nearby)
    if gap + grid.resolution >= radius or gap <= grid.resolution*2:
        return
    half = grid.resolution*2
    return dict(center=xy, turn_radius_m=radius, disk_lower_m=gap,
                avoid=[round(p+s*half, 5) for s in (-1, 1) for p in xy])


def propose(store, draft, folder):
    """Require the failed trip including all previous preplans and physical stops."""
    require(draft.mode == 'single' and draft.route and draft.precision_stop
            and store.sources[draft.source][0] == SITE and draft.layout is None,
            '仅支持现场图的精停巡回')
    view, data, model = compile_project(store, draft)
    rows = list(audit(folder, draft, view['key'], data, model))
    bad = next((r for r in rows if r['outcome'] == '失败'), None)
    require(bad and bad['stage'] == '跟踪' and not bad['precision']
            and bad['pose_source'] == '导航末帧' and bad['readback'] == 'matched',
            '需要已核验的途中跟踪失败轨迹')
    trace = json.loads((folder/Path(bad['trace']).name).read_text())
    field = ProjectField(dict(data, target=trace['destination']), model)
    radius = max(hypot(abs(x)+field.margin, abs(y)+field.margin) for x,y in model.footprint)
    info = bottleneck(field.map, radius, trace['plan'], trace['samples'][-1][1:3])
    require(info, '跟踪末帧附近未发现转向受限的途中路径')
    alt = Draft.model_validate(dict(draft.model_dump(), keepouts=[*draft.keepouts, info['avoid']]))
    new_view, new_data, _ = compile_project(store, alt)
    require(not any(check['status'] == 'error' for check in new_view['preflight'])
            and new_data['entries'] == data['entries'] and new_data['stops'] == data['stops']
            and new_data['settings'] == data['settings'] and new_data['start'] == data['start'],
            '绕行会影响固定目标、进退动作或起点，保留原任务')
    return alt, dict(info, source=view['key'], proposal=new_view['key'], station=bad['station'],
                     failed_trace_sha256=bad['sha256'], verified_route=False)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('draft', type=Path, help='Frozen draft in a studio.site_matrix tour directory')
    cli.add_argument('output', type=Path, help='New trial directory, never a Studio project')
    cli.add_argument('--domain', type=int, help='Run the proposed tour in this isolated ROS domain')
    args = cli.parse_args()
    if args.domain is not None and (args.domain in (87, 98) or not 1 <= args.domain <= 101):
        cli.error('Choose an unused domain 1–101 except 87 and 98')
    with TemporaryDirectory() as tmp:
        store = Projects(Path(tmp), Path(tmp)/'runs', [SITE])
        draft = Draft.model_validate_json(args.draft.read_text())
        proposal, info = propose(store, draft, args.draft.parent)
        args.output.mkdir(parents=True, exist_ok=False)
        (args.output/'proposal.json').write_text(proposal.model_dump_json())
        (args.output/'restriction.json').write_text(json.dumps(info, indent=2))
        if args.domain is not None:
            from .site_matrix import execute, export, BatchCapacity
            _, data, _ = compile_project(store, proposal)
            execute(args.output, proposal, info['proposal'], data, args.domain, BatchCapacity(1))
            _, data, model = compile_project(store, proposal)
            rows = list(audit(args.output, proposal, info['proposal'], data, model))
            export(rows, args.output/'results.csv')
            if not all(r['outcome'] == '通过' for r in rows):
                raise SystemExit('绕行未能完成全部工位，详见 results.csv')


if __name__ == '__main__':
    main()
