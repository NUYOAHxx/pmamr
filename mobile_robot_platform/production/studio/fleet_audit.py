"""Recheck archived fleet runs and emit one CSV row per vehicle, including failures."""
import argparse
import csv
from itertools import pairwise
import json
from math import degrees
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from zipfile import ZipFile

from .planar import fleet_rows
from .planar_evidence import fleet_samples
from .rehearsal import project_key


def records(archive):
    cases = sorted(n[:-len('/fleet.json')] for n in archive.namelist() if n.endswith('/fleet.json'))
    if not cases or len(set(cases)) != len(cases):
        raise ValueError('Empty or duplicate fleet trials')
    for case in cases:
        payload = json.loads(archive.read(case+'/project.json'))
        key = project_key(payload)
        if payload.get('fleet_protocol') != 2:
            raise ValueError('Expected fleet protocol 2')
        code = int(archive.read(case+'/exit.txt'))
        with TemporaryDirectory() as folder:
            path = Path(folder)/'fleet.json'
            path.write_bytes(archive.read(case+'/fleet.json'))
            rows = fleet_rows(path, code, payload, key)
            traces = json.loads(path.read_bytes())['members']
        for row, trace in zip(rows, traces, strict=True):
            fine = trace.get('precision')
            nav = trace.get('navigation_outcome') or {}
            final = (fine or nav) if row['passed'] else None
            checker = trace['checker']
            frames = fleet_samples(trace)
            routes = row['routes']
            yield dict(case=case, robot=row['robot'], model=trace['model'], planner=trace['planner'],
                       controller=trace['controller'], precision_enabled=payload['precision_stop'],
                       passed=row['passed'], readback=row['readback_status'],
                       checker_mm=round(checker['xy_goal_tolerance']*1000, 6),
                       checker_deg=round(degrees(checker['yaw_goal_tolerance']), 6),
                       nav_center_mm=round(nav['center_error_m']*1000, 8) if nav else '',
                       precision_corrected=fine['corrected'] if fine else '',
                       precision_ticks=len(trace['fleet_precision_samples']),
                       final_center_mm=round(final['center_error_m']*1000, 8) if final else '',
                       final_yaw_deg=round(abs(degrees(final['yaw_error_rad'])), 8) if final else '',
                       hold_s=(fine or trace).get('hold_s', '') if final else '',
                       route_points=sum(r['points'] for r in routes), grants=sum(r['granted_s'] is not None for r in routes),
                       waited_for=' '.join(sorted({b for r in routes for b in r['blockers']})),
                       wait_s=round(sum(r['granted_s']-r['requested_s'] for r in routes if r['granted_s'] is not None), 6),
                       peer_brakes=row['peer_brakes'], max_gap_ms=round(max(b[0]-a[0] for a,b in pairwise(frames))*1000, 3),
                       failure=' | '.join(row['failures']), project_key=key)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archive', type=Path)
    args = parser.parse_args()
    with ZipFile(args.archive) as archive:
        rows = list(records(archive))
    writer = csv.DictWriter(sys.stdout, fieldnames=list(rows[0]), lineterminator='\n')
    writer.writeheader()
    writer.writerows(rows)


if __name__ == '__main__':
    main()
