"""Verify all site32 frozen tours. Never merge trials, change scores or discard skipped stops."""
import argparse
from collections import Counter
import csv
from hashlib import sha256
import io
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
SERIES = ('mppi32', 'bends32', 'final32', 'warning32')


def table(path):
    with path.open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))


def generate(root):
    old = {(r['batch'], r['station']): r for r in table(HERE.parent/'site31/routes.csv')}
    rows = []
    for series in SERIES:
        for folder in sorted((root/series).iterdir()):
            if not folder.is_dir() or not list(folder.glob('*-draft.json')):
                continue
            data = table(folder/'audit.csv')
            assert len(data) == 8
            incoming = None
            for r in data:
                original = old[folder.name, r['station']]
                assert all(original[k] == r[k] for k in ('key','model','planner','controller','target_x','target_y','target_deg','visit'))
                row = dict(series=series, batch=folder.name, **r)
                row.update(incoming='', brake_steps='', result_sha256='', log_sha256='', warning='',
                           thread_ms='', runnable_wait_ms='', gap_stage='', gap_stage_ms='')
                rows.append(row)
                if not r['trace']:
                    assert r['outcome'] == '未执行'
                    continue
                path = root/series/r['trace']
                row['trace'] = str(path.relative_to(root))
                assert sha256(path.read_bytes()).hexdigest() == r['sha256']
                row['result_sha256'] = sha256(path.with_suffix('.result').read_bytes()).hexdigest()
                result = json.loads(path.with_suffix('.result').read_text())
                assert (result.get('platform_passed') is True) == (r['outcome'] == '通过')
                log = path.with_suffix('.log').read_bytes()
                row['log_sha256'] = sha256(log).hexdigest()
                if 'follow_path: 104' in r['failure']:
                    for message in ('RegulatedPurePursuitController detected collision ahead!',
                                    'Collision detected in trajectory'):
                        if message.encode() in log:
                            row['warning'] = message
                t = json.loads(path.read_text())
                gap = t.get('longest_step') or {}
                if gap.get('gap_ms',0) > 250:
                    stages = gap['stages_ms']
                    stage = max(stages, key=stages.get)
                    row.update(thread_ms=gap['thread_cpu_ms'], runnable_wait_ms=gap['runnable_wait_ms'],
                               gap_stage=stage, gap_stage_ms=stages[stage])
                    assert r['outcome'] == '失败'
                assert t['project_key'] == r['key'] and t['static_clearance_m'] == .1
                assert t['arrival_contract'] == 'independent-v1'
                if incoming is not None:
                    row['incoming'] = '绕行' if incoming['rerouted'] else '原通道'
                    if 'before_centering' in incoming:
                        row['incoming'] += '＋弯道调整'
                else:
                    row['incoming'] = '首段'
                incoming = (t.get('departure_plan') or {}).get('corridor')
                if 'platform_mppi_brake_steps' in t:
                    row['brake_steps'] = sum(t['platform_mppi_brake_steps'].values())
    return rows


def check(rows):
    assert len(rows) == 184
    assert Counter(r['series'] for r in rows) == dict(mppi32=32, bends32=112, final32=32, warning32=8)
    assert {r['batch'] for r in rows} == {r['batch'] for r in table(HERE/'diagnosis/failures.csv')}
    assert len({(r['series'], r['batch'], r['visit']) for r in rows}) == len(rows)
    for series in SERIES:
        group = [r for r in rows if r['series'] == series]
        names = sorted(set(r['batch'] for r in group))
        print(series, len(names), dict(Counter(r['outcome'] for r in group)))
        for name in names:
            batch = [r for r in group if r['batch'] == name]
            assert [int(r['visit']) for r in batch] == list(range(1,9))
            failed = False
            for r in batch:
                assert (r['outcome'] == '未执行') == failed
                if failed:
                    assert not r['trace']
                    continue
                if r['outcome'] == '失败':
                    assert r['failure']
                    failed = True
                    continue
                assert r['outcome'] == '通过' and r['platform_passed'] == 'True'
                assert r['readback'] == 'matched' and float(r['max_gap_ms']) <= 250
                assert 0 <= float(r['center_mm']) <= .01 and abs(float(r['yaw_deg'])) <= .01
                assert float(r['hold_s']) >= .5
            print(name, sum(r['outcome']=='通过' for r in batch),
                  sum(r['incoming'].startswith('绕行') for r in batch),
                  sum('调整' in r['incoming'] for r in batch),
                  next((r['station']+' '+r['failure'][:31] for r in batch if r['outcome']=='失败'), '全程通过'))


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--root', type=Path)
    cli.add_argument('--write', action='store_true')
    args = cli.parse_args()
    if not __debug__ or args.write and not args.root:
        cli.error('Enable assertions and provide --root when writing')
    path = HERE/'routes.csv'
    if args.root:
        rows = generate(args.root)
        check(rows)
        stream = io.StringIO()
        writer = csv.DictWriter(stream, list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
        data = stream.getvalue().encode('utf-8-sig')
        if args.write:
            path.write_bytes(data)
        assert path.read_bytes() == data
    else:
        check(table(path))
