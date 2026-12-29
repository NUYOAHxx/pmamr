"""Cross-check published table data. Optionally check local trace file SHA-256."""
import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import json
from pathlib import Path


ROOT = Path(__file__).resolve().parent
PRIOR = ROOT.parent / 'site29'


def read(name):
    with (ROOT / name).open(encoding='utf-8-sig', newline='') as fp:
        return list(csv.DictReader(fp))


def require(condition, context):
    if not condition:
        raise ValueError(f'证据不符 · {context}')


def verify_measurement(row, root, label):
    if row['outcome'] == '未执行':
        require(not any(row[k] for k in ('trace', 'sha256', 'center_mm', 'yaw_deg')), label)
        return
    if row['outcome'] == '通过':
        require(0 <= float(row['center_mm']) <= .01 and 0 <= float(row['yaw_deg']) <= .01
                and float(row['hold_s']) >= .5 and row['readback'] == 'matched'
                and row['precision_passed'] == 'True' and row['exit_code'] == '0'
                and len(row['sha256']) == 64 and float(row['max_gap_ms']) <= 250, label)
    else:
        require(row['outcome'] == '失败' and row['failure'], label)
    if root and row['trace']:
        file = (root / row.get('series', '') / row['trace']).resolve()
        require(root.resolve() in file.parents and hashlib.sha256(file.read_bytes()).hexdigest() == row['sha256'], label)


def check(root):
    old = {(r['batch'], r['station']): r for r in read(PRIOR/'tours.csv') if r['conditions'] == '原位'}
    frozen = json.loads((ROOT/'frozen.json').read_text())
    data = json.loads((ROOT/'index.html').read_text().split('const data=', 1)[1].split('\nconst el=', 1)[0])
    series = read('tours.csv')
    require(len(old) == 384 and len(series) == len(data) == 52, '原任务及另测批数')
    require(Counter(r['series'] for r in series) == dict(reset30=8, rest30=40, axis30=2, final30=2), '批次划分')
    groups = defaultdict(list)
    originals = set()
    for r in read('routes.csv'):
        label = r['series'], r['batch']
        ident = r['batch'], r['station']
        previous = old[ident]
        require(all(r[k] == previous[k] for k in ('key','station','model','planner','controller','visit'))
                and all(abs(float(r[k]) - float(previous[k])) < 1e-11 for k in ('target_x','target_y','target_deg'))
                and r['previous'] == previous['outcome'] and r['previous_stage'] == previous['stage'], ident)
        if r['series'] in ('reset30', 'rest30'):
            require(ident not in originals, ident)
            originals.add(ident)
        verify_measurement(r, root, ident)
        groups[label].append(r)
    require(originals == old.keys() and len(groups) == len(data), '批次覆盖')
    details = [r for rows in groups.values() for r in rows]
    failures = read('failures.csv')
    expected = {(r['series'], r['batch'], r['station'], r['sha256'], r['failure'])
                for r in details if r['outcome'] == '失败'}
    require(len(failures) == len(expected) and expected == {
        (r['series'], r['batch'], r['station'], r['source'], r['failure']) for r in failures
    }, '逐次失败及轨迹摘要')
    reroutes = read('reroutes.csv')
    expected = {(r['series'], r['batch'], r['station'], r['sweep'], r['sha256'])
                for r in details if r['sweep'] in ('reroute', 'rejected')}
    require(len(reroutes) == len(expected) and expected == {
        (r['series'], r['batch'], r['station'], r['status'], r['trace_sha256']) for r in reroutes
    }, '绕行与拒绝记录')
    require(frozen.keys() == {b['key'] for b in series}, '冻结项目键')
    fields = ('station','outcome','failure','pose_source','center_mm','yaw_deg','handoff','hold_s','sweep',
              'axis_steps','previous','previous_stage','nav2','precision','precision_passed')
    for b, display in zip(series, data, strict=True):
        label = b['series'], b['batch']
        rows = groups[label]
        require([int(r['visit']) for r in rows] == list(range(1, 9)), label)
        states = ['通过']*int(b['passed']) + ['失败']*int(b['failed']) + ['未执行']*int(b['unrun'])
        require(int(b['failed']) <= 1 and [r['outcome'] for r in rows] == states, label)
        require(all(b['key'] == r['key'] for r in rows)
                and int(b['baseline']) == sum(r['previous']=='通过' for r in rows), label)
        header = [*label, b['model'], b['planner'], b['controller'], b['direction'], int(b['baseline']), b['key']]
        require(display == header + [[[r[k] for k in fields] for r in rows]], label)
    heart = read('heartbeat.csv')
    original = {(r['key'], f"{r['model']}-{r['planner']}-{r['controller']}-{r['station']}")
                for r in read(PRIOR/'matrix.csv') if r['stage'] == '心跳'}
    require(len(heart) == 47 and {(r['key'], r['task']) for r in heart} == original, '心跳复测覆盖')
    for row in heart:
        verify_measurement(row, root, row['task'])
    parity = read('parity/parity.csv')
    require(len(parity) == 67 and len(read('parity/targets.csv')) == 480
            and all(r['formal_acceptance'] == 'False' for r in parity), '正式签收阻断')
    for r in read('traffic/nav2.csv'):
        if r['phase'] == '通过':
            require(float(r['stop_s']) >= .5 and float(r['center_mm']) <= .01 and float(r['yaw_deg']) <= .01
                    and not r['fleet_failure'] and r['readback'] == 'matched', r['robot'])
    for r in read('fleet/dispatch.csv'):
        if r['event'] == 'confirmation':
            require(r['source'] == 'simulated', r['name'])
        if r['event'] == 'verified' and r['visit'] != '驻车':
            require(float(r['mm']) <= .01 and float(r['deg']) <= .01 and float(r['hold_s']) >= .5
                    and r['readback'] == 'matched', r['name'])
    print('48 批原任务、4 批另测、47 项心跳复测、正式差异与多车指标核对通过')
    print('已核对本地单车轨迹摘要' if root else '未读取本地原始轨迹')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--traces', type=Path)
    check(parser.parse_args().traces)
