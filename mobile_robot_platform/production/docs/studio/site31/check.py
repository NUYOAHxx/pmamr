"""Validate frozen report rows and optionally the retained raw GT evidence."""
import argparse
from collections import Counter, defaultdict
import csv
from hashlib import sha256
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent


def rows(name):
    with (HERE/name).open(encoding='utf-8-sig', newline='') as source:
        return list(csv.DictReader(source))


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def verdict(row, root):
    ok = row['outcome'] == '通过'
    assert row['platform_passed'] == str(ok) and len(row['sha256']) == 64
    if ok:
        assert row['readback'] == 'matched' and row['precision_passed'] == 'True'
        assert row['pose_source'] == '精停末帧' and row['exit_code'] == '0'
        assert 0 <= float(row['center_mm']) <= .01 and 0 <= float(row['yaw_deg']) <= .01
        assert float(row['hold_s']) >= .5 and 0 < float(row['max_gap_ms']) <= 250
    if root:
        path = root/row['trace']
        assert path.resolve().is_relative_to(root.resolve()) and digest(path) == row['sha256'], path
        trace = json.loads(path.read_text())
        result = path.with_suffix('.result')
        if 'result_sha256' in row:
            assert digest(result) == row['result_sha256']
        assert json.loads(result.read_text())['passed'] is ok
        assert trace['arrival_contract'] == 'independent-v1' and trace['project_key'] == row['key']
        assert trace['static_clearance_m'] == .1 and trace['longest_step']['gap_ms'] == float(row['max_gap_ms'])
        if ok:
            fine = trace['precision']
            assert not trace['failures'] and fine['passed'] and trace['navigation_readback']['status'] == 'matched'
            assert math.isclose(1000*fine['center_error_m'], float(row['center_mm']), abs_tol=1e-8)
            assert math.isclose(abs(math.degrees(fine['yaw_error_rad'])), float(row['yaw_deg']), abs_tol=1e-8)
            tail = fine['hold_samples']
            assert len(tail) == 31 and fine['hold_s'] >= .5
            assert all(s[0] == tail[0][0]+i and s[1:4] == fine['final_base'] and not any(s[4:])
                       for i,s in enumerate(tail))


def check(root):
    pins = {(r['batch'], r['visit']): r for r in rows('../site30/routes.csv')
            if r['series'] in ('reset30', 'rest30')}
    trips = rows('tours.csv')
    assert len(pins) == 384 and Counter(t['phase'] for t in trips) == {'先导': 3, '首轮': 48, '复测': 16}
    assert len({t['batch'] for t in trips if t['phase']=='首轮'}) == 48
    groups = defaultdict(list)
    detours = set()
    for r in rows('routes.csv'):
        prev = pins[r['batch'], r['visit']]
        assert all(r[k] == prev[k] for k in ('key', 'model', 'station', 'controller', 'planner',
                                             'target_x', 'target_y', 'target_deg'))
        assert r['site30'] == prev['outcome']
        groups[r['series'],r['batch']].append(r)
        if r['outcome'] == '未执行':
            assert not any(r[k] for k in ('trace','sha256','platform_passed','center_mm','yaw_deg'))
            continue
        assert float(r['static_mm']) == 100.
        verdict(r,root)
        if r['sweep'] == '绕行':
            detours.add((r['series'],r['batch'],r['station'],r['sha256']))
        if r['free_stroke'] == 'True' and r['outcome'] == '通过':
            assert r['handoff'] == 'True' and float(r['peak_mm']) <= float(r['start_mm'])+.01
    assert detours == {(r['series'], r['batch'], r['station'], r['trace_sha256']) for r in rows('reroutes.csv')
                       if r['status'] == '绕行' and r['candidate_sha256'] != r['original_sha256']}
    for trip in trips:
        tour = groups.pop((trip['series'], trip['batch']))
        assert [r['visit'] for r in tour] == list('12345678')
        assert all(r['key'] == trip['key'] and r['phase'] == trip['phase'] for r in tour)
        expected = ['通过']*int(trip['passed']) + ['失败']*int(trip['failed']) + ['未执行']*int(trip['unrun'])
        assert [r['outcome'] for r in tour] == expected and int(trip['failed']) <= 1
        rerouted = any(r['sweep']=='绕行' for r in tour)
        assert bool(trip['reroutes']) == rerouted
        assert trip['result'] == ('未完成' if trip['passed'] != '8' else '绕行完成' if rerouted else '原通道完成')
    assert not groups
    prior = sorted(rows('../site30/heartbeat.csv'), key=lambda r: -float(r['gap_ms'] or 0))[:12]
    stress = rows('heartbeat.csv')
    assert {(r['task'],r['key']) for r in stress} == {(r['task'],r['key']) for r in prior}
    assert len(stress) == 12 and len({r['domain'] for r in stress}) == 4
    for r in stress:
        assert float(r['stress_start']) <= int(r['end_unix_ns'])/1e9 <= float(r['stress_end'])
        verdict(r,root)
    fleet = rows('fleet/channel.csv')
    assert len(fleet)==39 and sum(r['status']=='到站' for r in fleet)==25
    for r in fleet:
        if r['status']=='到站':
            assert r['platform_passed']=='True' and r['readback']=='matched'
            assert 0 <= float(r['center_mm']) <= .01 and 0 <= float(r['yaw_deg']) <= .01
            assert float(r['hold_s']) >= .5 and 0 < float(r['max_gap_ms']) <= 250
        else:
            assert r['platform_passed'] != 'True'
        if root:
            path = root/r['batch']/f"leg{int(r['leg']):04d}"/'fleet.json'
            assert path.resolve().is_relative_to(root.resolve()) and digest(path) == r['sha256']
    for label in ('首轮','复测','先导'):
        selected = [t for t in trips if t['phase']==label]
        print(label,dict(Counter(t['result'] for t in selected)))
    print('已核对 67 批、536 站次、12 项带载心跳、39 条追加车队记录。')
    if root:
        print('已比对保留的原始轨迹与结果摘要。')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--traces', type=Path)
    if not __debug__:
        parser.error('校验时不能禁用断言')
    check(parser.parse_args().traces)
