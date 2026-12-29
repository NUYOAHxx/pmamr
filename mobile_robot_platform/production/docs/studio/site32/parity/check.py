"""从 production 离线核查。--regenerate 在角色临时目录重编译，不覆写任何历史证据。"""
import argparse
from collections import Counter
import csv
from hashlib import sha256
import json
import math
from pathlib import Path
import tempfile

from studio import execution_review as audit, planar_evidence
from vehicle_core import course, nav_config as nav

HERE = Path(__file__).resolve().parent
BASE = HERE.parents[1] / 'site31/parity'
POSITIONS = HERE.parents[1] / 'site29/positions.json'
ROOT = Path('/tmp/mrp-stage32-parity')
OLD = '79d15c04e224007cd5a8'
FILES = ('parity.csv', 'targets.csv', 'contracts.csv', 'nav2.csv', 'summary.json', 'sources.csv')


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def table(folder, name):
    with (folder / name).open(encoding='utf-8', newline='') as stream:
        return list(csv.DictReader(stream))


def baseline():
    assert digest(BASE / 'parity.csv') == 'ea04b572be47f96279df7807ce081b7f2548715268d23f526048240da64faa57'
    old = json.loads((BASE / 'summary.json').read_text())
    assert old['course_sha256'] == digest(audit.SITE)
    assert old['positions_sha256'] == digest(POSITIONS)
    assets = course.map_assets(course.read_json(audit.SITE), audit.SITE.parent)
    assert old['map_sha256'] == audit.MAP_HASHES == {k: digest(assets[k]) for k in audit.MAP_HASHES}
    assert nav.POINT_ARRIVAL == 'point-1mm-v2'
    assert nav.arrival_limits(nav.POINT_ARRIVAL) == (.001, math.radians(1))
    assert nav.arrival_limits('point-3mm-v1') == (nav.HANDOFF_XY_M, nav.HANDOFF_YAW_RAD) == (.003, math.radians(3))
    assert audit.formal_limits(dict(arrival_criterion=course.ARRIVAL_CRITERION)) == planar_evidence.arrival_limits() == (.00001, math.radians(.01))
    assert course.SITE_MIN_STATIC_M == planar_evidence.STANDARD_CLEARANCE_M == .1
    assert course.SETTLED_SECONDS == planar_evidence.PROJECT_HOLD_S == .5
    assert course.feedback_timeout(course.read_json(audit.SITE)) == planar_evidence.HEARTBEAT_S == .25
    return table(BASE, 'parity.csv')


def generate(prior, drafts):
    ROOT.mkdir(exist_ok=True)
    out = Path(tempfile.mkdtemp(dir=ROOT, prefix='parity-'))
    print(out, flush=True)
    with tempfile.TemporaryDirectory(dir=ROOT) as temp:
        home = Path(temp)
        source, = audit.Projects(home, home / 'runs', [audit.SITE]).sources
        inputs = []
        with (out / 'sources.csv').open('x', newline='') as stream:
            writer = csv.writer(stream, lineterminator='\n')
            writer.writerow(['case', 'original_sha256', 'input_sha256', 'original_source', 'source'])
            for row in prior:
                name = row['case']
                if '/' not in name:
                    continue
                raw = (drafts / (name+'.json')).read_bytes()
                assert sha256(raw).hexdigest() == row['input_sha256'], name
                data = json.loads(raw)
                assert data['mode'] == 'single' and data['source'] == OLD and raw.count(OLD.encode()) == 1
                path = home / (name+'.json')
                path.parent.mkdir(exist_ok=True)
                path.write_bytes(raw.replace(OLD.encode(), source.encode()))
                assert json.loads(path.read_bytes()) == dict(data, source=source)
                inputs.append(str(path))
                writer.writerow([name, row['input_sha256'], digest(path), OLD, source])
        assert len(set(inputs)) == len(inputs) == 57
        assert audit.main(['--compact', '--require-ready', '--out', str(out), '--positions', str(POSITIONS),
                           '--draft', *inputs]) == 2
    return out


def verify(folder, prior):
    rows = table(folder, 'parity.csv')
    summary = json.loads((folder / 'summary.json').read_text())
    old = json.loads((BASE / 'summary.json').read_text())
    for key in ('counts', 'drafts', 'course_sha256', 'map_sha256', 'positions_sha256', 'fleet_scan_fields'):
        assert summary[key] == old[key], key
    assert len(rows) == len(prior) == 67 and summary['status'] == 'blocked'
    assert all(summary[k] is False for k in ('runnable', 'authorized', 'formal_acceptance',
                                             'machine_docking_verified', 'node_readback_verified'))
    assert summary['acceptance'] == dict(old['acceptance'], formal_feedback_timeout_s=.25,
        formal_default_timeout_s=.75, planar_point_profile='point-1mm-v2',
        planar_point_mm_deg=[1., 1.], nmpc_handoff_mm_deg=[3., 3.])
    assert 'heartbeat' in summary['blockers'] and 'heartbeat' in summary['acceptance_only']
    assert digest(folder / 'targets.csv') == digest(BASE / 'targets.csv')
    targets = table(folder, 'targets.csv')
    assert len(targets) == 480 and all(float(r['required_mm']) == 100 for r in targets)
    assert sum(r['footprint_ok'] == 'False' for r in targets) == 4
    sources = {r['case']: r for r in table(folder, 'sources.csv')}
    assert len(sources) == 57
    for before, after in zip(prior, rows, strict=True):
        name = before['case']
        expected = dict(before, differences='|'.join(k for k in before['differences'].split('|') if k != 'heartbeat'))
        if '/' in name:
            source = sources[name]
            assert source['original_sha256'] == before['input_sha256'] and source['original_source'] == OLD
            expected['input_sha256'] = source['input_sha256']
            assert 'post_nav_motion' in after['formal_run_blockers'].split('|')
        if name == 'site-point':
            for key in ('planar_key', 'planar_yaml_sha256'):
                assert len(after[key]) == 64 and before[key] != after[key]
                expected[key] = after[key]
        assert after == expected, (name, [k for k in expected if expected[k] != after[k]])
        assert after['runnable'] == after['formal_acceptance'] == 'False'
    fields = table(folder, 'nav2.csv')
    assert Counter(r['reason'] for r in fields) == dict(fleet_scans=64, nmpc_handoff=9, dwb_checker=12)
    for before, after in zip(table(BASE, 'nav2.csv'), fields, strict=True):
        if before['case'] == 'site-point':
            before['planar'] = str(math.radians(1.) if 'yaw' in before['field'] else .001)
        assert before == after
    contracts = table(folder, 'contracts.csv')
    assert Counter(c['comparison'] for c in contracts) == {'参数一致': 39, '差异': 9, '未比较': 16}
    for c in contracts:
        for unit in ('mm', 'deg'):
            assert float(c['planar_final_'+unit]) == (1. if c['case']=='site-point' else .01)
            assert float(c['formal_final_'+unit]) == float(c['planar_platform_'+unit]) == .01
        for scope in ('local', 'global'):
            assert float(c['planar_'+scope+'_padding_m']) == .1
            formal = c['formal_'+scope+'_padding_m']
            if c['comparison'] == '未比较':
                assert not formal and '重采样' in c['blocker'] and not c['formal_checker_m']
            else:
                assert float(formal) == .1 and not c['blocker']
        if c['planar_terminal_band_m']:
            for side, xy, deg in [('planar', .003, 3.), ('formal', .00001, .01)]:
                assert float(c[side+'_checker_m']) == float(c[side+'_terminal_band_m']) == xy
                assert float(c[side+'_checker_rad']) == math.radians(deg)
    print('67 项、57 份草稿、480 行目标、85 个差异字段核验通过。无运行授权或正式签收。')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--regenerate', action='store_true')
    parser.add_argument('--draft-root', type=Path, default=Path('/tmp/mrp-site29'))
    args = parser.parse_args()
    if not __debug__:
        parser.error('不可禁用断言')
    previous = baseline()
    verify(HERE, previous)
    if args.regenerate:
        out = generate(previous, args.draft_root)
        verify(out, previous)
        for name in FILES:
            assert digest(out / name) == digest(HERE / name), name
        print('同一独立树重编译，六份数据逐字节一致。')
