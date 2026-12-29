"""从 production 运行。仅核对现场输入，--regenerate 写入新的临时子目录。"""
import argparse
from collections import Counter
import csv
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile


HERE = Path(__file__).resolve().parent
BASELINE = HERE.parents[1] / 'site30/parity'
POSITIONS = HERE.parents[1] / 'site29/positions.json'
SCRATCH = Path('/tmp/mrp-stage31/parity')
FILES = ('summary.json', 'parity.csv', 'targets.csv', 'nav2.csv', 'contracts.csv')
BASE_HASH = 'b907caa0066f2a15e0da3fc4d82ca17eb248fbab5dbe23b427d15384fc19f9a8'


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def table(folder, name):
    with (folder / name).open(encoding='utf-8', newline='') as file:
        return list(csv.DictReader(file))


def verify(folder, prior):
    rows = table(folder, 'parity.csv')
    summary = json.loads((folder / 'summary.json').read_text(encoding='utf-8'))
    old = json.loads((BASELINE / 'summary.json').read_text(encoding='utf-8'))
    assert len(rows) == len(prior) == 67
    assert summary['counts'] == old['counts'] == dict(cases=67, target_rows=480, fixed_verified_cases=63,
                                                      runnable_cases=0)
    assert summary['status'] == 'blocked' and all(summary[k] is False for k in (
        'runnable', 'authorized', 'formal_acceptance', 'machine_docking_verified', 'node_readback_verified'))
    for k in ('course_sha256', 'map_sha256', 'positions_sha256', 'fleet_scan_fields'):
        assert old[k] == summary[k], k
    assert summary['positions_sha256'] == digest(POSITIONS)
    assert summary['acceptance'] == dict(static_floor_m=.100, planar_precision_mm_deg=[.01, .01],
                                         formal_mm_deg=[.01, .01], planar_hold_s=.5, formal_hold_s=.5,
                                         planar_heartbeat_s=.250, formal_feedback_timeout_s=.75,
                                         formal_heartbeat_250ms_verified=False)
    assert 'heartbeat' in summary['blockers'] and 'heartbeat' in summary['acceptance_only']
    assert summary['drafts'] == dict(old['drafts'], planar_parameters=57, compared=41)
    assert summary['drafts']['matching_parameters'] == 38 and summary['drafts']['blocked_by_intent'] == 57
    for before, after in zip(prior, rows, strict=True):
        expected = dict(before, blocked='heartbeat|' + before['blocked'])
        if before['fixed'] == 'True':
            expected['differences'] = '|'.join(sorted(before['differences'].split('|') + ['heartbeat']))
        if before['controller'] == 'graceful':
            assert not before['planar_yaml_sha256'] and len(after['planar_yaml_sha256']) == 64
            assert not after['formal_yaml_sha256'] and 'controller' in after['formal_run_blockers'].split('|')
            expected['planar_yaml_sha256'] = after['planar_yaml_sha256']
        assert after == expected, (before['case'], [k for k in expected if expected[k] != after[k]])
        assert after['runnable'] == after['formal_acceptance'] == 'False'
    for name in ('targets.csv', 'nav2.csv'):
        assert digest(folder / name) == digest(BASELINE / name), name
    targets = table(folder, 'targets.csv')
    assert len(targets) == 480 and all(float(t['required_mm']) == 100 for t in targets)
    assert sum(t['footprint_ok'] == 'False' for t in targets) == 4
    fields = table(folder, 'nav2.csv')
    assert Counter(f['reason'] for f in fields) == dict(fleet_scans=64, nmpc_handoff=9, dwb_checker=12)
    contracts = table(folder, 'contracts.csv')
    assert Counter(c['comparison'] for c in contracts) == {'参数一致': 39, '差异': 9, '未比较': 16}
    index = {r['case']: r for r in rows}
    assert Counter(c['case'] for c in contracts) == {
        r['case']: 2 if r['case'] == 'fleet' else 1 for r in rows if r['fixed'] == 'True'}
    for c in contracts:
        row = index[c['case']]
        assert (c['comparison'] == '未比较') == (row['controller'] == 'graceful')
        if c['comparison'] == '未比较':
            assert '重采样' in c['blocker'] and not c['formal_checker_m'] and not c['formal_checker_rad']
        else:
            assert not c['blocker']
            assert (c['comparison'] == '参数一致') == ('nav2_parameters' not in row['differences'].split('|'))
        assert [float(c['planar_final_' + k]) for k in ('mm', 'deg')] == (
            [3., 3.] if c['case'] == 'site-point' else [.01, .01])
        assert all(float(c['formal_final_' + k]) == .01 for k in ('mm', 'deg'))
        for scope in ('global', 'local'):
            assert float(c[f'planar_{scope}_padding_m']) == .1
            formal = c[f'formal_{scope}_padding_m']
            assert (not formal) if row['controller'] == 'graceful' else float(formal) == .1
        if row['controller'] == 'nmpc':
            for side, xy, deg in [('planar', .003, 3.), ('formal', .00001, .01)]:
                assert float(c[side+'_checker_m']) == float(c[side+'_terminal_band_m']) == xy
                assert float(c[side+'_checker_rad']) == math.radians(deg)
    print('67 项、57 份草稿、480 行目标、85 条参数差异、64 行车辆参数核对通过。正式签收与运行授权均为 0。')


def check_current_limits():
    """只读当前常量与已保存的校验结果，不重新编译项目或启动工作进程。"""
    from evaluation.verify import arrival_limits as formal_limits
    from studio import planar_evidence
    from studio.preflight import ACCEPTANCE_ONLY
    from tools import planar_field
    from vehicle_core import course, nav_config as nav
    expected = (.00001, math.radians(.01))
    assert nav.arrival_limits() == formal_limits(dict(arrival_criterion=course.ARRIVAL_CRITERION)) == expected
    assert planar_evidence.arrival_limits() == expected
    assert course.SITE_MIN_STATIC_M == planar_field.STANDARD_CLEARANCE_M == planar_evidence.STANDARD_CLEARANCE_M == .1
    assert course.SETTLED_SECONDS == planar_field.PROJECT_HOLD_S == planar_evidence.PROJECT_HOLD_S == .5
    assert planar_field.HEARTBEAT_S == planar_evidence.HEARTBEAT_S == .25
    assert course.FEEDBACK_TIMEOUT == .75 and 'heartbeat' in ACCEPTANCE_ONLY
    probes = table(HERE, 'before-after.csv')
    assert len(probes) == 34 and len({p['测试方法'] for p in probes}) == 7
    assert all(p['afa6b00'] == '漏检' and p['本次'] == '已拦截' for p in probes)
    print('当前精停、停稳和净距常量一致。二维心跳 250 ms，正式反馈超时 750 ms，仍阻止等同签收。')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--regenerate', action='store_true', help='用原始草稿重新生成并逐字节比较')
    parser.add_argument('--draft-root', type=Path, default=Path('/tmp/mrp-site29'))
    args = parser.parse_args()
    if not __debug__:
        parser.error('不能关闭断言')
    assert digest(BASELINE / 'parity.csv') == BASE_HASH
    prior = table(BASELINE, 'parity.csv')
    verify(HERE, prior)
    check_current_limits()
    if not args.regenerate:
        return
    drafts = []
    for row in prior:
        if '/' in row['case']:
            path = args.draft_root / (row['case'] + '.json')
            assert digest(path) == row['input_sha256'], f'原始草稿摘要不符 {path}'
            drafts.append(path)
    assert len(set(drafts)) == len(drafts) == 57
    SCRATCH.mkdir(exist_ok=True, parents=True)
    out = Path(tempfile.mkdtemp(prefix='recheck-', dir=SCRATCH))
    result = subprocess.run([sys.executable, '-B', '-m', 'studio.execution_review', '--compact', '--require-ready',
                             '--positions', POSITIONS, '--out', out, '--draft', *drafts],
                            env=dict(os.environ, TMPDIR=str(SCRATCH)))
    assert result.returncode == 2, '必须明确阻止运行'
    verify(out, prior)
    for name in FILES:
        assert digest(out / name) == digest(HERE / name), name
    print('57 个原始草稿摘要匹配，五份报告逐字节一致。')


if __name__ == '__main__':
    main()
