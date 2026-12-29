"""在两个独立 Python 进程里复核同一批反例。基线只从 Git 读取三个模块，不切换工作树。"""
import csv
from importlib.abc import Loader, MetaPathFinder
from importlib.util import spec_from_file_location
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import unittest


BASE = 'afa6b0022de1f42e85b3cd9a1bb59c0f542e539c'
FOLDER = Path(__file__).resolve().parent
SCRATCH = Path('/tmp/mrp-stage31/parity')


class Baseline(MetaPathFinder, Loader):
    def find_spec(self, name, path, target=None):
        if name in ('studio.execution_review', 'studio.preflight', 'vehicle_core.course'):
            source = Path.cwd() / (name.replace('.', '/') + '.py')
            return spec_from_file_location(name, source, loader=self)
        return None

    def exec_module(self, module):
        path = Path(module.__file__).relative_to(Path.cwd())
        source = subprocess.check_output(['git', '--no-optional-locks', 'show', f'{BASE}:./{path}'])
        exec(compile(source, module.__file__, 'exec'), module.__dict__)


class Results(unittest.TestResult):
    def __init__(self):
        super().__init__()
        self.rows = []

    def addSubTest(self, test, subtest, err):
        super().addSubTest(test, subtest, err)
        self.rows.append((test.id().split('test_execution_review.')[-1], repr(dict(subtest.params)),
                          '漏检' if err else '已拦截'))


def run(baseline):
    if baseline:
        sys.meta_path.insert(0, Baseline())
    from studio.tests.test_execution_review import ExecutionReview, FormalSitePreflight
    checks = {
        ExecutionReview: ['test_rehashed_packet_cannot_drop_precision_or_gates',
                          'test_site_floor_at_planar_compile_including_masked_map_and_fleet',
                          'test_rehashed_motion_and_fleet_scan_contracts_are_independently_checked'],
        FormalSitePreflight: ['test_preview_only_fields_cannot_survive_as_inert_formal_settings',
                              'test_frozen_layer_and_padding_guard_even_when_yaml_generator_drifts',
                              'test_fixed_fleet_cannot_lose_scans_or_add_async_destinations',
                              'test_nmpc_generated_handoff_cannot_replace_a_strict_request'],
    }
    result = Results()
    unittest.TestSuite([cls(name) for cls in checks for name in checks[cls]]).run(result)
    if result.errors or result.skipped or len(result.rows) != 34 or len(result.failures) != (34 if baseline else 0):
        raise RuntimeError((result.errors, result.skipped, result.failures, len(result.rows)))
    print(json.dumps(result.rows, ensure_ascii=False))


def compare():
    SCRATCH.mkdir(exist_ok=True, parents=True)
    def collect(mode):
        return json.loads(subprocess.check_output([sys.executable, '-B', __file__, mode],
                                                  env=dict(os.environ, TMPDIR=str(SCRATCH))))
    output = io.StringIO()
    writer = csv.writer(output, lineterminator='\n')
    writer.writerow(['测试方法', '反例参数', 'afa6b00', '本次'])
    for old, new in zip(collect('before'), collect('after'), strict=True):
        if old[:2] != new[:2] or (old[2], new[2]) != ('漏检', '已拦截'):
            raise RuntimeError((old, new))
        writer.writerow([*old, new[2]])
    return output.getvalue()


if __name__ == '__main__':
    if len(sys.argv) > 1 and sys.argv[1] in ('before', 'after'):
        run(sys.argv[1] == 'before')
    elif compare().encode() != (FOLDER / 'before-after.csv').read_bytes():
        raise RuntimeError('反例结果与交付记录不一致')
    else:
        print('7 个测试方法、34 个反例，基线与本次结果均已复现。')
