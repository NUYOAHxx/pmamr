"""Quick, read-only consistency checks before a Studio 2D experiment.

Run from production with the Studio Python environment. The optional container
check compares files in one Docker round trip. It does not rebuild plugins or
claim that a running node has loaded the same parameters.
"""
import argparse
from hashlib import sha256
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
SOURCES = ('vehicle_core/*.py', 'tools/planar*.py', 'tools/nav2_planar.py', 'tools/drive_response.py',
           'tools/check_nav2_jazzy.py', 'ros2_ws/src/mrp_bringup/mrp_bringup/nav_audit.py',
           'ros2_ws/src/mrp_terminal/*.cpp', 'ros2_ws/src/mrp_terminal/*.hpp',
           'ros2_ws/src/mrp_terminal/*.xml', 'ros2_ws/src/mrp_terminal/CMakeLists.txt',
           'configs/nav2/lattice/*/output.json')
CHECKS = ('studio.tests.test_site_map', 'studio.tests.test_direction', 'studio.tests.test_station_matrix',
          'studio.tests.test_point_matrix', 'studio.tests.test_tuning_lab',
          'studio.tests.test_planar_evidence', 'studio.tests.test_api.ApiTests.test_fab_25mm_point_goals')


def verify_sources(container, root):
    paths = set()
    for pattern in SOURCES:
        matches = list(ROOT.glob(pattern))
        if not matches:
            raise SystemExit(f'Missing local sources for {pattern}')
        paths.update(matches)
    manifest = ''.join(f'{sha256(p.read_bytes()).hexdigest()}  {p.relative_to(ROOT).as_posix()}\n'
                       for p in sorted(paths))
    subprocess.run(['docker', 'exec', '-i', '-w', root, container, 'sha256sum', '--quiet', '--strict', '-c', '-'],
                   input=manifest, text=True, check=True, timeout=30)
    print(f'{len(paths)} source and primitive files match {container}:{root}', flush=True)


def quick_tests():
    # Keep noisy fixture output out of an interactive session. Preserve the entire log on failure.
    with tempfile.NamedTemporaryFile(prefix='mrp-planar-', suffix='.log', delete=False) as log:
        for args in (CHECKS, ('discover', '-s', 'tests', '-p', 'test_drive_response.py'),
                     ('discover', '-s', 'tests', '-p', 'test_nav_editor.py')):
            result = subprocess.run([sys.executable, '-B', '-m', 'unittest', *args], cwd=ROOT,
                                    stdout=log, stderr=subprocess.STDOUT)
            if result.returncode:
                tail = Path(log.name).read_text(errors='replace').splitlines()[-16:]
                print(*tail, sep='\n', file=sys.stderr)
                raise SystemExit(f'Quick check failed. Full log in {log.name}')
    path = Path(log.name)
    summaries = [line for line in path.read_text(errors='replace').splitlines() if line.startswith('Ran ')]
    if len(summaries) != 3 or any(int(s.split()[1]) == 0 for s in summaries):
        raise SystemExit(f'Incomplete test run. Full log in {path}')
    print(*summaries, sep='\n')
    path.unlink()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--container', default=os.environ.get('MRP_PLANAR_CONTAINER'))
    parser.add_argument('--root', default=os.environ.get('MRP_PLANAR_ROOT', '/check'))
    parser.add_argument('--sources-only', action='store_true')
    args = parser.parse_args()
    if args.sources_only and not args.container:
        parser.error('--sources-only requires --container or MRP_PLANAR_CONTAINER')
    started = time.monotonic()
    if args.container:
        try:
            verify_sources(args.container, args.root)
        except (OSError, subprocess.SubprocessError) as error:
            raise SystemExit(f'Container verification failed. {error}') from error
    else:
        print('Local tests only. Container files were not checked.')
    if not args.sources_only:
        quick_tests()
    print(f'Checks completed in {time.monotonic()-started:.2f} s')


if __name__ == '__main__':
    main()
