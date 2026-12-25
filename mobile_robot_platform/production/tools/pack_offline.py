"""Build reproducible ZIP and a pasteable Python file, locally and offline."""
import argparse
import base64
from hashlib import sha256
import io
import lzma
from pathlib import Path
import zipfile

ROOT = Path(__file__).resolve().parents[1]
LAUNCHER = 'studio/Start Studio.command'
EXECUTABLES = (LAUNCHER, 'start_kit.sh', 'start_station.sh', 'start_studio.sh')
PATTERNS = (
    'start_kit.sh','start_station.sh','start_studio.sh','studio/requirements.txt','exts/mrp.fullkit/fonts/cjk_region.txt',
    'tools/planar*.py','tools/nav2_planar.py','tools/plot_planar.py','tools/check_nav2_jazzy.py',
    'tools/compare_nav2_catalog.py','tools/NAV2_JAZZY_CHECK.md','configs/fab-site.course.json',
    'DEPLOY_NAV.md',
    'README.md', 'GUIDE.md', 'SITE_SEARCH.md', 'WORKBENCH.md', 'DESIGN.md', 'SIM_TO_REAL.md', 'TONIGHT_REPORT.md', 'PROJECT_REPORT.md', 'DEVELOPMENT_REPORT.md', '.gitignore', 'tools/pack_offline.py', 'tools/check_mount.py',
    'docs/plans/2026-12-16-chassis-control-design.md', 'CHASSIS_DESIGN_AND_CONTROL.md', 'docs/PRODUCTION_WEEKLY.md',
    'docs/plans/2026-12-19-studio-web-control-design.md', 'docs/studio/*.md', 'docs/studio/*.html', 'docs/studio/*.png',
    'studio/*.py', 'studio/*.md', 'studio/Start Studio.command', 'studio/.gitignore', 'studio/requirements-dev.txt', 'studio/tests/*.py',
    'studio/examples/native/amr-spec.json', 'studio/examples/native/drive-test.usda',
    'studio/examples/native/model.urdf', 'studio/examples/native/model.usda',
    'studio/examples/suppliers/*/amr-spec.json',
    'studio/frontend/index.html', 'studio/frontend/package.json', 'studio/frontend/package-lock.json',
    'studio/frontend/tsconfig.json', 'studio/frontend/vite.config.mjs', 'studio/frontend/src/*.tsx',
    'studio/frontend/src/*.ts', 'studio/frontend/src/*.css',
    'tools/sim2real_examples.py', 'tools/stations_from_scene.py', *('scenes/FAB/'+f for f in (
        'FAB.usda','FAB.png','FAB.yaml','course.json','six.json','faces.json','middle.svg','sizes.json','scan.json','plan.svg','fit.csv','layout.json')),
    'configs/*.example.json', 'configs/nav2/*.json', 'configs/nav2/*.xml', 'configs/nav2/*/*.yaml',
    'configs/nav2/lattice/*/output.json',
    'vehicle_core/*.py', 'evaluation/*.py', 'isaac_runtime/*.py', 'tests/test_*.py',
    'exts/mrp.fullkit/config/extension.toml', 'exts/mrp.fullkit/mrp_fullkit/*.py',
    'tests/fixtures/course.unit.json', 'tests/fixtures/map.yaml', 'tests/fixtures/map.pgm',
    'tests/fixtures/parse-only.usda', 'ros2_ws/src/mrp_bringup/package.xml',
    'ros2_ws/src/mrp_terminal/*.xml', 'ros2_ws/src/mrp_terminal/CMakeLists.txt', 'ros2_ws/src/mrp_terminal/*.cpp',
    'ros2_ws/src/mrp_terminal/*.hpp',
    'studio/frontend/scripts/*.mjs',
    'ros2_ws/src/mrp_bringup/setup.py', 'ros2_ws/src/mrp_bringup/setup.cfg',
    'ros2_ws/src/mrp_bringup/launch/*.launch.py', 'ros2_ws/src/mrp_bringup/mrp_bringup/*.py',
    'ros2_ws/src/mrp_bringup/resource/mrp_bringup', 'ros2_ws/src/mrp_bringup/rviz/*.rviz',
)

UNPACK = r'''# MRP offline source bundle. Save this whole file as mrp.py.
# Run: python3 -I mrp.py /path/to/new/production
# This only extracts files. No network, package install or simulation.
import base64
import hashlib
import io
import lzma
from pathlib import Path
import sys
import tempfile
import zipfile


def unpack():
    if len(sys.argv) != 2:
        sys.exit("Usage: python3 -I mrp.py /path/to/new/production")
    dest = Path(sys.argv[1]).expanduser().absolute()
    if dest.exists() or dest.is_symlink():
        sys.exit("Destination exists. Choose a new directory.")
    payload = base64.b85decode("".join(DATA.split()))
    if hashlib.sha256(payload).hexdigest() != EXPECTED:
        sys.exit("Copy incomplete or changed. Copy the entire Raw file again.")
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent) as temp:
        root = Path(temp) / "production"
        with zipfile.ZipFile(io.BytesIO(lzma.decompress(payload))) as archive:
            for item in archive.infolist():
                path = Path(item.filename)
                if path.parts[:1] != ("production",) or ".." in path.parts or len(path.parts) < 2:
                    sys.exit("Invalid bundle entry")
                target = Path(temp) / path
                target.parent.mkdir(parents=True, exist_ok=True)
                with target.open("xb") as output:
                    output.write(archive.read(item))
        names = sorted(path.relative_to(root).as_posix() for path in root.rglob("*") if path.is_file())
        manifest = "".join(hashlib.sha256((root/name).read_bytes()).hexdigest()+"  "+name+"\n" for name in names)
        if hashlib.sha256(manifest.encode()).hexdigest() != MANIFEST:
            sys.exit("Invalid extracted contents")
        for name in ('studio/Start Studio.command', 'start_kit.sh', 'start_station.sh', 'start_studio.sh'):
            if (root/name).is_file():
                (root/name).chmod(0o755)
        (root/"SHA256SUMS").write_bytes(manifest.encode())
        root.rename(dest)
    print("Verified", len(names), "files in", dest)


EXPECTED = "@DIGEST@"
MANIFEST = "@MANIFEST@"
DATA = """
@PAYLOAD@
"""
if __name__ == "__main__":
    unpack()
# END OF MRP BUNDLE
'''


def collect(web=False):
    files = {}
    for pattern in PATTERNS + (('studio/frontend/dist/index.html','studio/frontend/dist/assets/*') if web else ()):
        paths = sorted(ROOT.glob(pattern))
        if not paths:
            raise ValueError('Missing input: ' + pattern)
        for path in paths:
            if path.resolve() != path or not path.is_file():
                raise ValueError('Unexpected input: ' + str(path))
            data = path.read_bytes()
            if any(marker in data for marker in (b'/Vol' + b'umes/', b'/Us' + b'ers/', b'PRIVATE ' + b'KEY-----')):
                raise ValueError('Review local paths or credentials: ' + str(path))
            files[path.relative_to(ROOT).as_posix()] = data
    files['SHA256SUMS'] = ''.join(f'{sha256(data).hexdigest()}  {name}\n'
                                  for name, data in sorted(files.items())).encode()
    return files


def archive(files, compression):
    buffer = io.BytesIO()
    with zipfile.ZipFile(buffer, 'w') as output:
        for name, data in sorted(files.items()):
            info = zipfile.ZipInfo('production/' + name)
            info.create_system = 3
            info.external_attr = (0o100755 if name in EXECUTABLES else 0o100644) << 16
            output.writestr(info, data, compress_type=compression)
    return buffer.getvalue()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--with-web', action='store_true', help='include prebuilt Studio web assets')
    parser.add_argument('--output', type=Path, help='new output directory')
    args = parser.parse_args()
    files = collect(args.with_web)
    payload = lzma.compress(archive({k:v for k,v in files.items() if k != 'SHA256SUMS'}, zipfile.ZIP_STORED))
    text = base64.b85encode(payload).decode('ascii')
    encoded = '\n'.join(text[i:i+512] for i in range(0, len(text), 512))
    script = UNPACK.replace('@DIGEST@', sha256(payload).hexdigest())
    script = script.replace('@MANIFEST@', sha256(files['SHA256SUMS']).hexdigest()).replace('@PAYLOAD@', encoded)
    folder = args.output or ROOT / 'dist'
    folder.mkdir(parents=True, exist_ok=args.output is None)
    for name, data in [('production-offline.zip', archive(files, zipfile.ZIP_DEFLATED)),
                       ('production-copy.txt', script.encode('ascii'))]:
        (folder / name).write_bytes(data)
        digest = sha256(data).hexdigest()
        (folder / (name + '.sha256')).write_text(f'{digest}  {name}\n')
        print(name, len(data), digest)


if __name__ == '__main__':
    main()
