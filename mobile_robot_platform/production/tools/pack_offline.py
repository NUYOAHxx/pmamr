"""Build an offline ZIP, a pasteable Python file and resumable text parts."""
import argparse
import base64
from hashlib import sha256
import inspect
import io
import lzma
from pathlib import Path
import zipfile

ROOT = Path(__file__).resolve().parents[1]
LAUNCHER = 'studio/Start Studio.command'
EXECUTABLES = (LAUNCHER, 'start_kit.sh', 'start_station.sh', 'start_studio.sh', 'test.sh')
PATTERNS = (
    *EXECUTABLES[1:], 'studio/requirements.txt','exts/mrp.fullkit/fonts/cjk_region.txt',
    'tools/planar*.py','tools/check_planar.py','tools/drive_response.py','tools/nav2_planar.py','tools/plot_planar.py','tools/check_nav2_jazzy.py','tools/check_studio_nav.py','tools/nav2_defaults.py',
    'tools/compare_nav2_catalog.py','tools/NAV2_JAZZY_CHECK.md','configs/fab-site.course.json',
    'maps/fab_map_true.yaml', 'maps/fab_map_true.pgm',
    'DEPLOY_NAV.md', 'tools/offline_copy.html', 'configs/nmpc-smoke.batch.json',
    'README.md', 'GUIDE.md', 'SITE_SEARCH.md', 'WORKBENCH.md', 'SIM_TO_REAL.md', '.gitignore', 'tools/pack_offline.py', 'tools/check_mount.py',
    'docs/architecture/README.md', 'docs/architecture/trial-summary.csv',
    'docs/plans/2026-12-16-chassis-control-design.md', 'docs/PRODUCTION_WEEKLY.md',
    'docs/plans/2026-12-19-studio-web-control-design.md', 'docs/studio/*.md', 'docs/studio/*.html', 'docs/studio/*.png', 'docs/studio/*-gt25.csv',
    'studio/*.py', 'studio/precision_view.html', 'studio/*.md', 'studio/Start Studio.command', 'studio/.gitignore', 'studio/requirements-dev.txt', 'studio/tests/*.py',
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


def _base32768_alphabets():
    # qntm/base32768 v5.0.1, inclusive BMP ranges in wire order.
    primary = (
        '04a0-04bf 0500-051f 0680-06bf 0760-079f 07c0-07df 1000-101f 10a0-10bf '
        '1100-115f 1180-119f 11e0-123f 1260-127f 12e0-12ff 1320-133f 13a0-13df '
        '1420-165f 16a0-16df 1780-179f 1820-185f 18c0-18df 1980-199f 19e0-19ff '
        '1a20-1a3f 1bc0-1bdf 1c00-1c1f 1d00-1d1f 21e0-21ff 22c0-22df 2340-23df '
        '2400-241f 2500-275f 2780-27bf 2800-297f 29a0-29bf 2a20-2a5f 2a80-2abf '
        '2ae0-2b5f 2c00-2c1f 2c80-2cdf 2d00-2d1f 2d40-2d5f 2ea0-2edf 31c0-31df '
        '3400-4d9f 4dc0-9fbf a000-a47f a4a0-a4bf a500-a5ff a640-a65f a6a0-a6df '
        'a700-a75f a780-a79f a840-a85f'
    )

    def expand(ranges):
        chars = []
        for pair in ranges.split():
            start, end = (int(x, 16) for x in pair.split('-'))
            chars.extend(map(chr, range(start, end + 1)))
        return ''.join(chars)

    return expand(primary), expand('0180-019f 0240-029f')


def b32768encode(data):
    primary, tail = _base32768_alphabets()
    chars = []
    value = bits = 0
    for byte in data:
        value = (value << 8) | byte
        bits += 8
        if bits >= 15:
            bits -= 15
            chars.append(primary[value >> bits])
            value &= (1 << bits) - 1
    if bits:
        alphabet, width = (tail, 7) if bits <= 7 else (primary, 15)
        pad = width - bits
        chars.append(alphabet[(value << pad) | ((1 << pad) - 1)])
    return ''.join(chars)


def b32768decode(text):
    primary, tail = _base32768_alphabets()
    lookup = {char: i for i, char in enumerate(primary + tail)}
    data = bytearray()
    value = bits = 0
    for i, char in enumerate(text):
        n = lookup.get(char)
        if n is None:
            raise ValueError('Invalid Base32768 character')
        width = 15
        if n >= len(primary):
            # A short symbol must finish an actual byte, never just add padding.
            if i != len(text) - 1 or not bits:
                raise ValueError('Invalid Base32768 tail')
            n -= len(primary)
            width = 7
        value = (value << width) | n
        bits += width
        while bits >= 8:
            bits -= 8
            data.append(value >> bits)
            value &= (1 << bits) - 1
    if value != (1 << bits) - 1:
        raise ValueError('Invalid Base32768 padding')
    return bytes(data)


UNPACK = r'''# MRP offline source bundle. Save this whole file as mrp.py.
@ENCODING@# Run: python3 -I mrp.py /path/to/new/production
# This only extracts files. No network, package install or simulation.
import hashlib
import io
import lzma
from pathlib import Path
import sys
import tempfile
import zipfile
@CODEC@


def unpack():
    if len(sys.argv) != 2:
        sys.exit("Usage: python3 -I mrp.py /path/to/new/production")
    dest = Path(sys.argv[1]).expanduser().absolute()
    if dest.exists() or dest.is_symlink():
        sys.exit("Destination exists. Choose a new directory.")
    try:
        payload = @DECODE@
    except ValueError as error:
        sys.exit(f"Invalid copy: {error}")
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
        for name in @EXECUTABLES@:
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


def archive(files, compression, prefix='production'):
    buffer = io.BytesIO()
    with zipfile.ZipFile(buffer, 'w') as output:
        for name, data in sorted(files.items()):
            info = zipfile.ZipInfo(prefix + '/' + name)
            info.create_system = 3
            info.external_attr = (0o100755 if name in EXECUTABLES else 0o100644) << 16
            output.writestr(info, data, compress_type=compression)
    return buffer.getvalue()


def copy_script(files, encoding):
    contents = {k: v for k, v in files.items() if k != 'SHA256SUMS'}
    payload = lzma.compress(archive(contents, zipfile.ZIP_STORED), format=lzma.FORMAT_XZ)
    if encoding == 'base32768':
        text = b32768encode(payload)
        declaration = '# -*- coding: utf-8 -*-\n'
        width = 256  # Keep even three-byte UTF-8 lines below 1 KiB on older Python.
        # Embed the tested decoder itself. The receiving machine needs only Python.
        codec = ('\n\n# Base32768 · 请保持 UTF-8 纯文本\n' + inspect.getsource(_base32768_alphabets)
                 + '\n' + inspect.getsource(b32768decode))
        decode = r'b32768decode(DATA.replace("\n", ""))'
    elif encoding == 'base85':
        text = base64.b85encode(payload).decode('ascii')
        declaration = ''
        width = 512
        codec = 'import base64'
        decode = 'base64.b85decode("".join(DATA.split()))'
    else:
        raise ValueError('Unknown copy encoding: ' + encoding)
    encoded = '\n'.join(text[i:i+width] for i in range(0, len(text), width))
    script = UNPACK.replace('@ENCODING@', declaration).replace('@CODEC@', codec).replace('@DECODE@', decode)
    script = script.replace('@EXECUTABLES@', ascii(EXECUTABLES)).replace('@DIGEST@', sha256(payload).hexdigest())
    script = script.replace('@MANIFEST@', sha256(files['SHA256SUMS']).hexdigest()).replace('@PAYLOAD@', encoded)
    # Select All in Chromium's plain text viewer omits the last newline.
    return script.rstrip('\n').encode('utf-8') if encoding == 'base32768' else script.encode('ascii')


def restore_parts(parts, total, expected):
    """This function is copied into 00-index.txt. Use only local stdlib imports."""
    import argparse
    from hashlib import sha256
    from pathlib import Path
    import re
    import subprocess
    import sys
    from tempfile import TemporaryDirectory

    parser = argparse.ArgumentParser(description='Verify and join MRP copy parts next to this index.')
    parser.add_argument('--check', action='store_true', help='check only, write nothing')
    parser.add_argument('destination', nargs='?', help='also extract into this new directory')
    args = parser.parse_args()
    if args.check and args.destination:
        parser.error('Do not combine --check with a destination')
    root = Path(__file__).resolve().parent
    wanted = {name: (size, checksum) for name, size, checksum in parts}
    good, bad = {}, set()

    def accept(name, raw):
        if name not in wanted:
            sys.exit('Unknown part: ' + name)
        size, checksum = wanted[name]
        # Some editors convert LF to CRLF or add/drop a final line break.
        # Normalize only transport artifacts and always verify the exact digest.
        data = raw.removeprefix(b'\xef\xbb\xbf').replace(b'\r\n', b'\n')
        if len(data) == size-1:
            data += b'\n'
        if len(data) >= size and not data[size:].strip(b'\n') and sha256(data[:size]).hexdigest() == checksum:
            good[name] = data[:size]
        else:
            bad.add(name)

    for path in sorted(root.glob('part-*.txt')):
        accept(path.name, path.read_bytes())
    inbox = root / 'inbox.txt'
    if inbox.exists():
        raw = inbox.read_bytes().replace(b'\r\n', b'\n')
        markers = list(re.finditer(rb'(?m)^--MRP ([0-9a-f]{64}) (part-[0-9]+\.txt)--\n', raw))
        if not markers and raw.strip():
            sys.exit('No part headers in inbox.txt. Use the copy page or save individual part files.')
        for i, marker in enumerate(markers):
            if marker[1].decode() != expected:
                sys.exit('Mixed releases in inbox.txt. Separate them before retrying.')
            end = markers[i+1].start() if i+1 < len(markers) else len(raw)
            accept(marker[2].decode(), raw[marker.end():end])
    missing = wanted.keys() - good.keys() - bad
    damaged = bad - good.keys()
    if missing or damaged:
        if missing:
            print('Missing:', ', '.join(sorted(missing)), file=sys.stderr)
        if damaged:
            print('Damaged:', ', '.join(sorted(damaged)), file=sys.stderr)
        sys.exit('Append these parts to inbox.txt or replace the named files, then retry.')
    if bad:
        print('Recovered from valid duplicate(s):', ', '.join(sorted(bad)))
    body = b''.join(good[name] for name, _, _ in parts)
    if len(body) != total or sha256(body).hexdigest() != expected:
        sys.exit('Final SHA-256 mismatch. Check the index and release.')
    print('Verified', len(parts), 'parts,', total, 'bytes, SHA-256', expected, flush=True)
    if args.check:
        return
    output = root / 'production-copy.txt'
    if output.exists() or output.is_symlink():
        if output.is_symlink() or not output.is_file() or output.read_bytes() != body:
            sys.exit('Refusing to overwrite ' + str(output))
    else:
        with TemporaryDirectory(dir=root) as tmp:
            staged = Path(tmp) / output.name
            staged.write_bytes(body)
            staged.rename(output)
    print('Ready:', output, flush=True)
    if args.destination:
        sys.exit(subprocess.call([sys.executable, '-I', str(output), args.destination]))


def split_copy(script, part_kib):
    """Cut at LF only. Raw numbered files concatenate to the original Python text."""
    if not 1 <= part_kib <= 1024:
        raise ValueError('Part size must be 1 to 1024 KiB')
    script.decode('utf-8')
    checksum = sha256(script).hexdigest()
    # Reserve room for the browser's optional versioned inbox header and newlines.
    limit = part_kib * 1024 - 128
    files, rows, chunks = {}, [], []
    offset = 0
    while offset < len(script):
        stop = offset + limit
        if stop < len(script):
            stop = script.rfind(b'\n', offset, stop) + 1
            if stop <= offset:
                raise ValueError('A line exceeds the part size. Increase --part-kib.')
        chunks.append(script[offset:stop])
        offset = stop
    width = max(4, len(str(len(chunks))))
    for i, part in enumerate(chunks, 1):
        name = f'part-{i:0{width}d}.txt'
        files[name] = part
        rows.append(f"    ('{name}', {len(part)}, '{sha256(part).hexdigest()}'),")
    guide = """# MRP COPY INDEX v1 - Python 3.9+ / UTF-8 / LF
# Verify this index against the trusted SHA256SUMS before running it.
# Each numbered file is a successive byte range of production-copy.txt.
# Files: put this index and all part-*.txt in one empty directory.
# Clipboard: save this index as 00-index.txt, then append the labeled blocks
# from offline_copy.html to inbox.txt in the same directory. Any order is OK.
# Check: python3 -I 00-index.txt --check
# Repair: append a good copy of each missing or damaged part and check again.
# Join only: python3 -I 00-index.txt
# Join and unpack: python3 -I 00-index.txt ./production
# Verify extracted files: (cd production && sha256sum -c SHA256SUMS)
# Table in join order: filename, UTF-8 bytes, SHA-256 of original fragment.
"""
    if not script.isascii():
        guide += """# 请先核对本索引的 SHA-256，再运行。每片是完整自解包文本中连续的一段。
# 复制页发送的带编号内容可乱序追加到同目录 inbox.txt，缺片或坏片可直接补贴。
# 也可把原始 part-*.txt 按原名放在索引旁。工具按下表顺序合并并核对总摘要。
"""
    index = (guide + f"TOTAL = {len(script)}\nEXPECTED = '{checksum}'\nPARTS = [\n"
             + '\n'.join(rows) + '\n]\n\n\n' + inspect.getsource(restore_parts)
             + "\n\nif __name__ == '__main__':\n    restore_parts(PARTS, TOTAL, EXPECTED)\n")
    files['00-index.txt'] = index.encode('utf-8')
    if len(files['00-index.txt']) > 1024 * 1024:
        raise ValueError('Index exceeds 1 MiB. Increase --part-kib.')
    files['offline_copy.html'] = Path(__file__).with_name('offline_copy.html').read_bytes()
    files['SHA256SUMS'] = ''.join(f'{sha256(data).hexdigest()}  {name}\n'
                                  for name, data in sorted(files.items())).encode('ascii')
    return files


def write_release(folder, files, parts):
    directory = folder / 'production-parts'
    if directory.is_symlink() or folder.is_symlink():
        raise ValueError('Refusing to publish into a symlink')
    if directory.exists():
        extra = {p.name for p in directory.iterdir()} - parts.keys()
        if extra:
            raise ValueError('Existing parts directory has other files. Use a new --output directory.')
    outputs = {directory / name: data for name, data in parts.items()}
    for name, data in files.items():
        outputs[folder / name] = data
        outputs[folder / (name + '.sha256')] = f'{sha256(data).hexdigest()}  {name}\n'.encode('ascii')
    # Inventory is external to the archives to avoid circular size and hash dependencies.
    report = 'path,bytes,sha256\n' + ''.join(
        f'{path.relative_to(folder).as_posix()},{len(data)},{sha256(data).hexdigest()}\n'
        for path, data in sorted(outputs.items()))
    report = report.encode('ascii')
    outputs[folder/'production-files.csv'] = report
    outputs[folder/'production-files.csv.sha256'] = (
        f'{sha256(report).hexdigest()}  production-files.csv\n'.encode('ascii'))
    if any(p.is_symlink() or (p.exists() and not p.is_file()) for p in outputs):
        raise ValueError('Refusing to replace a symlink or non-file')
    directory.mkdir(parents=True, exist_ok=True)
    for path, data in outputs.items():
        path.write_bytes(data)
    for name, data in files.items():
        print(name, len(data), sha256(data).hexdigest())
    print('production-parts:', len(parts)-3, 'parts, index SHA-256', sha256(parts['00-index.txt']).hexdigest())


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--with-web', action='store_true', help='include prebuilt Studio web assets')
    parser.add_argument('--output', type=Path, help='new output directory')
    parser.add_argument('--encoding', choices=('base85', 'base32768'), default='base85',
                        help='copy text format: ASCII base85 (default) or UTF-8 base32768')
    parser.add_argument('--part-kib', type=int, default=512, help='maximum KiB per data part (1-1024, default 512)')
    parser.add_argument('--split-existing', type=Path, help='split a verified production-copy.txt without rebuilding it')
    args = parser.parse_args(argv)
    if not 1 <= args.part_kib <= 1024:
        parser.error('--part-kib must be between 1 and 1024')
    if args.split_existing:
        if not args.output or args.with_web:
            parser.error('--split-existing requires a new --output and cannot use --with-web')
        source = args.split_existing
        script = source.read_bytes()
        digest = sha256(script).hexdigest()
        if (source.with_name(source.name+'.sha256').read_text(encoding='ascii').strip() != f'{digest}  {source.name}'
                or not script.startswith(b'# MRP offline source bundle.') or not script.rstrip(b'\n').endswith(b'# END OF MRP BUNDLE')):
            parser.error('Invalid source bundle or SHA-256 mismatch')
        products = {}
    else:
        files = collect(args.with_web)
        script = copy_script(files, args.encoding)
        products = {'production-offline.zip': archive(files, zipfile.ZIP_DEFLATED), 'production-copy.txt': script}
    parts = split_copy(script, args.part_kib)
    products['production-parts.zip'] = archive(parts, zipfile.ZIP_DEFLATED, 'production-parts')
    folder = args.output or ROOT / 'dist'
    folder.mkdir(parents=True, exist_ok=args.output is None)
    write_release(folder, products, parts)


if __name__ == '__main__':
    main()
