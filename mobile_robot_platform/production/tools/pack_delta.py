"""Copy a production Git delta as numbered text. Python 3.9+ and stdlib lzma.

Sender: python3 -I tools/pack_delta.py --base 85ff83a --target HEAD --output NEW
Receiver: verify the trusted SHA-256 of 00-index.txt before executing it.
Keep numbered parts beside the index OR concatenate them in order into inbox.txt.
Run python3 -I 00-index.txt check, verify-base DIR, apply DIR NEW, verify-target NEW.
Keep the original DIR intact for rollback. Never merge into an existing tree.
"""
import argparse
import base64
from contextlib import contextmanager, nullcontext
from hashlib import sha256
import json
import lzma
import os
from pathlib import Path
import re
import shutil
import stat
import sys
import tempfile
import unicodedata


def require(ok, message):
    if not ok:
        raise ValueError(message)


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), ensure_ascii=True).encode('ascii')


def digest(data):
    return sha256(data).hexdigest()


def safe_names(names):
    """Git names are relative POSIX paths. Reject filesystem aliases before writing."""
    aliases = {}
    for name in names:
        require(isinstance(name, str) and not re.search(r'[\\:\x00-\x1f\x7f]', name),
                f'Unsafe path: {name!r}')
        name.encode('utf-8')
        prefix = ''
        for component in name.split('/'):
            require(component and not component.endswith(('.', ' ')) and component.casefold() != '.git',
                    f'Unsafe path: {name!r}')
            prefix = prefix + '/' + component if prefix else component
            key = unicodedata.normalize('NFC', prefix).casefold()
            require(aliases.setdefault(key, prefix) == prefix, f'Aliased path: {name!r}')
            require(prefix == name or prefix not in names, f'File/directory conflict: {prefix!r}')


def validate_tree(tree):
    require(isinstance(tree, dict), 'Invalid tree')
    safe_names(tree)
    for name, record in tree.items():
        require(isinstance(record, list) and len(record) == 3 and record[0] in ('100644', '100755')
                and type(record[1]) is int and record[1] >= 0 and isinstance(record[2], str)
                and re.fullmatch('[0-9a-f]{64}', record[2]), f'Bad file record: {name!r}')


def new_path(path):
    require(not os.path.lexists(path), f'Refusing to overwrite: {path}')
    return path.parent.resolve(strict=True) / path.name


@contextmanager
def new_tree(path):
    """Publish a verified directory in one rename. Never write into the input."""
    path = new_path(path)
    with tempfile.TemporaryDirectory(dir=path.parent) as tmp:
        stage = Path(tmp) / 'tree'
        stage.mkdir()
        yield stage
        stage.rename(new_path(path))


def transfer(stream, size, output=None):
    checksum = sha256()
    while size:
        block = stream.read(min(size, 1024 * 1024))
        require(block, 'Truncated file data')
        size -= len(block)
        checksum.update(block)
        if output is not None:
            output.write(block)
    return checksum.hexdigest()


def ignored(name, ignore):
    """Paths under an excluded prefix are left out of the manifest and allowed as extras."""
    return any(name == prefix or name.startswith(prefix + '/') for prefix in ignore)


def verify_tree(root, tree, ignore=()):
    """A clean exported subtree only, including unchanged files and executable bits."""
    require(not root.is_symlink() and root.is_dir(), f'Expected a real directory: {root}')
    dirs = {parent.as_posix() for name in tree for parent in Path(name).parents}
    pending, found = [root], set()
    while pending:
        for path in pending.pop().iterdir():
            name = path.relative_to(root).as_posix()
            info = path.lstat()
            if stat.S_ISDIR(info.st_mode):
                if name in dirs:
                    pending.append(path)
                    continue
                require(ignored(name, ignore), f'Unexpected directory: {name}')
                continue
            if name not in tree and ignored(name, ignore):
                continue
            require(stat.S_ISREG(info.st_mode) and name in tree, f'Unexpected file or link: {name}')
            mode, size, checksum = tree[name]
            require(bool(info.st_mode & stat.S_IXUSR) == (mode == '100755'), f'Mode mismatch: {name}')
            with path.open('rb') as src:
                require(info.st_size == size and transfer(src, size) == checksum and not src.read(1),
                        f'File mismatch: {name}')
            found.add(name)
    missing = tree.keys() - found
    if missing:
        raise ValueError('Missing file: ' + min(missing))


def header(bundle, number, count):
    return f'MRP-DELTA-1 {bundle} {number:06d}/{count:06d}\n'.encode('ascii')


def read_part(src, size, name):
    # Only newline transport changes are allowed. Keep numbering and wrapping intact.
    raw = bytearray()
    while len(raw) < size:
        line = src.readline(128)
        require(line, f'Missing or short part: {name}')
        raw.extend(line.removesuffix(b'\n').removesuffix(b'\r') + b'\n')
    require(len(raw) == size, f'Invalid part size: {name}')
    return bytes(raw)


def assemble(folder, index, output):
    parts = index['parts']
    names = [f'part-{i:06d}.txt' for i in range(1, len(parts)+1)]
    inbox = folder / 'inbox.txt'
    files = sorted(p.name for p in folder.glob('part-*.txt'))
    if os.path.lexists(inbox):
        require(not files, 'Use inbox.txt or numbered parts, never both')
        require(stat.S_ISREG(inbox.lstat().st_mode), 'Expected a regular inbox.txt')
    else:
        require(files == names, 'Missing or unexpected parts: ' + ', '.join(sorted(set(names) ^ set(files))))
    text_hash = sha256()
    with (nullcontext() if files else inbox.open('rb')) as combined:
        for i, (name, (size, expected)) in enumerate(zip(names, parts), 1):
            if combined:
                raw = read_part(combined, size, name)
            else:
                require(stat.S_ISREG((folder / name).lstat().st_mode), f'Expected regular file: {name}')
                with (folder / name).open('rb') as src:
                    raw = read_part(src, size, name)
                    require(not src.read(1), f'Extra data: {name}')
            require(raw.startswith(header(index['bundle_sha256'], i, len(parts))),
                    f'Wrong order, release or header: {name}')
            require(digest(raw) == expected, f'SHA-256 mismatch: {name}')
            text_hash.update(raw)
            output.write(base64.b64decode(raw.split(b'\n', 1)[1].replace(b'\n', b''), validate=True))
        require(not combined or not combined.read(1), 'Extra data after last part')
    require(text_hash.hexdigest() == index['text_sha256'], 'Joined text SHA-256 mismatch')


def needs_blob(old, new):
    # Pure mode changes reuse the verified original bytes.
    return old is None or old[1:] != new[1:]


def restore(payload, base, target, source=None, dest=None):
    # Only new/modified contents in sorted order. No archive paths or code execution.
    for name, (mode, size, checksum) in sorted(target.items()):
        changed = needs_blob(base.get(name), target[name])
        if dest is None:
            if changed:
                require(transfer(payload, size) == checksum, f'Bad delta data: {name}')
            continue
        path = dest / name
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open('xb') as out:
            if changed:
                actual = transfer(payload, size, out)
            else:
                with (source / name).open('rb') as old:
                    actual = transfer(old, size, out)
            require(actual == checksum, f'File reconstruction failed: {name}')
        path.chmod(int(mode, 8) & 0o777)
    require(not payload.read(1), 'Unexpected trailing delta data')


def receive(index):
    parser = argparse.ArgumentParser(description='Offline production delta. Use only a trusted index.')
    parser.add_argument('--bundle', type=Path, help='use a previously verified joined XZ instead of parts')
    commands = parser.add_subparsers(dest='action', required=True)
    commands.add_parser('check', help='verify all parts, bundle and changed contents')
    commands.add_parser('join', help='also save the verified binary bundle').add_argument('output', type=Path)
    for cmd in ('verify-base', 'verify-target', 'apply'):
        sub = commands.add_parser(cmd)
        sub.add_argument('directory', type=Path)
        if cmd == 'apply':
            sub.add_argument('output', type=Path)
    args = parser.parse_args()
    folder = Path(__file__).resolve().parent
    with tempfile.TemporaryFile() as bundle:
        if args.bundle:
            require(stat.S_ISREG(args.bundle.lstat().st_mode), 'Expected a regular bundle')
            with args.bundle.open('rb') as src:
                shutil.copyfileobj(src, bundle)
        else:
            assemble(folder, index, bundle)
        bundle.seek(0)
        require(transfer(bundle, index['bundle_bytes']) == index['bundle_sha256'] and not bundle.read(1),
                'Bundle SHA-256 mismatch')
        bundle.seek(0)
        with lzma.LZMAFile(bundle, 'rb') as payload:
            raw = payload.read(index['manifest_bytes'])
            require(digest(raw) == index['manifest_sha256'], 'Manifest SHA-256 mismatch')
            manifest = json.loads(raw)
            require(canonical(manifest) == raw and manifest['release'] == index['release'],
                    'Noncanonical or mismatched release')
            base, target = manifest['base'], manifest['target']
            ignore = tuple(manifest['release'].get('ignore', []))
            validate_tree(base)
            validate_tree(target)
            if args.action == 'apply':
                source = args.directory
                require(source.resolve() not in new_path(args.output).parents, 'Output inside baseline')
                verify_tree(source, base, ignore)
                with new_tree(args.output) as dest:
                    restore(payload, base, target, source, dest)
                    verify_tree(dest, target, ignore)
                    verify_tree(source, base, ignore)
            else:
                restore(payload, base, target)
                if args.action.startswith('verify-'):
                    verify_tree(args.directory, base if args.action == 'verify-base' else target, ignore)
                elif args.action == 'join':
                    bundle.seek(0)
                    with args.output.open('xb') as out:
                        shutil.copyfileobj(bundle, out)
    release = index['release']
    print('OK', args.action, release['base'], '->', release['target'], 'SHA256', index['bundle_sha256'])


def run(function, *args):
    try:
        function(*args)
    except (OSError, ValueError, EOFError, lzma.LZMAError) as error:
        sys.exit(f'Error: {error}')


# Sender only. The offline index contains exactly the tested receiver above.
import subprocess


class Repository:
    def __init__(self, production):
        self.command = ['git', '--no-replace-objects', '-C', str(production.resolve(strict=True))]
        self.env = dict(os.environ, GIT_OPTIONAL_LOCKS='0', GIT_NO_LAZY_FETCH='1')
        for key in ('GIT_DIR', 'GIT_WORK_TREE', 'GIT_COMMON_DIR', 'GIT_INDEX_FILE',
                    'GIT_OBJECT_DIRECTORY', 'GIT_ALTERNATE_OBJECT_DIRECTORIES'):
            self.env.pop(key, None)
        self.prefix = self.git('rev-parse', '--show-prefix').decode().removesuffix('\n').rstrip('/')

    def git(self, *args):
        result = subprocess.run(self.command + list(args), env=self.env, capture_output=True)
        require(not result.returncode, result.stderr.decode(errors='replace').strip() or 'Git command failed')
        return result.stdout

    def revision(self, ref):
        return self.git('rev-parse', '--verify', '--end-of-options', ref+'^{commit}').decode().strip()

    def snapshot(self, commit, originals=None, delta=None, ignore=()):
        # Query immutable trees, never the index, working files, attributes or checkout filters.
        root = commit + ':' + self.prefix if self.prefix else commit + '^{tree}'
        tree_id = self.git('rev-parse', '--verify', root).decode().strip()
        records = {}
        for item in self.git('ls-tree', '-rz', '--full-tree', tree_id).split(b'\0'):
            if not item:
                continue
            meta, name = item.split(b'\t', 1)
            mode, kind, oid = meta.decode().split()
            name = name.decode('utf-8')
            require(kind == 'blob' and mode in ('100644', '100755'), f'Unsupported Git mode {mode}: {name}')
            require(name not in records, f'Duplicate file: {name}')
            records[name] = mode, oid
        records = {name: value for name, value in records.items() if not ignored(name, ignore)}
        safe_names(records)
        tree = {}
        with subprocess.Popen(self.command + ['cat-file', '--batch'], env=self.env,
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE) as git:
            for name, (mode, oid) in sorted(records.items()):
                # Same Git object at the same path, possibly with a mode change.
                # Never send unchanged bytes or spool large unchanged files twice.
                if originals and name in originals and originals[name][0] == oid:
                    tree[name] = [mode, *originals[name][1:]]
                    continue
                git.stdin.write((oid+'\n').encode())
                git.stdin.flush()
                blob, kind, length = git.stdout.readline().decode().split()
                require(blob == oid and kind == 'blob', f'Invalid Git blob: {name}')
                size = int(length)
                checksum = transfer(git.stdout, size, delta)
                tree[name] = [mode, size, checksum]
                require(git.stdout.read(1) == b'\n', f'Invalid Git stream: {name}')
            git.stdin.close()
            require(git.wait() == 0, 'git cat-file failed')
        blobs = {name: (records[name][1], size, checksum) for name, (_, size, checksum) in tree.items()}
        return tree_id, tree, blobs


def write_parts(out, bundle, index, limit):
    # Reserve room for the header and CRLF even if copied by a Windows editor.
    chunk = ((limit - 100) // 122) * 90
    count = (index['bundle_bytes'] + chunk - 1) // chunk
    require(0 < count <= 999999, 'Too many parts')
    bundle.seek(0)
    text_hash = sha256()
    for number in range(1, count+1):
        body = base64.b64encode(bundle.read(chunk))
        part = header(index['bundle_sha256'], number, count)
        part += b''.join(body[i:i+120]+b'\n' for i in range(0, len(body), 120))
        require(len(part) <= limit, 'Part too large')
        text_hash.update(part)
        index['parts'].append([len(part), digest(part)])
        (out / f'part-{number:06d}.txt').write_bytes(part)
    index['text_sha256'] = text_hash.hexdigest()


def build(repo, start, end, out, limit, ignore=()):
    with tempfile.TemporaryFile() as delta, tempfile.TemporaryFile() as bundle:
        base_id, base, originals = repo.snapshot(start, ignore=ignore)
        target_id, target, _ = repo.snapshot(end, originals, delta, ignore)
        release = dict(format='MRP-DELTA-1', subtree=repo.prefix, base=start, target=end,
                       base_tree=base_id, target_tree=target_id)
        if ignore:
            release['ignore'] = sorted(ignore)
        manifest = canonical(dict(release=release, base=base, target=target))
        delta.seek(0)
        with lzma.LZMAFile(bundle, 'wb', preset=6) as archive:
            archive.write(manifest)
            shutil.copyfileobj(delta, archive)
        length = bundle.tell()
        bundle.seek(0)
        index = dict(release=release, bundle_bytes=length, bundle_sha256=transfer(bundle, length),
                     manifest_bytes=len(manifest), manifest_sha256=digest(manifest), parts=[])
        write_parts(out, bundle, index, limit)
    changes = [dict(status='A' if name not in base else 'D' if name not in target else 'M',
                    path=name, before=base.get(name), after=target.get(name))
               for name in sorted(base.keys() | target.keys()) if base.get(name) != target.get(name)]
    (out / 'changes.json').write_text(json.dumps(dict(release=release, changes=changes),
                                      indent=2, ensure_ascii=False)+'\n', encoding='utf-8')
    source, marker, _ = Path(__file__).read_text(encoding='utf-8').partition('# Sender only.')
    require(marker, 'Missing receiver code')
    script = (source + 'INDEX = ' + json.dumps(index, indent=2) + '\n\n'
              + 'if __name__ == "__main__":\n    run(receive, INDEX)\n').encode('ascii')
    require(len(script) <= 512*1024, 'Index over 512 KiB. Use larger parts or split the revision range.')
    (out / '00-index.txt').write_bytes(script)
    sums = ''.join(f'{digest(p.read_bytes())}  {p.name}\n' for p in sorted(out.iterdir()))
    (out / 'SHA256SUMS').write_bytes(sums.encode('ascii'))
    print(repo.prefix, start, '->', end)
    print(len(changes), 'changes,', len(index['parts']), 'parts')
    print('SHA256 index', digest(script))
    print('SHA256 joined text', index['text_sha256'])
    print('SHA256 binary XZ', index['bundle_sha256'])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--production', type=Path, default=Path(__file__).resolve().parents[1],
                        help='checkout directory whose exact Git subtree is used')
    parser.add_argument('--base', required=True)
    parser.add_argument('--target', default='HEAD')
    parser.add_argument('--output', required=True, type=Path, help='new directory outside production')
    parser.add_argument('--part-kib', type=int, default=512)
    parser.add_argument('--exclude', action='append', default=[], metavar='PATH',
                        help='leave a path prefix out of both trees, repeatable (e.g. dist)')
    args = parser.parse_args(argv)
    require(1 <= args.part_kib <= 512, 'Choose 1..512 KiB')
    ignore = []
    for item in args.exclude:
        name = item.rstrip('/')
        require(bool(re.fullmatch(r'[A-Za-z0-9_.-]+(/[A-Za-z0-9_.-]+)*', name))
                and all(part not in ('.', '..', '.git') for part in name.split('/')),
                f'Unsafe exclude path: {item!r}')
        ignore.append(name)
    ignore = tuple(sorted(set(ignore)))
    require(args.production.resolve() not in new_path(args.output).parents, 'Output inside production')
    repo = Repository(args.production)
    start, end = repo.revision(args.base), repo.revision(args.target)
    with new_tree(args.output) as out:
        build(repo, start, end, out, args.part_kib * 1024, ignore)


if __name__ == '__main__':
    run(main)
