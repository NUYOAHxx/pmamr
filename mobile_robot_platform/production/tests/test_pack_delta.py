"""Only synthetic Git objects and disposable exports. Never inspect the real HEAD."""
import json
from hashlib import sha256, shake_256
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

if __name__ == '__main__':
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tools import pack_delta as delta


PREFIX = 'mobile_robot_platform/production'
BASE = {
    'same.bin': b'stable\x00\xff',
    'edit': b'old\n',
    'gone': b'delete me',
    'run me.sh': b'#!/bin/sh\n',
    'file': b'a file',
    'dir/leaf': b'a leaf',
    'before': b'renamed',
    '.hidden': b'',
}
TARGET = {
    'same.bin': BASE['same.bin'],
    'edit': b'new\r\nno final newline',
    'run me.sh': BASE['run me.sh'],
    'file/nested': b'new child',
    'dir': b'new file',
    'after': BASE['before'],
    '.hidden': b'',
    'maps/二进制 文件.bin': shake_256(b'fixture').digest(4200),
    'empty': b'',
}


def snapshot(root):
    return {p.relative_to(root).as_posix(): (p.read_bytes(), bool(p.stat().st_mode & 0o100))
            for p in root.rglob('*') if p.is_file()}


class DeltaTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()
        self.repo = self.root/'fixture'
        self.src = self.repo/PREFIX
        self.src.mkdir(parents=True)
        self.out = self.root/'parts'
        self.clean = self.root/'baseline'
        self.new = self.root/'result'
        self.env = {k: v for k, v in os.environ.items() if not k.startswith('GIT_')}
        self.env.update(HOME=str(self.root), GIT_CONFIG_NOSYSTEM='1', GIT_CONFIG_GLOBAL=os.devnull)
        self.git('init', '-q', '--template=', '-b', 'main')
        self.base = self.import_fixture(BASE)
        self.target = self.import_fixture(TARGET, parent=self.base)
        # Deliberately unrelated to either exported revision.
        (self.src/'edit').write_bytes(b'local edits')
        (self.src/'extra').write_bytes(b'untracked')
        for name, data in BASE.items():
            path = self.clean/name
            path.parent.mkdir(exist_ok=True, parents=True)
            path.write_bytes(data)

    def git(self, *args, data=None):
        return subprocess.run(['git', '-C', self.repo, *args], input=data, env=self.env,
                              capture_output=True, check=True, timeout=15).stdout.strip().decode()

    def import_fixture(self, files, parent=None, mode_overrides=None):
        # Load a small history directly into the temporary repository without
        # staging or checking out anything. The sibling path is outside scope.
        data = b'commit refs/heads/main\ncommitter Test <test@example.org> 1700000000 +0000\ndata 0\n'
        if parent:
            data += f'from {parent}\n'.encode()
        data += b'deleteall\n'
        objects = {PREFIX+'/'+k: v for k, v in files.items()}
        objects[PREFIX+'-other/secret'] = b'outside subtree' if parent else b'old sibling'
        for name, content in objects.items():
            mode = '100755' if parent and name.endswith('run me.sh') else '100644'
            mode = (mode_overrides or {}).get(name, mode)
            data += f'M {mode} inline {name}\ndata {len(content)}\n'.encode()+content+b'\n'
        self.git('fast-import', '--quiet', data=data+b'\ndone\n')
        return self.git('rev-parse', 'HEAD')

    def cli(self, script, *args, ok=True):
        result = subprocess.run([sys.executable, '-B', '-I', script, *args], cwd=self.root, env=self.env,
                                capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode == 0, ok, (result.stdout, result.stderr))
        return result.stdout if ok else result.stderr

    def pack(self, out=None, *args, ok=True):
        return self.cli(delta.__file__, '--production', self.src, '--base', self.base[:8],
                        '--output', out or self.out, *args, ok=ok)

    def receive(self, *args, ok=True):
        return self.cli(self.out/'00-index.txt', *args, ok=ok)

    def parts(self):
        return sorted(self.out.glob('part-*.txt'))

    def test_reconstruct_exact_subtree_and_keep_rollback(self):
        before = snapshot(self.clean)
        log = self.pack()
        self.assertIn(sha256((self.out/'00-index.txt').read_bytes()).hexdigest(), log)
        report = json.loads((self.out/'changes.json').read_bytes())
        self.assertEqual(report['release']['base'], self.base)
        self.assertEqual(report['release']['target'], self.target)
        self.assertEqual(report['release']['subtree'], PREFIX)
        expected = {name: 'D' for name in BASE.keys()-TARGET.keys()}
        expected.update({name: 'A' for name in TARGET.keys()-BASE.keys()})
        expected.update({'edit': 'M', 'run me.sh': 'M'})
        self.assertEqual({r['path']: r['status'] for r in report['changes']}, expected)
        self.receive('check')
        self.receive('verify-base', self.clean)
        self.receive('apply', self.clean, self.new)
        self.receive('verify-target', self.new)
        self.assertEqual(snapshot(self.clean), before)
        self.assertEqual(snapshot(self.new), {k: (v, k == 'run me.sh') for k, v in TARGET.items()})
        self.receive('verify-base', self.new, ok=False)
        self.receive('verify-target', self.clean, ok=False)
        (self.new/'edit').write_bytes(b'local changes')
        self.receive('verify-target', self.new, ok=False)
        self.receive('apply', self.clean, self.new, ok=False)
        self.assertEqual((self.new/'edit').read_bytes(), b'local changes')
        self.receive('verify-base', self.clean)
        self.assertEqual((self.src/'edit').read_bytes(), b'local edits')

    def test_independent_git_archives_and_paste_only_receiver(self):
        self.pack(None, '--part-kib', '1')
        sender = self.out
        self.out = self.root/'offline'
        self.out.mkdir()
        (self.out/'00-index.txt').write_bytes((sender/'00-index.txt').read_bytes())
        parts = sorted(sender.glob('part-*.txt'))
        (self.out/'inbox.txt').write_bytes(b''.join(p.read_bytes() for p in parts))
        for revision, name in [(self.base, 'old'), (self.target, 'expected')]:
            folder = self.root/name
            folder.mkdir()
            archive = self.root/(name+'.tar')
            self.git('archive', '--format=tar', '-o', archive, revision+':'+PREFIX)
            subprocess.run(['tar', '-xf', archive, '-C', folder], check=True, env=self.env, timeout=10)
        # The receiver has no Git, tar or shell on its PATH.
        self.env['PATH'] = ''
        self.receive('check')
        self.receive('verify-base', self.root/'old')
        self.receive('apply', self.root/'old', self.new)
        self.receive('verify-target', self.new)
        self.receive('verify-target', self.root/'expected')
        self.assertEqual(snapshot(self.new), snapshot(self.root/'expected'))
        self.receive('verify-base', self.root/'old')

    def test_source_only_delta_preserves_old_dist_and_checks_similar_names(self):
        self.import_fixture({**TARGET, 'dist/release/part.txt': b'not shipped',
                             'dist-test/case': b'source'}, self.target)
        (self.clean/'dist').mkdir()
        (self.clean/'dist/local.zip').write_bytes(b'keep')
        self.pack(None, '--exclude', 'dist/')
        manifest = json.loads((self.out/'changes.json').read_text())
        self.assertEqual(manifest['release']['ignore'], ['dist'])
        self.assertNotIn('dist/release', json.dumps(manifest))
        self.receive('verify-base', self.clean)
        self.receive('apply', self.clean, self.new)
        self.receive('verify-target', self.new)
        self.assertFalse((self.new/'dist').exists())
        self.assertEqual((self.clean/'dist/local.zip').read_bytes(), b'keep')
        (self.new/'dist-test/case').write_bytes(b'tampered')
        self.receive('verify-target', self.new, ok=False)
        self.receive('verify-base', self.clean)
        for x in ('../dist', '.', '/', '.git', 'dist/../src'):
            self.pack(self.root/'invalid', '--exclude', x, ok=False)

    def test_no_changes_do_not_copy_unchanged_bytes(self):
        blob = shake_256(b'unchanged').digest(200000)
        ref = self.import_fixture({'large': blob}, self.target)
        self.pack(None, '--base', ref)
        self.assertEqual(json.loads((self.out/'changes.json').read_bytes())['changes'], [])
        self.assertLess(sum(f.stat().st_size for f in self.parts()), 1024)
        source = self.root/'large-source'
        source.mkdir()
        (source/'large').write_bytes(blob)
        self.receive('apply', source, self.new)
        self.assertEqual(snapshot(source), snapshot(self.new))

    def test_wrong_overall_digest_and_failed_reconstruction_never_publish(self):
        self.pack()
        index = self.out/'00-index.txt'
        original = index.read_bytes()
        for key in (b'text_sha256', b'manifest_sha256', b'bundle_sha256'):
            marker = b'"'+key+b'": "'
            index.write_bytes(original.replace(marker, marker+b'0'))
            self.receive('apply', self.clean, self.new, ok=False)
            self.assertFalse(self.new.exists())
        index.write_bytes(original)
        # A mismatched per-file digest must fail even after staging some good files.
        import io
        target = {'a': ['100644', 1, sha256(b'a').hexdigest()], 'b': ['100644', 1, '0'*64]}
        with self.assertRaisesRegex(ValueError, 'reconstruction failed'):
            with delta.new_tree(self.new) as stage:
                delta.restore(io.BytesIO(b'ab'), {}, target, self.clean, stage)
        self.assertFalse(self.new.exists())

    def test_inbox_and_joined_bundle_and_actual_limit(self):
        self.import_fixture({'binary': shake_256(b'large').digest(800000)}, parent=self.target)
        log = self.pack()
        files = self.parts()
        self.assertGreater(len(files), 2)
        for line in (self.out/'SHA256SUMS').read_text().splitlines():
            checksum, filename = line.split('  ')
            self.assertEqual(checksum, sha256((self.out/filename).read_bytes()).hexdigest())
        for path in files:
            self.assertLessEqual(len(path.read_bytes().replace(b'\n', b'\r\n')), 512*1024)
            path.read_bytes().decode('ascii')
        text = b''.join(p.read_bytes() for p in files)
        self.assertIn(sha256(text).hexdigest(), log)
        inbox = self.out/'inbox.txt'
        inbox.write_bytes(text.replace(b'\n', b'\r\n').rstrip(b'\r\n'))
        self.receive('check', ok=False)  # two inputs are ambiguous
        for path in files:
            path.unlink()
        bundle = self.root/'delta.xz'
        self.receive('join', bundle)
        self.assertIn(sha256(bundle.read_bytes()).hexdigest(), log)
        self.receive('join', bundle, ok=False)
        inbox.unlink()
        self.receive('--bundle', bundle, 'apply', self.clean, self.new)
        self.assertEqual((self.new/'binary').read_bytes(), shake_256(b'large').digest(800000))
        bundle.write_bytes(bundle.read_bytes()+b'x')
        self.receive('--bundle', bundle, 'check', ok=False)

    def test_reject_corrupt_duplicate_missing_reordered_or_mixed(self):
        self.pack(None, '--part-kib', '1')
        files = self.parts()
        blocks = [p.read_bytes() for p in files]
        self.assertTrue(all(len(b) <= 1024 for b in blocks))
        self.assertGreater(len(blocks), 3)
        files[0].unlink()
        self.receive('apply', self.clean, self.new, ok=False)
        files[0].write_bytes(blocks[1])
        self.receive('check', ok=False)
        for p in files:
            p.unlink()
        alt = self.root/'different'
        self.import_fixture(dict(TARGET, edit=b'different revision'), parent=self.target)
        self.pack(alt, '--part-kib', '1')
        other = (alt/files[0].name).read_bytes()
        data = b''.join(blocks)
        damaged = bytearray(data)
        damaged[200] ^= 1
        for bad in [damaged, data[:-70], data+b'extra', data+blocks[0], b''.join(blocks[1:]),
                    b''.join(blocks[::-1]), blocks[0]+data, other+b''.join(blocks[1:])]:
            (self.out/'inbox.txt').write_bytes(bad)
            self.receive('apply', self.clean, self.new, ok=False)
            self.assertFalse(self.new.exists())
        (self.out/'inbox.txt').write_bytes(data)
        self.receive('check')

    def test_reject_changed_baseline_links_and_output_collisions(self):
        self.pack()
        for name in ('edit', 'same.bin', 'gone', 'after', 'untracked'):
            file = self.clean/name
            file.write_bytes(b'local changes')
            self.receive('apply', self.clean, self.new, ok=False)
            self.assertEqual(file.read_bytes(), b'local changes')
            self.assertFalse(self.new.exists())
            if name in BASE:
                file.write_bytes(BASE[name])
            else:
                file.unlink()
        self.receive('apply', self.clean, self.clean/'inside', ok=False)
        self.new.symlink_to(self.root/'absent')
        self.receive('apply', self.clean, self.new, ok=False)
        self.new.unlink()
        (self.clean/'edit').chmod(0o755)
        self.receive('verify-base', self.clean, ok=False)
        (self.clean/'edit').chmod(0o644)
        (self.clean/'gone').unlink()
        self.receive('verify-base', self.clean, ok=False)
        (self.clean/'gone').write_bytes(BASE['gone'])
        (self.clean/'dir').rename(self.root/'outside')
        (self.clean/'dir').symlink_to(self.root/'outside')
        self.receive('apply', self.clean, self.new, ok=False)
        self.assertFalse(self.new.exists())
        self.assertEqual((self.root/'outside/leaf').read_bytes(), BASE['dir/leaf'])

    def test_invalid_paths_and_git_symlinks_fail_closed(self):
        for path in ('', '.', '..', '/abs', 'a/../escape', 'a//b', './x', 'bad\\name', 'C:/foo',
                     '.git/config', 'a/.GiT/hooks', 'bad\x00path', 'a\nb'):
            with self.subTest(path=path), self.assertRaises(ValueError):
                delta.safe_names({path})
        for names in ({'file', 'file/child'}, {'A/1', 'a/2'}, {'e\u0301', '\u00e9'}):
            with self.assertRaises(ValueError):
                delta.safe_names(names)
        self.import_fixture({'link': b'../outside'}, self.target, {PREFIX+'/link': '120000'})
        self.assertIn('Unsupported Git mode', self.pack(ok=False))
        self.assertFalse(self.out.exists())

    def test_pinned_target_determinism_and_input_guards(self):
        self.pack()
        original = snapshot(self.out)
        self.pack(ok=False)
        self.assertEqual(snapshot(self.out), original)
        self.import_fixture({'changed': b'x'}, self.target)
        other = self.root/'again'
        self.pack(other, '--target', self.target)
        self.assertEqual(snapshot(other), original)
        self.pack(self.src/'nested', ok=False)
        for args in [('--target', 'invalid-id'), ('--part-kib', '0'), ('--part-kib', '513')]:
            self.pack(self.new, *args, ok=False)
            self.assertFalse(self.new.exists())


if __name__ == '__main__':
    unittest.main()
