"""Small offline fixtures. The optional --browser check uses Chromium Headless Shell."""
from contextlib import redirect_stderr, redirect_stdout
from hashlib import sha256, shake_256
import io
import csv
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
import zipfile

if __name__ == '__main__':
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tools import pack_offline as pack


SAMPLE = {'test.sh': b'#!/bin/sh\nexit 0\n', 'maps/样例.bin': shake_256(b'MRP').digest(1200)}


def sample_bundle(root, encoding=None, kib=1):
    # Exercise the real CLI, but never collect files from the working tree.
    source = root / 'fixture'
    for name, data in SAMPLE.items():
        path = source / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
    folder = root / (encoding or 'default')
    args = ['--output', str(folder), '--part-kib', str(kib)]
    if encoding:
        args.extend(['--encoding', encoding])
    with patch.object(pack, 'ROOT', source.resolve()), patch.object(pack, 'PATTERNS', tuple(SAMPLE)):
        with redirect_stdout(io.StringIO()):
            pack.main(args)
    return folder


def extract(script, dest):
    path = dest.parent / 'mrp.py'
    path.write_bytes(script)
    return subprocess.run([sys.executable, '-I', str(path), str(dest)], cwd=dest.parent,
                          capture_output=True, text=True, timeout=180)


def checked_copy(folder):
    def checked(name):
        data = (folder / name).read_bytes()
        expected = (folder / (name + '.sha256')).read_text(encoding='ascii').strip()
        if expected != f'{sha256(data).hexdigest()}  {name}':
            raise ValueError('SHA-256 mismatch: ' + name)
        return data

    checked('production-offline.zip')
    return checked('production-copy.txt')


def verify_extraction(folder, script, dest):
    result = extract(script, dest)
    if result.returncode:
        raise ValueError(result.stderr)
    return verify_tree(folder, dest)


def verify_tree(folder, dest):
    files = {p.relative_to(dest).as_posix(): p for p in dest.rglob('*') if p.is_file()}
    with zipfile.ZipFile(folder / 'production-offline.zip') as archive:
        if sorted('production/' + name for name in files) != sorted(archive.namelist()):
            raise ValueError('ZIP and extracted file lists differ')
        for name, path in files.items():
            if path.read_bytes() != archive.read('production/' + name):
                raise ValueError('ZIP mismatch: ' + name)
    return len(files)


def run_index(directory, *args):
    return subprocess.run([sys.executable, '-I', str(directory/'00-index.txt'), *args],
                          capture_output=True, text=True, timeout=180)


def inbox_block(path, digest):
    return f'\n--MRP {digest} {path.name}--\n'.encode() + path.read_bytes() + b'\n'


class SplitCopy(unittest.TestCase):
    def test_parts_are_utf8_ordered_and_match_zip_and_checksums(self):
        with TemporaryDirectory() as tmp:
            for encoding in ('base85', 'base32768'):
                folder = sample_bundle(Path(tmp), encoding)
                directory = folder/'production-parts'
                original = checked_copy(folder)
                inventory = folder/'production-files.csv'
                with inventory.open(encoding='ascii') as src:
                    for row in csv.DictReader(src):
                        data = (folder/row['path']).read_bytes()
                        self.assertEqual(row['bytes'], str(len(data)))
                        self.assertEqual(row['sha256'], sha256(data).hexdigest())
                self.assertEqual((folder/'production-files.csv.sha256').read_text(),
                                 sha256(inventory.read_bytes()).hexdigest()+'  production-files.csv\n')
                parts = sorted(directory.glob('part-*.txt'))
                self.assertGreater(len(parts), 2)
                self.assertEqual(b''.join(p.read_bytes() for p in parts), original)
                for i, path in enumerate(parts, 1):
                    self.assertEqual(path.name, f'part-{i:04d}.txt')
                    self.assertLessEqual(len(inbox_block(path, sha256(original).hexdigest())), 1024)
                    path.read_bytes().decode('utf-8')
                sums = (directory/'SHA256SUMS').read_text().splitlines()
                self.assertEqual(len(sums), len(parts)+2)
                for line in sums:
                    expected, name = line.split('  ')
                    self.assertEqual(sha256((directory/name).read_bytes()).hexdigest(), expected)
                bundle = folder/'production-parts.zip'
                digest = sha256(bundle.read_bytes()).hexdigest()
                self.assertEqual(bundle.with_suffix('.zip.sha256').read_text(), digest+'  production-parts.zip\n')
                with zipfile.ZipFile(bundle) as z:
                    self.assertEqual(len(z.namelist()), len(parts)+3)
                    for path in directory.iterdir():
                        self.assertEqual(z.read('production-parts/'+path.name), path.read_bytes())
                result = run_index(directory, '--check')
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertFalse((directory/'production-copy.txt').exists())
                result = run_index(directory, folder/'out')
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertEqual((directory/'production-copy.txt').read_bytes(), original)
                self.assertEqual(verify_tree(folder, folder/'out'), len(SAMPLE)+1)
                self.assertNotEqual(run_index(directory, folder/'out').returncode, 0)

    def test_inbox_out_of_order_interrupted_duplicate_and_repair(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            folder = sample_bundle(root, 'base32768')
            directory = folder/'production-parts'
            original = checked_copy(folder)
            digest = sha256(original).hexdigest()
            (root/'00-index.txt').write_bytes((directory/'00-index.txt').read_bytes())
            blocks = [inbox_block(path, digest) for path in sorted(directory.glob('part-*.txt'))]
            inbox = root/'inbox.txt'
            inbox.write_bytes(b''.join(blocks[:1] + blocks[:1] + blocks[3:][::-1] + [blocks[2][:-20]]))
            report = run_index(root, root/'out')
            self.assertIn('Missing: part-0002.txt', report.stderr)
            self.assertIn('Damaged: part-0003.txt', report.stderr)
            self.assertFalse((root/'out').exists())
            self.assertFalse((root/'production-copy.txt').exists())
            data = inbox.read_bytes() + blocks[2] + blocks[1]
            inbox.write_bytes(b'\xef\xbb\xbf' + data.replace(b'\n', b'\r\n'))
            result = run_index(root, root/'out')
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual((root/'production-copy.txt').read_bytes(), original)
            self.assertEqual(verify_tree(folder, root/'out'), len(SAMPLE)+1)
            inbox.write_bytes(data + inbox_block(directory/'part-0001.txt', 'a'*64))
            self.assertIn('Mixed releases', run_index(root, '--check').stderr)

    def test_raw_parts_editor_changes_rejection_and_no_overwrite(self):
        with TemporaryDirectory() as tmp:
            folder = sample_bundle(Path(tmp), 'base32768')
            directory = folder/'production-parts'
            paths = sorted(directory.glob('part-*.txt'))
            for p in paths:
                p.write_bytes(b'\xef\xbb\xbf' + p.read_bytes().rstrip(b'\n').replace(b'\n',b'\r\n'))
            self.assertEqual(run_index(directory, '--check').returncode, 0)
            target = directory/'production-copy.txt'
            target.write_bytes(b'keep')
            self.assertIn('Refusing to overwrite', run_index(directory).stderr)
            self.assertEqual(target.read_bytes(), b'keep')
            paths[0].write_bytes(b'corrupted')
            paths[1].unlink()
            report = run_index(directory, '--check')
            self.assertIn('Damaged: part-0001.txt', report.stderr)
            self.assertIn('Missing: part-0002.txt', report.stderr)
            (directory/'part-9999.txt').write_bytes(b'unknown')
            self.assertIn('Unknown part', run_index(directory).stderr)

    def test_index_rejects_wrong_total_hash(self):
        with TemporaryDirectory() as tmp:
            directory = sample_bundle(Path(tmp), 'base32768')/'production-parts'
            p = directory/'00-index.txt'
            p.write_bytes(p.read_bytes().replace(b"EXPECTED = '", b"EXPECTED = '0"))
            self.assertIn('Final SHA-256 mismatch', run_index(directory).stderr)
            self.assertFalse((directory/'production-copy.txt').exists())

    def test_split_existing_keeps_original_and_rejects_modified_input(self):
        with TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
            root = Path(tmp)
            folder = sample_bundle(root, 'base32768')
            old = checked_copy(folder)
            source = folder/'production-copy.txt'
            args = ['--split-existing', str(source), '--part-kib', '2', '--output']
            pack.main(args+[str(root/'new')])
            directory = root/'new/production-parts'
            self.assertEqual(b''.join(p.read_bytes() for p in sorted(directory.glob('part-*.txt'))), old)
            self.assertEqual(checked_copy(folder), old)
            source.write_bytes(old[:-1])
            with self.assertRaises(SystemExit):
                pack.main(args+[str(root/'bad')])
            self.assertFalse((root/'bad').exists())
            for n in (0,1025):
                with self.assertRaises(ValueError):
                    pack.split_copy(old, n)

    def test_publication_never_truncates_foreign_files(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            parts = pack.split_copy(b'small\n', 1)
            directory = root/'production-parts'
            directory.mkdir()
            old = directory/'part-9999.txt'
            old.write_bytes(b'keep')
            with self.assertRaisesRegex(ValueError, 'other files'):
                pack.write_release(root, {}, parts)
            old.rename(root/'prior')
            (directory/'part-0001.txt').symlink_to(root/'prior')
            with self.assertRaisesRegex(ValueError, 'symlink'):
                pack.write_release(root, {}, parts)
            self.assertEqual((root/'prior').read_bytes(), b'keep')


class OfflineCopy(unittest.TestCase):
    def test_qntm_vectors(self):
        # Reference output from qntm/base32768 5.0.1, including both tail widths.
        primary, tail = pack._base32768_alphabets()
        self.assertEqual((len(primary), len(tail)), (32768, 128))
        self.assertEqual(sha256((primary + tail).encode()).hexdigest(),
                         'f4b323e9256179df73ed5bbe875992adf3d7e9c8038213a93b1a011754040572')
        for data, text in [(b'', ''), (b'\0', 'ڿ'), (b'\0\1', 'Ҡʟ'),
                           (b'hello world', '媒腻㐤┖ꈳ埳'), (b'Hello World!', '䩲腻㐤ᡖꈳ埰ɣ'),
                           (bytes(range(15)), 'Ҡ曠蛠盀庠䩨㱘Ⳏ')]:
            self.assertEqual(pack.b32768encode(data), text)
            self.assertEqual(pack.b32768decode(text), data)
        for n in range(1, 31):
            data = bytes(range(n))
            self.assertEqual(pack.b32768decode(pack.b32768encode(data)), data)

    def test_invalid_symbols_tail_and_padding(self):
        for text in ('!', 'Ҡ\u200b', 'ҠʟҠ', 'ʟ', 'Ҡ', 'Ҡƀ'):
            with self.subTest(text=text), self.assertRaises(ValueError):
                pack.b32768decode(text)

    def test_both_formats_same_zip_manifest_and_modes(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            old = sample_bundle(root)
            new = sample_bundle(root, 'base32768')
            self.assertEqual(checked_copy(old), checked_copy(sample_bundle(root, 'base85')))
            self.assertEqual((old / 'production-offline.zip').read_bytes(),
                             (new / 'production-offline.zip').read_bytes())
            for folder in (old, new):
                script = checked_copy(folder)
                self.assertEqual(script.isascii(), folder == old)
                self.assertTrue(script.endswith(b'# END OF MRP BUNDLE' + (b'\n' if folder == old else b'')))
                dest = root / ('extracted-' + folder.name)
                self.assertEqual(verify_extraction(folder, script, dest), len(SAMPLE) + 1)
                for name, data in SAMPLE.items():
                    self.assertEqual((dest / name).read_bytes(), data)
                self.assertEqual((dest / 'test.sh').stat().st_mode & 0o777, 0o755)
                self.assertIn('Destination exists', extract(script, dest).stderr)

    def test_corruption_never_publishes_destination(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            script = checked_copy(sample_bundle(root, 'base32768')).decode()
            start = script.index('DATA = """\n') + len('DATA = """\n')
            replacement = '甲' if script[start] != '甲' else '乙'
            for damaged, reason in [
                (script[:start] + '!' + script[start+1:], 'Invalid Base32768'),
                (script[:start] + replacement + script[start+1:], 'Copy incomplete or changed'),
                (script[:start] + script[start+8:], 'Copy incomplete or changed'),
                (script.replace('MANIFEST = "', 'MANIFEST = "0'), 'Invalid extracted contents'),
            ]:
                dest = root / 'rejected'
                result = extract(damaged.encode(), dest)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn(reason, result.stderr)
                self.assertFalse(dest.exists())

    def test_unsafe_archive_path(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            script = pack.copy_script({'../../escape': b'bad', 'SHA256SUMS': b''}, 'base32768')
            result = extract(script, root / 'rejected')
            self.assertIn('Invalid bundle entry', result.stderr)
            self.assertFalse((root / 'escape').exists())
            self.assertFalse((root / 'rejected').exists())

    def test_external_checksums_before_browser_or_execution(self):
        with TemporaryDirectory() as tmp:
            folder = sample_bundle(Path(tmp), 'base32768')
            for name in ('production-offline.zip', 'production-copy.txt'):
                path = folder / name
                original = path.read_bytes()
                path.write_bytes(original[:-1])
                with self.assertRaisesRegex(ValueError, 'SHA-256 mismatch'):
                    checked_copy(folder)
                path.write_bytes(original)


def browser_parts(context, folder, root, expected):
    directory = (folder/'production-parts').resolve()
    page = context.pages[0]
    page.goto((directory/'offline_copy.html').as_uri())
    source = page.locator('#source')
    files = [directory/'00-index.txt', *sorted(directory.glob('part-*.txt'))]
    source.set_input_files(files[:-1])
    page.locator('#load[data-error=true]').wait_for()
    source.set_input_files(list(reversed(files)) + [directory/'SHA256SUMS'])
    page.locator('#parts').wait_for()
    digest = sha256(expected).hexdigest()
    if digest not in page.locator('#hash').text_content():
        raise ValueError('Incorrect full package digest')
    editor = context.new_page()
    editor.set_content('<textarea wrap="off" spellcheck="false" style="font-size:0" '
                       'onpaste="window.didPaste=event.isTrusted"></textarea>')
    target = editor.locator('textarea')
    receiver = root/'receiver'
    receiver.mkdir()
    for i, file in enumerate(files):
        page.bring_to_front()
        if page.locator('#piece').text_content() != file.name:
            raise ValueError('Wrong part order')
        page.locator('#next').click()
        page.locator('#status').filter(has_text=file.name).wait_for()
        editor.bring_to_front()
        target.focus()
        target.evaluate("e=>{e.value=''; window.didPaste=false}")
        editor.keyboard.press('ControlOrMeta+v')
        editor.wait_for_function('window.didPaste === true')
        pasted = target.input_value().encode()
        if pasted != (inbox_block(file, digest) if i else file.read_bytes()):
            raise ValueError('Clipboard mismatch for ' + file.name)
        with (receiver/('inbox.txt' if i else '00-index.txt')).open('ab') as dest:
            dest.write(pasted)
    editor.close()
    result = run_index(receiver, receiver/'production')
    if result.returncode or (receiver/'production-copy.txt').read_bytes() != expected:
        raise ValueError('Browser part restore failed: ' + result.stderr)
    count = verify_tree(folder, receiver/'production')
    print(f'Browser parts OK: index + {len(files)-1} pastes, exact TXT and {count} ZIP entries')


def browser_check(shell, folder=None):
    """Opt-in only. Run the verified local publisher's copy in a fresh directory."""
    from playwright.sync_api import sync_playwright
    shell = shell.resolve(strict=True)
    if shell.stem not in ('chrome-headless-shell', 'headless_shell'):
        raise ValueError('Use Chromium Headless Shell with its in-memory clipboard')
    with TemporaryDirectory() as tmp:
        root = Path(tmp)
        if folder is None:
            folder = sample_bundle(root, 'base32768')
        expected = checked_copy(folder)
        with sync_playwright() as pw:
            context = pw.chromium.launch_persistent_context(
                root / 'profile', executable_path=shell, headless=True)
            try:
                browser_parts(context, folder, root, expected)
                page = context.pages[0]
                helper = Path(__file__).resolve().parents[1] / 'tools' / 'offline_copy.html'
                page.goto(helper.as_uri())
                page.locator('#source').set_input_files((folder / 'production-copy.txt').resolve())
                page.locator('#copy').click()
                page.locator('#status').filter(has_text='剪贴板').wait_for()
                if page.locator('#hash').text_content() != sha256(expected).hexdigest():
                    raise ValueError('Browser SHA256 mismatch')
                page.locator('#check').focus()
                page.keyboard.press('ControlOrMeta+v')
                page.locator('#result[data-error]').wait_for()
                if page.locator('#result').get_attribute('data-error') != 'false':
                    raise ValueError('Browser paste failed')
                # Exercise a real editor as well, with wrapping and glyph layout disabled.
                page.goto('about:blank')
                page.set_content('<textarea wrap="off" spellcheck="false" style="font-size:0" '
                                 'onpaste="window.didPaste=event.isTrusted"></textarea>')
                target = page.locator('textarea')
                target.focus()
                page.keyboard.press('ControlOrMeta+v')
                page.wait_for_function('window.didPaste === true', timeout=120000)
                pasted = target.input_value()
            finally:
                context.close()
        data = pasted.encode('utf-8')
        if data != expected:
            raise ValueError(f'Clipboard mismatch: {len(data)} of {len(expected)} bytes')
        count = verify_extraction(folder, data, root / 'production')
        print(f'Browser copy/paste OK: {len(pasted)} chars, {len(data)} bytes, SHA256 {sha256(data).hexdigest()}')
        print(f'Verified both SHA256 files, extracted manifest and {count} ZIP entries')


if __name__ == '__main__':
    if sys.argv[1:2] == ['--browser']:
        import argparse
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument('--browser', type=Path, required=True, help='chrome-headless-shell executable')
        parser.add_argument('folder', type=Path, nargs='?', help='trusted Base32768 output directory, default: small fixture')
        args = parser.parse_args()
        browser_check(args.browser, args.folder)
    else:
        unittest.main()
