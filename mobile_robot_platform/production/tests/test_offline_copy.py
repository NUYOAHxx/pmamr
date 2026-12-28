"""Small offline fixtures. The optional --browser check uses Chromium Headless Shell."""
from contextlib import redirect_stdout
from hashlib import sha256, shake_256
import io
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


def sample_bundle(root, encoding=None):
    # Exercise the real CLI, but never collect files from the working tree.
    source = root / 'fixture'
    for name, data in SAMPLE.items():
        path = source / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
    folder = root / (encoding or 'default')
    args = ['--output', str(folder)]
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
    files = {p.relative_to(dest).as_posix(): p for p in dest.rglob('*') if p.is_file()}
    with zipfile.ZipFile(folder / 'production-offline.zip') as archive:
        if sorted('production/' + name for name in files) != sorted(archive.namelist()):
            raise ValueError('ZIP and extracted file lists differ')
        for name, path in files.items():
            if path.read_bytes() != archive.read('production/' + name):
                raise ValueError('ZIP mismatch: ' + name)
    return len(files)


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
