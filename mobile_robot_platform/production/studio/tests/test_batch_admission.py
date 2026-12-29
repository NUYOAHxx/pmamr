from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import os
import tempfile
import threading
import unittest

from studio.batch_admission import admission


@unittest.skipUnless(os.name == 'posix', 'requires POSIX flocks')
class AdmissionTests(unittest.TestCase):
    def test_lease_survives_launch_and_releases_on_exception(self):
        with tempfile.TemporaryDirectory() as root, ThreadPoolExecutor(3) as pool:
            acquired = threading.Event()
            first_two = threading.Barrier(3)
            release = threading.Event()

            def occupy():
                with admission('ros', spacing=0, directory=root):
                    first_two.wait(timeout=5)
                    release.wait(timeout=5)
                    raise RuntimeError('worker failed')

            def queued():
                with admission('ros', spacing=0, directory=root):
                    acquired.set()

            jobs = [pool.submit(occupy) for _ in range(2)]
            first_two.wait(timeout=5)
            waiting = pool.submit(queued)
            try:
                self.assertFalse(acquired.wait(.2))
                with admission('another', spacing=0, directory=root):
                    self.assertFalse(acquired.is_set())
            finally:
                release.set()
            waiting.result(timeout=5)
            self.assertTrue(acquired.is_set())
            for job in jobs:
                with self.assertRaisesRegex(RuntimeError, 'worker failed'):
                    job.result()

    def test_reject_invalid_or_shared_lock_directory(self):
        with tempfile.TemporaryDirectory() as root:
            with self.assertRaises(ValueError), admission('ros', slots=0, directory=root):
                self.fail()
            with admission('ros', spacing=0., directory=root):
                pass
            next(Path(root).iterdir()).chmod(0o755)
            with self.assertRaises(RuntimeError), admission('ros', directory=root):
                self.fail()
