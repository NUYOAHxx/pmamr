import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import patch

from studio.host_usage import HostUsage, counters, gpu_usage


class UsageTests(TestCase):
    def test_linux_counters(self):
        with TemporaryDirectory() as folder:
            root = Path(folder)
            self.assertEqual(counters(root), (None, None))
            (root / 'stat').write_text('cpu 20 0 10 40 10 0 10 10 5 0\n')
            (root / 'meminfo').write_text('MemTotal: 2048 kB\nMemAvailable: 1024 kB\n')
            self.assertEqual(counters(root), ((100, 50), {'used': 1, 'total': 2}))

    @patch('studio.host_usage.subprocess.run')
    def test_gpu(self, run):
        run.return_value.stdout = '0, 0, 128, 1024\n1, N/A, 300, 2048'
        self.assertEqual(gpu_usage(), [dict(index=0, utilization=0, used=128, total=1024)])
        run.side_effect = subprocess.TimeoutExpired('nvidia-smi', 1.5)
        self.assertEqual(gpu_usage(), [])

    @patch('studio.host_usage.monotonic', side_effect=[1, 2, 4, 30])
    @patch('studio.host_usage.counters', side_effect=[((100, 20), None), ((200, 80), None), ((400, 90), None)])
    @patch('studio.host_usage.gpu_usage', return_value=[])
    def test_sampling(self, gpu, counters, clock):
        usage = HostUsage()
        self.assertIsNone(usage.sample()['cpu'])
        self.assertIsNone(usage.sample()['cpu'])
        self.assertEqual(usage.sample()['cpu'], 40)
        self.assertIsNone(usage.sample()['cpu'])
        self.assertEqual(gpu.call_count, 3)
