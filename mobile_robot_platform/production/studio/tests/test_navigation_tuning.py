import io
import json
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import patch

from studio.navigation_tuning import admissible, main, sites
from studio.point_matrix import AISLES, GOALS
from vehicle_core.model import MODELS


class ScreeningScenes(unittest.TestCase):
    def test_site_screen_needs_strict_platform_evidence_even_when_precision_is_off(self):
        row = dict(scene='site', site='site-open', passed=True, requested_precision=False,
                   precision_started=False, verified=True, plugins_matched=True, nav2_action_succeeded=True,
                   readback_status='matched', max_sample_gap_ms=25., elapsed_s=10., intervention_s=0.,
                   translation=dict(reverse_m=0.), arrival_profile='point-3mm-v1',
                   navigation=dict(center_mm=.005, yaw_deg=.002), final=dict(center_mm=.005, yaw_deg=.002))
        self.assertFalse(admissible(row))
        self.assertFalse(admissible(dict(row, platform_passed=False)))
        self.assertTrue(admissible(dict(row, platform_passed=True)))
        self.assertFalse(admissible(dict(row, platform_passed=True, final=dict(center_mm=2., yaw_deg=1.))))

        point = dict(row, platform_passed=False, arrival_profile='point-1mm-v2',
                     acceptance=dict(point_profile='point-1mm-v2', point_passed=True))
        self.assertTrue(admissible(dict(point, final=dict(center_mm=1., yaw_deg=1.))))
        self.assertFalse(admissible(dict(point, final=dict(center_mm=1.001, yaw_deg=0.))))
        self.assertFalse(admissible(dict(point, acceptance={})))

    def test_screen_and_challenge_are_separate_on_each_map(self):
        model = MODELS['mecanum']
        for heading in (False, True):
            screen, challenge = sites(model, heading, True)
            old_screen, old_challenge = sites(model, heading, True, 'fab')
            self.assertEqual(old_screen, ('aisle',) if heading else ('open', 'turn'))
            self.assertEqual(screen, tuple('site-' + s for s in old_screen))
            self.assertEqual(challenge, tuple('site-' + s for s in old_challenge))
            self.assertTrue(set(screen).isdisjoint(challenge))
            for s in (*screen, *challenge):
                self.assertNotEqual(GOALS[s], GOALS[s.removeprefix('site-')])
        self.assertEqual(AISLES['site-return'][0], AISLES['site-aisle'][1])
        self.assertGreater(AISLES['site-aisle'][1][0] - AISLES['site-aisle'][0][0], 10.)

    def test_cli_keeps_scene_in_failed_baseline_and_results(self):
        with tempfile.TemporaryDirectory() as tmp:
            for scene, flags, site in [('site', [], 'site-aisle'), ('fab', ['--scene', 'fab'], 'aisle')]:
                out = Path(tmp) / scene
                args = ['navigation_tuning', '--out', str(out), '--model', 'mecanum', '--controller', 'mppi',
                        '--fields', 'mppi_axis_weight', '--repeat', '1', *flags]
                with patch('sys.argv', args), redirect_stdout(io.StringIO()), patch(
                        'studio.point_matrix.run', return_value={'passed': False}) as worker:
                    self.assertEqual(main(), 1)
                summary = json.loads((out/'summary.json').read_text())
                row = json.loads((out/'results.jsonl').read_text())
                self.assertEqual(summary['decision'], 'incomplete')
                self.assertEqual((summary['scene'], summary['screen']), (scene, [site]))
                self.assertEqual((row['scene'], row['site']), (scene, site))
                self.assertEqual(row['key'], worker.call_args.args[1]['key'])
                self.assertEqual(tuple(row['start']), AISLES[site][0])
                self.assertEqual(tuple(row['goal']), AISLES[site][1])
