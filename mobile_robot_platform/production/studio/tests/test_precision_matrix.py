import io
import json
import math
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from unittest.mock import patch

from studio.precision_matrix import cases, main
from studio.precision_report import verify_trial
from studio.scenes import new_fab_layout
from vehicle_core.model import MODELS, Pose


class PairedScenes(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.home = Path(tmp.name)

    def batch(self, name, *flags):
        out = self.home / name
        args = ['precision_matrix', '--out', str(out), '--jobs', '1', '--check', '--site', 'open', *flags]
        with patch('sys.argv', args), redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()), patch(
                'studio.precision_matrix.cases', side_effect=lambda sites: [next(cases(sites))]):
            self.assertEqual(main(), 0)
        return (json.loads((out/'settings.json').read_text()), json.loads((out/'domain-65.jsonl').read_text()))

    def test_report_resolves_both_sets_of_goals_by_recorded_key(self):
        for scene, flags, site in [('site', (), 'site-open'), ('fab', ('--scene', 'fab'), 'open')]:
            settings, row = self.batch(scene, *flags)
            self.assertEqual((settings['scene'], settings['site']), (scene, [site]))
            self.assertEqual((row['scene'], row['site']), (scene, site))
            self.assertTrue(row['preflight'])
            x, y, heading = row['goal']
            goal = MODELS[row['model']].base(Pose(x, y, math.radians(heading)))
            sx, sy, yaw = row['start']
            start = MODELS[row['model']].base(Pose(sx, sy, math.radians(yaw)))
            trace = dict(goal=[goal.x, goal.y, goal.yaw], start_base=[start.x, start.y, start.yaw],
                         destination=[x, y, math.radians(heading)])
            row.update(exit_code=1, passed=False)
            with patch('tools.planar_matrix.result', return_value={}), patch(
                    'studio.point_matrix.measurement', return_value={'passed': False}):
                verify_trial(Path('trial.json'), trace, row)
                with self.assertRaisesRegex(ValueError, '起点'):
                    verify_trial(Path('trial.json'), dict(trace, start_base=[0., 0., 0.]), row)
                with self.assertRaisesRegex(ValueError, 'destination'):
                    verify_trial(Path('trial.json'), dict(trace, destination=[0., 0., 0.]), row)
                with self.assertRaisesRegex(ValueError, 'Wrong target'):
                    verify_trial(Path('trial.json'), trace, dict(row, site='open' if scene == 'site' else 'site-open'))

    def test_retry_requires_matching_map_or_historical_layout(self):
        for scene, flags in [('site', ()), ('fab', ('--scene', 'fab'))]:
            settings, row = self.batch(scene, *flags)
            folder = self.home/scene
            if scene == 'site':
                self.assertIsNone(settings['layout'])
                self.assertEqual(set(settings['map_hashes']), {'fab_map_true.yaml', 'fab_map_true.pgm'})
                self.assertEqual(settings['map_hashes'], row['map_hashes'])
            else:
                self.assertEqual(settings['layout'], new_fab_layout().model_dump(mode='json'))
                # Recreate a pre-migration FAB batch.
                settings.pop('scene')
                settings.pop('map_hashes')
                row.pop('scene')
                (folder/'settings.json').write_text(json.dumps(settings))
            (folder/'domain-65.jsonl').write_text(json.dumps(dict(row, passed=False)))
            retry = ('--retry', str(folder))
            _, repeated = self.batch(scene+'-retry', *flags, *retry)
            self.assertEqual(repeated['key'], row['key'])
            with self.assertRaises(SystemExit):
                self.batch('mixed', *(() if flags else ('--scene', 'fab')), *retry)
            if scene == 'site':
                settings['map_hashes']['fab_map_true.pgm'] = 'changed'
            else:
                settings['layout'] = None
            (folder/'settings.json').write_text(json.dumps(settings))
            with self.assertRaises(SystemExit):
                self.batch('changed', *flags, *retry)
