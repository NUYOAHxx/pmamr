"""Check that larger station candidates remain clear along their full approach."""
from math import cos, hypot, radians, sin
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from studio.projects import SITE, Projects
from studio.site_stations import _gate_clear, _retreat_reference, site_stations
from vehicle_core.course import FINE_CAPTURE_M, turn_space
from vehicle_core.model import Pose, load_model
from vehicle_core.slot import departure, entry, search_free, turn_clear


class ResizedStations(unittest.TestCase):
    def test_longer_and_wider_vehicles_retreat_to_checked_poses(self):
        with TemporaryDirectory() as root:
            store = Projects(Path(root), Path(root) / 'runs', [SITE])
            original = store.template(next(iter(store.sources)))['draft']
            for size in ((1200, 510, 612), (840, 800, 612), (1500, 700, 612)):
                with self.subTest(size=size):
                    draft = original.model_copy(update={'size': size})
                    grid, _ = store.grid(draft.source, image=False)
                    model = load_model(store.vehicle_inputs(draft)[0])
                    radius = max(hypot(abs(x)+.104, abs(y)+.104) for x,y in model.footprint)
                    report = site_stations(store, draft, closest=True, robust=True)
                    a2 = next(row for row in report['rows'] if row['id'] == 'A2')
                    self.assertEqual(a2['status'], 'ok')
                    self.assertNotEqual(a2['center'][:2], [4.481057, 10.502114])
                    if size == (1500, 700, 612):
                        b3 = next(row for row in report['rows'] if row['id'] == 'B3')
                        # Reproduce the sweep-only proposal from the source patch.
                        # It must not enter the usable list without the full disk.
                        def sweep_only(pose):
                            if not grid.footprint_free(pose, model, .104):
                                return None
                            try:
                                plan = search_free(grid, model, pose, 250, .1, Pose(*draft.start),
                                                   FINE_CAPTURE_M, automatic=True, depart=True)
                            except ValueError:
                                return None
                            if _gate_clear(grid, model, Pose(*plan['gate']), .1):
                                return plan

                        yaw = radians(-148.62708)
                        ref = Pose(7.904106, 11.647107, yaw)
                        candidate, plan = _retreat_reference(ref, model, sweep_only)
                        swivel = Pose(*plan['exit_gate'])
                        self.assertTrue(turn_clear(grid, model, swivel, plan['turn_rad'], .104))
                        _, end = departure(model, swivel, plan['turn_rad'])
                        self.assertFalse(turn_space(grid, model.base(end), radius))
                        self.assertEqual(b3['status'], 'blocked')
                        dx, dy = candidate.x-ref.x, candidate.y-ref.y
                        self.assertGreaterEqual(-dx*cos(yaw)-dy*sin(yaw), 0)
                        self.assertLessEqual(abs(-dx*sin(yaw)+dy*cos(yaw)), .15)
                    for row in report['rows']:
                        if row['status'] != 'ok':
                            self.assertIsNone(row['margin_mm'])
                            continue
                        goal = Pose(*row['center'])
                        self.assertTrue(row['passage_ok'] and row['turn_sweep_ok'], row['id'])
                        self.assertTrue(grid.footprint_free(goal, model, .104), row['id'])
                        gate = entry(goal, row['entry_mm'] / 1000)
                        self.assertTrue(grid.footprint_free(gate, model, .104), row['id'])
                        self.assertTrue(_gate_clear(grid, model, gate, .100))
                        half = row['exit_mm'] / 2000
                        self.assertTrue(grid.footprint_free(entry(goal, half), model, .103,
                                                           longitudinal=half), row['id'])
                        swivel = entry(goal, 2*half)
                        angle = radians(row['turn_deg'])
                        self.assertTrue(turn_clear(grid, model, swivel, angle, .104), row['id'])
                        _, end = departure(model, swivel, angle)
                        self.assertTrue(turn_space(grid, model.base(end), radius), row['id'])


if __name__ == '__main__':
    unittest.main()
