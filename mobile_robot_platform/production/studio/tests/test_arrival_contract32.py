"""New and archived arrival contracts on the shipped site, independent of controller choice."""
from math import radians
from pathlib import Path
import tempfile
import unittest

from studio.planar import project_leg
from studio.planar_evidence import verify_arrival_samples
from studio.projects import Draft, Projects, SITE
from studio.rehearsal import compile_project
from studio.point_matrix import trial_passed
from vehicle_core.model import MODELS, Pose
from vehicle_core.nav_config import POINT_ARRIVAL, point_strategies


class ArrivalContract(unittest.TestCase):
    def test_site_all_switches(self):
        with tempfile.TemporaryDirectory() as tmp:
            store = Projects(Path(tmp), Path(tmp)/'runs', [SITE])
            seen = set()
            for name, model in MODELS.items():
                for preset in point_strategies(model):
                    for enabled in (False, True):
                        key = name, preset['planner'], preset['controller'], enabled
                        with self.subTest(case=key):
                            draft = Draft(name='contract', source=next(iter(store.sources)), model=name,
                                size=[840.,510.,612.], speed=1.2, static_clearance_m=.1,
                                start=[1.5,6.,0.], goal=[5.,6.,0.], single_goal=True,
                                planner=key[1], controller=key[2], nav_tuning=preset['nav_tuning'],
                                precision_stop=enabled)
                            view, data, vehicle = compile_project(store, draft)
                            preview = store.navigation_preview(draft, explain=True)
                            packet = project_leg(data, view['key'], 0)
                            self.assertEqual(packet.get('arrival_profile'), None if enabled else POINT_ARRIVAL)
                            limit = .01 if enabled else 1.
                            for result in (view, preview):
                                self.assertEqual(result['arrival_mm'], limit)
                                self.assertEqual(result['arrival_yaw_rad'], radians(limit))
                            self.assertAlmostEqual(view['goal_mm'], preview['goal']['xy_goal_tolerance']*1000)
                            self.assertAlmostEqual(view['goal_yaw_rad'], preview['goal']['yaw_goal_tolerance'])
                            if not enabled:
                                for mm, deg in ((.999, .999), (1.001, 0.), (0., -1.001)):
                                    pose = vehicle.base(Pose(5.+mm/1000, 6., radians(deg)))
                                    trace = dict(columns=['seconds','x','y','yaw','v','vy','w'],
                                        samples=[[i/60, pose.x, pose.y, pose.yaw, 0., 0., 0.] for i in range(31)],
                                        at_success=True, elapsed_s=0., settle_s=0., arrival_profile=POINT_ARRIVAL,
                                        navigation_outcome=dict(center_error_m=mm/1000, yaw_error_rad=radians(deg)))
                                    if mm > 1 or abs(deg) > 1:
                                        with self.assertRaisesRegex(ValueError, '超差'):
                                            verify_arrival_samples(trace, packet, vehicle)
                                    else:
                                        verify_arrival_samples(trace, packet, vehicle)
                            seen.add(key)
            self.assertEqual(len(seen), 98)

    def test_no_success_from_navigation_or_missing_audit(self):
        row = dict(scene='site', passed=True, arrival_profile=POINT_ARRIVAL, platform_passed=False)
        self.assertFalse(trial_passed(row))
        row['acceptance'] = dict(point_profile=POINT_ARRIVAL, point_passed=True)
        self.assertTrue(trial_passed(row))
        self.assertFalse(trial_passed(dict(row, precision_started=True)))
        self.assertFalse(trial_passed(dict(row, passed=False)))
