"""The default map must survive every surface, from packaged assets to the ROS worker."""
from copy import deepcopy
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase, IsolatedAsyncioTestCase

import httpx

from studio import direction_matrix, station_matrix
from studio.planar_evidence import verify_fleet_readback
from studio.projects import Projects, SITE
from studio.rehearsal import compile_project
from studio.server import create_app
from studio.site_fleet import example
from vehicle_core import course, export_nav2
from vehicle_core.batch import append_entry
from vehicle_core.carter import navigation_model
from vehicle_core.model import MODELS, Pose
from vehicle_core.nav_config import nav_parameters, navigation_identity, parameter_groups, station_strategies


class SiteMap(TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.home = Path(tmp.name).resolve()
        self.store = Projects(self.home, self.home/'runs', [SITE])
        self.case = course.load_case(SITE, planar=True)

    def test_shipped_map(self):
        files = self.case.assets
        self.assertEqual(course.digest(files['map_pgm']), '53a66f522f73d0c9732a784e808e560fd5f1b3644d1c007937b8bba8145fc4c6')
        self.assertEqual(course.digest(files['map_yaml']), '1dff79a11ebf7a3f5b02a19ec6b9aa85c3225c9c9db1257e944bc8a33faea32b')
        grid = self.case.grid
        self.assertEqual((grid.width, grid.height, grid.resolution), (1502, 974, .025))
        self.assertEqual(list(grid.origin), [-6.475, -6.475, 0.])
        self.assertEqual((grid.data.count(1), grid.data.count(101)), (1176483, 286465))
        for model in MODELS.values():
            for p in [self.case.start, self.case.goal]:
                self.assertTrue(grid.footprint_free(p, model, .1))
        old = Pose(4.28, 8.86, -2.5307274)
        self.assertFalse(grid.footprint_free(old, self.case.model, .1))
        with self.assertRaises(ValueError):
            course.load_case(SITE, dict(course.read_json(SITE), goal_center_map=[old.x, old.y, old.yaw]), planar=True)

    def test_standalone_configs(self):
        values = dict(export_nav2.catalog())
        self.assertEqual(len(values), 39)
        for path, contents in values.items():
            self.assertEqual((export_nav2.OUTPUT/path).read_text(), contents)
            self.assertEqual(contents.count('resolution: 0.025\n'), 2)
            self.assertIn('failure_tolerance: 1.0\n', contents)
            self.assertIn('footprint_padding: 0.1', contents)

    def test_example_references_and_endpoints(self):
        grid = self.case.grid
        for path in SITE.parent.glob('*.example.json'):
            data = course.read_json(path)
            if 'course' in data:
                self.assertEqual((path.parent/data['course']).resolve(), SITE, path.name)
            models = {v['robot']: (navigation_model() if v['vehicle']['model'] == 'carter'
                                   else MODELS[v['vehicle']['model']]) for v in data.get('robots', [])}
            for robot in data.get('robots', []):
                poses = [robot.get('parking_center_map', robot.get('start_center_map'))]
                if 'shared_start' in data:
                    poses.append(data['shared_start']['center_map'])
                poses.extend(t['goal_center_map'] for t in data['tasks'] if robot['robot'] in t['eligible'])
                for p in poses:
                    self.assertTrue(grid.footprint_free(Pose(*p), models[robot['robot']], .1), (path, p))
        for existing in [False, True]:
            if existing:
                (self.home/'warehouse.json').write_text('{}')
            path = self.home/f'compare-{existing}.json'
            append_entry(path, 'targets', dict(id='P01', goal_center_map=[5.,6.,0.]))
            self.assertEqual((path.parent/course.read_json(path)['course']).resolve(),
                             self.home/'warehouse.json' if existing else SITE)

    def test_six_free_stops_and_direction_boundaries(self):
        for name, model in MODELS.items():
            strategy = next(s for s in station_strategies(model)
                            if s['planner'] == 'navfn' and s['controller'] == 'mppi')
            draft = station_matrix.station_draft(self.store, name, strategy, route=True, opening=None, gap=None,
                                                 options={}, names=station_matrix.station_names())
            view, payload, _ = compile_project(self.store, draft)
            self.assertEqual(view['station_flags'], [False]*6)
            self.assertEqual(len(payload['entries']), 6)
            self.assertTrue(all(c['status'] == 'ok' for c in view['preflight']))
        packet, _ = direction_matrix.prepare(self.store, True, True, True, False)
        self.assertEqual(packet['direction_checks'][0]['bounds'], [6., -6.475, 9., 17.875])

    def test_fleet_examples_and_unsupported_modes(self):
        for scenario in ('parallel', 'crossing', 'mixed', 'catalog'):
            draft = example(self.store, scenario)
            view, payload, _ = compile_project(self.store, draft)
            self.assertEqual(len(payload['members']), 2 if scenario in ('parallel', 'crossing') else 4)
            self.assertEqual(view['resolution'], .025)
            self.assertTrue(all(c['status'] == 'ok' for c in view['preflight']))
            self.assertTrue(all(m['settings']['nav_tuning']['local_resolution_m'] == .025 for m in payload['members']))
            self.assertNotIn('auto_channel', payload)
            self.assertFalse(any('channel' in rule for rule in payload['reservations'].values()))
            draft.fleet_plan.auto = True
            preview, automatic, _ = compile_project(self.store, draft)
            self.assertEqual(automatic['members'], payload['members'])
            self.assertEqual(preview['preflight'], view['preflight'])
            self.assertEqual(preview['auto_channel'], automatic['auto_channel'])
            self.assertFalse(preview['auto_channel']['formal_acceptance'])
            self.assertTrue(all(rule['channel'] == 1 for rule in automatic['reservations'].values()))
            self.assertNotEqual(view['key'], preview['key'])
            draft.fleet_plan.auto = False
            self.assertEqual(compile_project(self.store, draft)[1], payload)
        draft.fleet_plan.zones = [{'kind': 'junction'}]
        with self.assertRaisesRegex(ValueError, '交通区'):
            compile_project(self.store, draft)

    def test_frozen_readback_rejects_missing_and_changed_values(self):
        case = self.case
        case.settings['nav_tuning'] = {}
        params = nav_parameters(case)
        groups = parameter_groups(params)
        observed = {node+'.'+name: value for node, group in groups.items()
                    if node not in ('smoother_server', 'behavior_server', 'bt_navigator')
                    for name, value in group.items()}
        check = params['controller_server']['ros__parameters']['goal_checker']
        member = dict(settings=case.settings, navigation_identity=navigation_identity(case.model, params, case.robot))
        trace = dict(tuning={}, namespace=case.robot, checker=check, navigation_readback=dict(
            status='matched', observed=observed, checked=len(observed), generated_keys=list(observed)))
        verify_fleet_readback(trace, member, case.model)
        for reason in ('missing', 'altered', 'removed', 'checker', 'duplicate'):
            altered = deepcopy(trace)
            audit = altered['navigation_readback']
            k = 'controller_server.failure_tolerance'
            if reason == 'checker':
                altered['checker']['xy_goal_tolerance'] = .2
            elif reason == 'duplicate':
                audit['generated_keys'].append(k)
                audit['checked'] += 1
            elif reason == 'altered':
                audit['observed'][k] = .3
            else:
                del audit['observed'][k]
                if reason == 'removed':
                    audit['generated_keys'].remove(k)
                    audit['checked'] -= 1
            with self.assertRaises(ValueError, msg=reason):
                verify_fleet_readback(altered, member, case.model)


class SiteAPI(IsolatedAsyncioTestCase):
    async def test_default_scene_and_real_previews(self):
        with TemporaryDirectory() as tmp:
            app = create_app(Path(tmp), Path(tmp)/'runs')
            async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url='http://127.0.0.1',
                                         headers={'X-MRP-Studio':'1'}) as client:
                start = (await client.get('/api/start')).raise_for_status().json()
                self.assertEqual(start['api_version'], 32)
                site, sample = start['templates'][:2]
                self.assertTrue(site['site'] and sample['synthetic'])
                draft = site['draft']
                result = (await client.post('/api/site-stations', json=draft)).raise_for_status().json()
                self.assertEqual([r['id'] for r in result['rows'] if r['status'] == 'ok'],
                                 ['A1', 'A2', 'A3', 'B1', 'B3', 'C1', 'C2', 'C3'])
                self.assertEqual(result['clearance_mm'], 100)
                self.assertFalse(result['closest'])
                close = (await client.post('/api/site-stations?closest=true', json=draft)).raise_for_status().json()
                self.assertTrue(close['closest'])
                self.assertTrue(close['robust'])
                self.assertEqual([r['id'] for r in close['rows'] if r['gate_reserve_mm']],
                                 [])
                self.assertTrue(all(r['turn_space_ok'] and r['passage_ok'] for r in close['rows']))
                self.assertEqual(close['clearance_mm'], 100)
                self.assertTrue(all(r['status'] == 'ok' for r in close['rows']))
                self.assertEqual([s['id'] for s in close['rows']], [s['id'] for s in result['rows']])
                for row in close['rows']:
                    if row['status'] == 'ok':
                        self.assertGreater(row['machine_gap_mm'], 100)
                        self.assertGreater(row['margin_mm'], 100)
                        self.assertGreater(row['exit_mm'], 0)
                        self.assertGreater(row['entry_mm'], 0)
                        self.assertGreaterEqual(row['gate_min_margin_mm'], 100)
                self.assertEqual(draft['start'], [1.5, 6., 0.])
                self.assertEqual(draft['goal'], [5., 6., 0.])
                scene = (await client.post('/api/scene/'+draft['source'])).raise_for_status().json()
                self.assertEqual(scene['map_only'], not Path(site['usd']).is_file())
                self.assertEqual(scene['origin'], [-6.475, -6.475, 0])
                self.assertEqual((scene['width'], scene['height']), (1502*.025, 974*.025))
                for tuning, local in [({}, .025), ({'local_resolution_m':.04}, .04)]:
                    query = dict(draft, nav_tuning=tuning)
                    nav = (await client.post('/api/navigation-preview', json=query)).raise_for_status().json()
                    view = (await client.post('/api/planar/preview', json=query)).raise_for_status().json()
                    self.assertEqual(nav['costmaps']['local']['resolution'], local)
                    self.assertEqual(view['settings']['nav_tuning']['local_resolution_m'], local)
                    self.assertEqual(view['resolution'], nav['costmaps']['global']['resolution'])
                fleet = dict(draft, mode='fleet', fleet_plan=site['new_fleet'])
                view = (await client.post('/api/planar/preview', json=fleet)).raise_for_status().json()
                self.assertFalse(view['precision_stop'])
                self.assertEqual([m['start'] for m in view['members']], [[1.5,6.,0.], [1.5,7.15,0.]])
