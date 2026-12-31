from asyncio import to_thread
import base64
import io
import json
import tempfile
from math import radians
import time
import unittest
from pathlib import Path
from zipfile import ZipFile

import httpx
from PIL import Image

from studio.projects import FAB
from studio.server import create_app
from vehicle_core.course import verify_run


class ApiTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        tmp = tempfile.TemporaryDirectory(dir="/tmp")
        self.addCleanup(tmp.cleanup)
        self.home = await to_thread(Path(tmp.name).resolve)
        self.runs = self.home / "runs"
        self.other = self.home / "course.json"
        raw = json.loads(FAB.read_text())
        for key in ("map_image", "map_yaml", "usd"):
            raw[key] = str(FAB.parent / raw[key])
        raw["vehicle"]["overrides"] = {"forward": 0.65}
        self.other.write_text(json.dumps(raw))
        self.app = create_app(self.home, self.runs, [FAB, self.other])
        self.client = httpx.AsyncClient(
            transport=httpx.ASGITransport(app=self.app),
            base_url="http://127.0.0.1",
            headers={"X-MRP-Studio": "1"},
        )
        self.addAsyncCleanup(self.client.aclose)
        self.setup = (await self.client.get("/api/start")).raise_for_status().json()
        self.draft = self.setup["templates"][0]["draft"]

    async def save(self, draft):
        return (await self.client.post("/api/projects", json=draft)).raise_for_status().json()

    async def test_fab_25mm_point_goals(self):
        layout = dict(opening_deg=60, aisle_mm=3200, machine_spacing_mm=1200,
                      grid_mm=25, offsets=[[0, 0, 0]] * 3)
        for x, y in [(5, 2.5), (6.6, 3.6)]:
            draft = dict(self.draft, layout=layout, single_goal=True, goal=[x, y, radians(120)],
                         nav_tuning={'local_resolution_m': .025})
            result = (await self.client.post('/api/planar/preview', json=draft)).raise_for_status().json()
            self.assertEqual((result['resolution'], result['width'], result['height']), (.025, 599, 280))
            self.assertEqual(result['stops'][0][1], draft['goal'])
            rules = [dict(axis='x', sign=-1, bounds=[4., .7, 10., 2.4])]
            directed = (await self.client.post('/api/planar/preview',
                        json=dict(draft, direction_checks=rules))).raise_for_status().json()
            self.assertEqual(directed['direction_checks'], rules)
            self.assertNotEqual(directed['key'], result['key'])
            self.assertEqual(directed['stops'], result['stops'])
            reroute = dict(draft, direction_checks=rules, direction_detour=True)
            detour = (await self.client.post('/api/planar/preview', json=reroute)).raise_for_status().json()
            self.assertTrue(detour['direction_detour'])
            self.assertNotEqual(detour['key'], directed['key'])
            disturbed = (await self.client.post('/api/planar/preview',
                         json=dict(reroute, drive_rise_ms=80))).raise_for_status().json()
            self.assertEqual(disturbed['drive_rise_ms'], 80)
            self.assertNotEqual(disturbed['key'], detour['key'])
            self.assertEqual(disturbed['stops'], result['stops'])
            for invalid in (dict(direction_detour=True), dict(drive_rise_ms=301),
                            dict(drive_rise_ms=True), dict(drive_rise_ms=80, mode='fleet')):
                response = await self.client.post('/api/planar/preview', json=draft | invalid)
                self.assertIn(response.status_code, (400,422))
            lattice = dict(draft, model='differential', planner='lattice', controller='mppi',
                           nav_tuning={'local_resolution_m': .05})
            preview = (await self.client.post('/api/navigation-preview', json=lattice)).raise_for_status().json()
            self.assertEqual(preview['planner']['lattice_filepath'], 'configs/nav2/lattice/diff_25mm/output.json')
            self.assertEqual(preview['costmaps']['global']['resolution'], .025)
            self.assertEqual(preview['costmaps']['local']['resolution'], .05)
            self.assertEqual(preview['planner']['lookup_table_size'], 10.)
            self.assertTrue(all(p['status'] == 'ok' for p in result['preflight']))

    async def test_precision_handoff_and_map_resolution_match_both_previews(self):
        base = dict(self.setup['templates'][0]['new_project'], model='dual_steer', planner='lattice',
                    controller='nmpc', precision_stop=True, single_goal=True, goal=[5., 2.5, radians(115)])
        for options, resolution, source in [
                ({}, .025, '跟随静态地图'),
                ({'local_resolution_m': .025}, .025, '固定值与当前地图相同'),
                ({'local_resolution_m': .05, 'goal_xy_m': .001}, .05, '项目覆盖')]:
            draft = dict(base, nav_tuning=options)
            nav = (await self.client.post('/api/navigation-preview', json=draft)).raise_for_status().json()
            plan = (await self.client.post('/api/planar/preview', json=draft)).raise_for_status().json()
            self.assertEqual(nav['inventory']['fields']['local_resolution_m']['source'], source)
            self.assertEqual(nav['costmaps']['local']['resolution'], resolution)
            self.assertEqual(plan['settings']['nav_tuning']['local_resolution_m'], resolution)
            self.assertEqual(plan['goal_mm'], options.get('goal_xy_m', .003) * 1000)
            self.assertEqual(nav['goal']['xy_goal_tolerance'] * 1000, plan['goal_mm'])
            self.assertEqual(plan['goal_yaw_rad'], radians(3))
            self.assertIsNone(plan['arrival_profile'])
            limits = {item['key']: item['value'] for item in nav['inventory']['rows']}
            self.assertEqual(limits['planar.center_m'], .00001)
            self.assertEqual(limits['planar.heading_rad'], radians(.01))

    async def test_station_fit_has_no_implicit_layout_or_persistence_changes(self):
        original = dict(self.draft, mode='single', model='differential', size=[840,510,612],
                        static_clearance_m=.1, entry_mm=250, start=[7.485,1.6,1.57],
                        layout=dict(opening_deg=60, aisle_mm=3200, machine_spacing_mm=1200,
                                    grid_mm=25, offsets=[[0,0,0]]*3),
                        stops=[dict(id='A', face='P01A', gap_mm=120)])
        before = (await self.client.get('/api/start')).json()['projects']
        review = (await self.client.post('/api/station-fit', json=original)).raise_for_status().json()
        self.assertEqual(review['rows'][0]['status'], 'clearance')
        self.assertEqual(review['variant']['layout']['opening_deg'], 65)
        self.assertEqual(review['variant']['rows'][0]['suggestion']['gap_mm'], 140)
        self.assertEqual(before, (await self.client.get('/api/start')).json()['projects'])

    async def test_point_recommendation_runs_with_or_without_precision(self):
        catalog = self.setup['templates'][0]['strategy_catalog']['differential']
        preset, = (entry for entry in catalog if entry.get('point_default'))
        self.assertEqual((preset['planner'], preset['controller']), ('smac', 'graceful'))
        for enabled in (True, False):
            draft = dict(self.draft, model='differential', single_goal=True,
                         goal=[5., 2.5, 2.09439510239], precision_stop=enabled,
                         planner=preset['planner'], controller=preset['controller'],
                         nav_tuning=dict(preset['nav_tuning'], local_resolution_m=.025))
            nav = (await self.client.post('/api/navigation-preview', json=draft)).raise_for_status().json()
            preview = (await self.client.post('/api/planar/preview', json=draft)).raise_for_status().json()
            self.assertEqual(nav['planner']['angle_quantization_bins'], 360)
            # Dense headings retain the 130-cell precomputation budget across grid sizes.
            self.assertAlmostEqual(nav['planner']['lookup_table_size'], 130*preview['resolution'])
            self.assertEqual(nav['costmaps']['global']['resolution'], preview['resolution'])
            self.assertEqual(nav['control_hz'], 50.)
            self.assertEqual(nav['controllers']['FollowPath']['slowdown_radius'], .18)
            self.assertEqual(preview['goal_mm'], 3. if enabled else .75)
            self.assertEqual(preview['precision_stop'], enabled)
            self.assertFalse(preview['terminal'])

    async def test_point_catalog_matches_preview_for_every_chassis(self):
        catalog = self.setup['templates'][0]['point_strategies']
        for name in ('differential', 'mecanum', 'orthogonal_omni', 'dual_steer'):
            for s in catalog[name]:
                with self.subTest(model=name, preset=s['name']):
                    draft = dict(self.draft, model=name, single_goal=True, goal=[5., 2.5, 2.09439510239],
                                 layout=dict(opening_deg=60, aisle_mm=3200, machine_spacing_mm=1200,
                                             grid_mm=25, offsets=[[0, 0, 0]] * 3),
                                 planner=s['planner'], controller=s['controller'], precision_stop=s['precision_stop'],
                                 nav_tuning=dict(s['nav_tuning'], local_resolution_m=.025))
                    nav = (await self.client.post('/api/navigation-preview', json=draft)).raise_for_status().json()
                    plan = (await self.client.post('/api/planar/preview', json=draft)).raise_for_status().json()
                    self.assertEqual(nav['costmaps']['local']['resolution'], .025)
                    self.assertEqual(plan['resolution'], .025)
                    self.assertFalse(nav['review']['inactive'])
                    ledger = nav['inventory']
                    for key, field in ledger['fields'].items():
                        if not field['reason'] and key not in draft['nav_tuning']:
                            self.assertIn(key, ledger['defaults'])
                    for key in ('tolerance', 'max_planning_time', 'angle_quantization_bins', 'minimum_turning_radius'):
                        if key in nav['planner'] and key not in draft['nav_tuning']:
                            self.assertEqual(ledger['defaults'][key], nav['planner'][key])
                    if s['planner'] == 'smac' and s['controller'] == 'graceful':
                        self.assertEqual(nav['planner']['minimum_turning_radius'], .65)
                        self.assertNotIn('minimum_turning_radius', plan['settings']['nav_tuning'])
                        self.assertEqual(plan['planner']['minimum_turning_radius'], nav['inventory']['turn']['auto'])
                    self.assertEqual(plan['precision_stop'], s['precision_stop'])
                    self.assertAlmostEqual(nav['goal']['xy_goal_tolerance']*1000, plan['goal_mm'])
                    self.assertAlmostEqual(nav['goal']['yaw_goal_tolerance'], plan['goal_yaw_rad'])
                    if s['planner'] == 'lattice':
                        self.assertTrue(nav['planner']['lattice_filepath'].endswith('_25mm/output.json'))
                    if s['controller'] == 'graceful':
                        self.assertEqual(nav['controllers']['FollowPath']['slowdown_radius'],
                                         s['nav_tuning']['graceful_slowdown_m'])

    async def test_rotation_sampler_tracks_loaded_speed_and_preserves_manual_override(self):
        draft = dict(self.draft, model='mecanum', vehicle_source='design', planner='navfn', controller='dwb',
                     nav_tuning={'local_resolution_m': .025}, size=[840,510,612], speed=1.2, motion={})
        for speed, override, expected in [(100,None,26), (70,None,20), (100,20,20)]:
            draft['structure'] = dict(model='mecanum', values=dict(loaded=True, load_speed_pct=speed))
            if override:
                draft['nav_tuning']['yaw_samples'] = override
            nav = (await self.client.post('/api/navigation-preview', json=draft)).raise_for_status().json()
            self.assertEqual(nav['controllers']['FollowPath']['vtheta_samples'], expected)
            inventory = nav['inventory']
            if not override:
                self.assertEqual(inventory['defaults']['yaw_samples'], expected)
            floor = next(r for r in inventory['rows'] if r['key'] == 'dwb.rotation_floor')
            self.assertEqual(floor['value'] >= nav['goal']['rot_stopped_velocity'], bool(override))
            self.assertEqual(inventory['fields']['yaw_samples']['source'],
                             '项目覆盖' if override else '角速度与停稳门槛推导')

    async def test_payload_changes_radius_and_limits_without_replacing_explicit_values(self):
        d = dict(self.draft, model='mecanum', vehicle_source='design', planner='smac', controller='graceful',
                 size=[840, 510, 612], speed=1.2, motion=dict(linear_accel=.4, lateral=.4),
                 nav_tuning={'local_resolution_m': .025}, static_clearance_m=.1, single_goal=True)
        async def nav():
            return (await self.client.post('/api/navigation-preview', json=d)).raise_for_status().json()
        empty = await nav()
        self.assertEqual(empty['inventory']['turn']['radius'], .65)
        d['size'][0] = 1040
        resized = await nav()
        self.assertGreater(resized['inventory']['turn']['radius'], .65)
        d['structure'] = dict(model='mecanum', values=dict(loaded=True, load_width=870, load_y=100,
                                                          load_speed_pct=70, load_accel_pct=60))
        loaded = await nav()
        turn = loaded['inventory']['turn']
        self.assertGreater(turn['auto'], resized['inventory']['turn']['auto'])
        self.assertEqual(turn['radius'], loaded['planner']['minimum_turning_radius'])
        self.assertAlmostEqual(loaded['forward'], .84)
        self.assertAlmostEqual(loaded['smoother']['max_accel'][0], .24)
        self.assertEqual(loaded['inventory']['defaults']['travel_mode'], 2)
        self.assertTrue(loaded['inventory']['fields']['travel_mode']['locked'])
        rows = {r['key']:r['value'] for r in loaded['inventory']['rows']}
        self.assertEqual((rows['vehicle.load_speed_pct'], rows['vehicle.load_accel_pct']), (70, 60))
        for costmap in loaded['costmaps'].values():
            self.assertEqual(costmap['footprint_padding'], .1)
        d['nav_tuning']['minimum_turning_radius'] = .91
        manual = await nav()
        self.assertEqual((manual['inventory']['turn']['radius'], manual['inventory']['turn']['auto']), (.91, turn['auto']))
        self.assertAlmostEqual(manual['planner']['analytic_expansion_max_length'], 3.64)
        d.update(controller='mppi', planner='navfn', nav_tuning=dict(terminal_range_m=.2,
                 terminal_lateral_speed=.7, local_resolution_m=.025))
        constrained = await nav()
        self.assertAlmostEqual(constrained['controllers']['FollowPath']['terminal_lateral_speed'], .28)
        self.assertEqual(constrained['inventory']['turn']['kind'], 'grid')
        self.assertIn('terminal_lateral_speed', {r['key'] for r in constrained['review']['changes']})

    async def test_station_presets_and_navigation_use_same_gate_parameters(self):
        catalog = self.setup['templates'][0]['station_strategies']
        for name in ('differential', 'mecanum', 'orthogonal_omni', 'dual_steer'):
            main, = (item for item in catalog[name] if item.get('default'))
            self.assertEqual(main['planner'], 'navfn')
            self.assertEqual(main['controller'], 'rpp' if name == 'differential' else 'mppi')
            if name != 'differential':
                self.assertEqual(main['nav_tuning']['travel_mode'], 0)
            for s in catalog[name]:
                with self.subTest(model=name, preset=s['name']):
                    opts = dict(s['nav_tuning'], local_resolution_m=.025)
                    draft = dict(self.draft, model=name, vehicle_source='design', size=[840,510,612],
                                 single_goal=False, static_clearance_m=.1, start=[7.485,1.6,1.57079632679],
                                 layout=dict(opening_deg=65, aisle_mm=3200, machine_spacing_mm=1200,
                                             grid_mm=25, offsets=[[0, 0, 0]] * 3),
                                 stops=[dict(id=n, face=n, gap_mm=145) for n in ['P01A','P02A']],
                                 route=dict(ids=['P01A','P02A']), entry_mm=250, planner=s['planner'],
                                 controller=s['controller'], precision_stop=s['precision_stop'], nav_tuning=opts)
                    nav = (await self.client.post('/api/navigation-preview', json=draft)).raise_for_status().json()
                    plan = (await self.client.post('/api/planar/preview', json=draft)).raise_for_status().json()
                    self.assertTrue(plan['continuous'] and plan['precision_stop'])
                    self.assertFalse(nav['review']['inactive'])
                    self.assertEqual(len(plan['entries']), 2)
                    self.assertEqual(plan['settings']['nav_tuning'], nav['arrival_defaults'] | opts)
                    if s['controller'] == 'graceful' and s['planner'] in ('smac2d', 'lattice') and name == 'differential':
                        self.assertEqual(plan['settings']['nav_tuning']['goal_xy_m'], .05)
                        self.assertAlmostEqual(plan['goal_mm'], 14. if s['planner'] == 'smac2d' else 50.)
                    self.assertAlmostEqual(nav['goal']['xy_goal_tolerance']*1000, plan['goal_mm'])
                    self.assertAlmostEqual(nav['goal']['yaw_goal_tolerance'], plan['goal_yaw_rad'])
                    if s['planner'] == 'lattice':
                        self.assertEqual(nav['planner']['plugin'], 'nav2_smac_planner::SmacPlannerLattice')
                    if s.get('default') and name != 'differential':
                        self.assertEqual(list(nav['controllers']), ['FollowPath'])
                        self.assertIn('MrpAxisCritic', nav['controllers']['FollowPath']['critics'])

    async def test_point_precision_handoff_respects_explicit_overrides(self):
        draft = dict(self.draft, single_goal=True, planner='lattice', controller='mppi',
                     goal=[5., 2.5, 2.09439510239], nav_tuning={})
        for enabled, overrides, expected in [(True, {}, 100.), (False, {}, 1.), (False, {'goal_xy_m': .001}, 1.),
                                             (True, {'goal_xy_m': .04}, 40.)]:
            request = dict(draft, precision_stop=enabled, nav_tuning=overrides)
            result = (await self.client.post('/api/planar/preview', json=request)).raise_for_status().json()
            preview = (await self.client.post('/api/navigation-preview', json=request)).raise_for_status().json()
            self.assertAlmostEqual(preview['goal']['xy_goal_tolerance'] * 1000, expected)
            self.assertAlmostEqual(result['goal_mm'], expected)
            self.assertEqual(result['arrival_profile'], None if enabled else 'point-1mm-v2')
            self.assertEqual(preview['arrival_profile'], result['arrival_profile'])
            self.assertTrue(result['terminal'])

    def test_point_ranking_requires_matching_fixed_and_slice_tuning(self):
        from studio import strategy_evidence as evidence
        from unittest.mock import patch
        common = dict(model='differential', planner='navfn', controller='dwb', mode='on', passed='True')
        fixed = [dict(common, site=s, batch='first', preset='{}', tuning='{}', readback_status='matched')
                 for s in ('open','near')]
        sliced = [dict(common, batch=s, tuning='{}', candidate='', readback='matched', evidence='rechecked')
                  for s in ('pm32-all','pm32-continuous')]
        def sample():
            evidence.point_samples.cache_clear()
            option = dict(planner='navfn',controller='dwb',nav_tuning={})
            return evidence.with_samples('differential', [option])[0]['evidence']
        self.addCleanup(evidence.point_samples.cache_clear)
        with patch.object(evidence, 'records', side_effect=lambda name: sliced if name.startswith('slice-') else fixed):
            self.assertEqual(sample()['on']['passed'], 4)
            sliced[1]['tuning'] = '{"travel_mode":1}'
            self.assertNotIn('on', sample())
            sliced[1]['tuning'] = '{}'
            fixed[0]['preset'] = '{"travel_mode":1}'
            self.assertNotIn('on', sample())

    async def test_template_exposes_vehicle_strategy_catalog(self):
        catalog = self.setup["templates"][0]["strategy_catalog"]
        differential = catalog["differential"]
        default = next(entry for entry in differential if entry.get("default"))
        self.assertEqual(default["name"], "State Lattice Diff + MPPI DiffDrive")
        self.assertTrue(any(entry["controller"] == "rpp" for entry in differential))
        mecanum = catalog["mecanum"]
        self.assertFalse(any(entry["controller"] == "rpp" for entry in mecanum))
        graceful = next(entry for entry in mecanum if entry["controller"] == "graceful")
        self.assertEqual(graceful["nav_tuning"]["travel_mode"], 2)

    async def test_vehicle_check_ignores_route_and_validates_physics(self):
        from vehicle_core.physics import DEFAULTS
        draft=dict(self.draft,goal=self.draft["start"],design_physics=DEFAULTS)
        response=await self.client.post("/api/vehicle-check",json=draft)
        self.assertEqual(response.status_code,200,response.text)
        self.assertEqual((await self.client.post("/api/check",json=draft)).status_code,422)
        for patch in (dict(design_physics=dict(DEFAULTS,body_kg=-1)),dict(vehicle_source="supplier")):
            response=await self.client.post("/api/vehicle-check",json={**draft,**patch})
            self.assertEqual(response.status_code,422)

    async def test_check_all_chassis_before_attach(self):
        from unittest.mock import patch
        for model in ("differential", "mecanum", "orthogonal_omni", "dual_steer"):
            project = await self.save(dict(self.draft, model=model, planner="smac", controller="mppi"))
            result = await self.client.post(f"/api/projects/{project['id']}/prepare?revision=1")
            name = result.raise_for_status().json()["id"]
            path = "/api/preflight/" + name
            report = (await self.client.get(path)).raise_for_status().json()
            self.assertEqual(report["profiles"][0]["model"], model)
            self.assertIn("nav2_smac_planner", report["packages"])
            self.assertIn("nav2_mppi_controller", report["packages"])
            cmd = dict(action="setup", run=name, token="0"*32)
            service = dict(online=True, packages=[], reason="")
            with patch("studio.server.station", return_value=service), patch("studio.server.rpc",return_value={}) as rpc:
                blocked = await self.client.post("/api/kit",json=cmd)
                self.assertEqual(blocked.status_code,422)
                self.assertIn("nav2_mppi_controller",blocked.text)
                rpc.assert_not_called()
                service["packages"] = report["packages"]
                (await self.client.post("/api/kit",json=cmd)).raise_for_status()
                rpc.assert_called_once()
            (self.runs/name/"runner.lock").touch()
            self.assertEqual((await self.client.get(path)).status_code,422)
            self.assertEqual((await self.client.get("/api/runs/0/"+name)).json()["status"],"pending")

    async def test_validation_runs_are_fresh_and_never_auto_start(self):
        for scenario, count in [("chassis",4), ("docking",12), ("async",2), ("shared",2), ("patrol",1)]:
            response = await self.client.post("/api/validation/"+scenario)
            name = response.raise_for_status().json()["id"]
            root = self.runs / name
            self.assertFalse((root/"ros.request").exists())
            self.assertEqual((await self.client.get("/api/runs/0/"+name)).json()["status"],"prepared")
            report = (await self.client.get("/api/preflight/"+name)).raise_for_status().json()
            self.assertEqual(report["count"],count)
            if scenario == "docking":
                self.assertEqual(len(report["profiles"]),4)
                case = verify_run(root/"r00001")
                self.assertTrue(all(p["requested_mm"] == 200 for p in report["profiles"]))
                self.assertEqual(report["profiles"][0]["planned_mm"],round(case.entry_distance*1000))
                self.assertEqual(case.entry_distance,case.settings["comparison"]["entry_plan"]["back_m"])
                self.assertTrue(0 < case.entry_distance <= .2)
            if scenario == "patrol":
                self.assertEqual(len(json.loads((root/"mission.json").read_text())["tasks"]),6)
        self.assertEqual((await self.client.get("/api/start")).json()["projects"],[])

    async def test_versions_and_purge(self):
        self.assertEqual((await self.client.post("/api/dependencies",json=self.draft)).json(),[])
        missing=dict(self.draft,route=dict(ids=["missing"]))
        self.assertIn("missing",(await self.client.post("/api/dependencies",json=missing)).json()[0])
        p = await self.save(self.draft)
        path = "/api/projects/" + p["id"]
        res = await self.client.post("/api/projects?project="+p["id"]+"&revision=1", json=dict(self.draft,name="second"))
        self.assertEqual(res.status_code,200)
        versions = (await self.client.get(path+"/versions")).json()
        self.assertEqual([r["revision"] for r in versions],[2,1])
        self.assertEqual(versions[1]["draft"]["name"],self.draft["name"])
        for r, action in enumerate(["archive","restore","archive","purge"],2):
            (await self.client.post(path+f"/recycle?revision={r}&action={action}")).raise_for_status()
        self.assertEqual((await self.client.get(path+"/versions")).json(),[])

    async def test_selection_snapshot(self):
        import csv
        drafts = [dict(self.draft,planner=p,structure=dict(model=self.draft["model"],values={"loaded":loaded}))
                  for loaded in (False,True) for p in ("navfn","smac")]
        response = await self.client.post("/api/matrix",json=dict(drafts=drafts,screen=False))
        self.assertEqual(response.status_code,200,response.text)
        name = response.json()["id"]
        root = self.runs/name
        rows = json.loads((root/"batch.json").read_text())
        self.assertEqual(len(rows),4)
        url = "/api/preflight/" + name
        self.assertEqual((await self.client.get(url)).raise_for_status().json()["count"],4)
        params = root/rows[-1]["run"]/"nav2.yaml"
        saved = params.read_bytes()
        params.write_bytes(b"changed")
        self.assertEqual((await self.client.get(url)).status_code,422)
        params.write_bytes(saved)
        def export():
            with (root/"results.csv").open("w") as f:
                writer=csv.DictWriter(f,fieldnames=["run","variant","target","model","status","position_error_mm","shortest_yaw_error_deg","sim_s"],extrasaction="ignore")
                writer.writeheader()
                for i,r in enumerate(rows):
                    writer.writerow(dict(r,position_error_mm=1,shortest_yaw_error_deg=.1,sim_s=12-i))
        for r in rows:
            r["status"]="passed"
        export()
        path="/api/runs/0/"+name
        detail=(await self.client.get(path)).json()
        self.assertEqual({r["variant"] for r in detail["ranking"]},{"V001","V002","V003","V004"})
        self.assertEqual([r["variant"] for r in detail["ranking"] if r["load"]=="empty"],["V002","V001"])
        self.assertEqual((await self.client.post("/api/finalists/"+name+"?limit=1")).status_code,422)
        from unittest.mock import patch
        from vehicle_core.batch import roster
        from vehicle_core.batch import summarize
        def evidence(folder,row,*args):
            if folder==root:
                return dict(next(r for r in detail["rows"] if r["run"]==row["run"]))
            return summarize(folder,row,*args)
        with patch("vehicle_core.batch.summarize", side_effect=evidence):
            result=await self.client.post("/api/finalists/"+name+"?limit=1")
            self.assertEqual(result.status_code,200,result.text)
            self.assertEqual({r["variant"] for r in roster(Path(result.json()["path"]))},{"V002","V004"})
        rows.pop()
        export()
        self.assertFalse((await self.client.get(path)).json()["ranking"])

    async def test_supply_gates(self):
        for alternate in (False, True):
            await self.supply_gates(alternate)

    async def supply_gates(self, alternate):
        from types import SimpleNamespace as NS
        from vehicle_core.fleet import load_fleet
        from vehicle_core.model import Pose
        from vehicle_core.supply import A,B,Supply,verify
        from vehicle_core.patrol import reservations
        stops=[dict(id=k,goal_center_map=[x,1.6,0],gap_mm=120) for k,x in zip("取等交待",[11,13,7,5], strict=True)]
        jobs=[[3,1.6,0,9,1.6,0,2],[9,1.6,0,11,1.6,0,1]]
        plan=dict(jobs=jobs,zones=[],auto=False,dispatch="async",supply=True,routes=[None,dict(ids=list("取等交待"))])
        if alternate:
            stops.append(dict(id="备用",goal_center_map=[1.6,1.6,0],gap_mm=120))
            plan["standby"]="备用"
        payload=dict(draft=dict(self.draft,mode="fleet",fleet_plan=plan,stops=stops),
                     jobs=[dict(start=j[:3],goal=j[3:6],priority=j[6]) for j in jobs])
        result=await self.client.post("/api/fleet",json=payload)
        self.assertEqual(result.status_code,200,result.text)
        root=Path(result.json())
        cases=load_fleet(root)
        from unittest.mock import patch
        with patch("studio.server.rpc",return_value={"online":True}) as legacy:
            blocked=await self.client.post("/api/kit",json=dict(action="setup",run=root.name,token="0"*32))
            self.assertEqual(blocked.status_code,422)
            legacy.assert_called_once_with(self.runs)
        channels={}
        for n,c in cases.items():
            v=c.settings["fleet"]["patrol"]
            channels[n]=NS(folder=root/n, model=c.model,group=c.settings["fleet"], scene=NS(case=c,world_from_map=c.map_from_world.inverse()),
                           previous=c.map_from_world.inverse().compose(c.model.base(c.start)),
                           control=NS(visit=0,phase="ready"), released=False, arrival=None,
                           destinations=[c.model.envelope_pose(c.model.base(Pose(*p["goal_center_map"]))) for p in v])
        supply=Supply(channels)
        b=channels[B]
        def tick(t):
            reservations(channels,[A,B],.03,supply.update(t,.03))
        for i,keys in enumerate([["request"],["pickup"],["ready","admit"],["deliver","receive","alternate" if alternate else "reserve"]]):
            b.released=False
            b.control.visit=i
            tick(i*10)
            self.assertFalse(channels[A].released or b.released)
            with self.assertRaises(ValueError):
                supply.confirm("reserve")
            for key in keys:
                supply.confirm(key)
                with self.assertRaises(ValueError):
                    supply.confirm(key)
            tick(i*10+1)
            self.assertTrue(b.released)
            self.assertFalse(channels[A].released)
        b.control.phase="done"
        b.arrival={}
        def stop(i):
            goal=Pose(*(b.group["standby"] if alternate and i==3 else b.group["patrol"][i])["goal_center_map"])
            b.previous=cases[B].map_from_world.inverse().compose(b.model.base(goal))
        stop(2)
        with self.assertRaises(ValueError):
            tick(40)
        stop(3)
        tick(41)
        self.assertTrue(channels[A].released)
        events=json.loads((root/"supply.json").read_text())
        frames=dict(alternate=alternate,first=0,resume=41,dispatch={i:i*10+1 for i in range(4)},arrival={i:i*10+9 for i in range(4)},parked=b.destinations[3])
        args=[frames,{n:c.settings for n,c in cases.items()},{n:c.model for n,c in cases.items()}]
        verify(events,*args)
        frames["resume"]=30
        with self.assertRaises(ValueError):
            verify(events,*args)
        self.assertEqual(len((await self.client.get("/api/runs/0/"+root.name)).json()["supply"]),8)
        plan["routes"][1]["ids"]=list("取等交交")
        self.assertEqual((await self.client.post("/api/fleet/check",json=payload)).status_code,422)

    async def test_repeat_creates_new_verified_runs_never_ros_requests(self):
        self.draft.update(model="dual_steer", planner="smac", controller="mppi", speed=0.72)
        project = await self.save(self.draft)
        path = f"/api/projects/{project['id']}/prepare?revision=1"
        result = (await self.client.post(path)).raise_for_status().json()
        folder = Path(result["path"])
        self.assertEqual(folder.parent, self.runs)
        self.assertNotEqual((await self.client.post(path)).json()["id"], result["id"])
        case = verify_run(folder)
        self.assertAlmostEqual(case.model.forward, 0.72)
        self.assertEqual(case.settings["navigation"], {"planner": "smac", "controller": "mppi"})
        self.assertEqual(case.model.name, "dual_steer")
        self.assertFalse((folder / "ros.request").exists())
        info = (await self.client.get("/api/runs/0/" + folder.name)).json()
        self.assertEqual(info["status"], "prepared")
        self.assertEqual(info["source"], 0)
        self.assertEqual(
            len([row for row in (await self.client.get("/api/runs")).json() if row["source"] == 0]), 2
        )

    async def test_optimistic_revision_and_reopen(self):
        project = await self.save(self.draft)
        self.draft["name"] = "新名称"
        base = "/api/projects?project=" + project["id"] + "&revision=1"
        updated = (await self.client.post(base, json=self.draft)).json()
        self.assertEqual(updated["revision"], 2)
        self.assertEqual((await self.client.post(base, json=self.draft)).status_code, 422)
        self.assertEqual(
            (
                await self.client.post("/api/projects/" + project["id"] + "/prepare?revision=1")
            ).status_code,
            422,
        )
        app = create_app(self.home, self.runs)
        async with httpx.AsyncClient(
            transport=httpx.ASGITransport(app=app),
            base_url="http://localhost",
            headers={"X-MRP-Studio": "1"},
        ) as client:
            self.assertEqual((await client.get("/api/start")).json()["projects"], [updated])

    async def test_custom_configuration_and_changed_file(self):
        original = self.setup["templates"][1]["draft"]
        self.assertEqual(original["model"], "original")
        self.assertEqual((await self.client.post("/api/check", json=original)).json()["speed"], 0.65)
        self.other.write_text("{}")
        self.assertEqual((await self.client.post("/api/check", json=original)).status_code, 422)

    async def test_invalid_pose_and_navigation_cannot_prepare(self):
        for bad in ({"goal": [0, 0, 0]}, {"model": "mecanum", "controller": "rpp"}, {"size": [1, 2, 3]}):
            draft = {**self.draft, **bad}
            self.assertEqual((await self.client.post("/api/check", json=draft)).status_code, 422)
            p = await self.save(draft)
            self.assertEqual(
                (await self.client.post("/api/projects/" + p["id"] + "/prepare?revision=1")).status_code,
                422,
            )
        self.assertEqual(list(self.runs.iterdir()), [])

    async def test_rviz_setting_requires_capability(self):
        url = '/api/station/rviz'
        self.assertEqual((await self.client.post(url, json={'enabled': True})).status_code, 409)
        data = dict(time=time.time(), packages=['rviz2'], parent=str(self.runs), ros='jazzy', rviz_control=True)
        flag = self.runs / '.mrp-station.json'
        flag.write_text(json.dumps(data))
        self.assertEqual((await self.client.post(url, json={'enabled': True})).status_code, 409)
        flag.write_text(json.dumps(dict(data, display=True)))
        for enabled in [True, False]:
            (await self.client.post(url, json={'enabled': enabled})).raise_for_status()
            self.assertEqual(json.loads((self.runs / '.mrp-rviz.json').read_text()), {'enabled': enabled})
        self.assertEqual((await self.client.post(url, json={'enabled': 'false'})).status_code, 422)

    async def test_background_scene_request_is_single_flight(self):
        import asyncio
        from threading import Event
        from unittest.mock import patch
        release = Event()
        def stalled(*args):
            release.wait(5)
            raise ValueError('拒绝加载')
        cmd = dict(action='open', run='r-test', token='0'*32)
        url = '/api/kit/load'
        with patch('studio.server.rpc', side_effect=stalled) as mock:
            try:
                self.assertEqual((await self.client.post(url, json=cmd)).status_code, 202)
                self.assertEqual((await self.client.post(url, json=cmd)).status_code, 409)
                state = (await self.client.get('/api/kit')).json()
                self.assertEqual(state['operation']['run'], 'r-test')
                self.assertGreaterEqual(state['elapsed'], 0)
            finally:
                release.set()
            await asyncio.sleep(.05)
            self.assertEqual(mock.call_count, 1)
        self.assertEqual((await self.client.get('/api/kit')).json()['load_error'], '拒绝加载')

    async def test_launch_explicit_script_once(self):
        from unittest.mock import patch
        self.assertEqual((await self.client.post('/api/kit/launch')).status_code, 409)
        launcher = self.home / 'start.sh'
        launcher.touch(mode=0o700)
        app = create_app(self.home, self.runs, launcher=launcher)
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url='http://127.0.0.1',
                                     headers={'X-MRP-Studio': '1'}) as client:
            with patch('studio.engine.subprocess.Popen') as spawn:
                spawn.return_value.poll.return_value = None
                for started in (True, False):
                    self.assertEqual((await client.post('/api/kit/launch')).json()['started'], started)
                self.assertEqual(spawn.call_count, 1)
                self.assertEqual(spawn.call_args.kwargs['env']['MRP_RUNS'], str(self.runs))
                (self.home / 'isaac-startup.log').write_text('[ext: omni.test-1.0] startup')
                state = (await client.get('/api/kit')).json()
                self.assertTrue(state['starting'])
                self.assertIn('omni.test', state['message'])

    async def test_launch_only_reclaims_abandoned_socket(self):
        import socket
        from tempfile import TemporaryDirectory
        from types import SimpleNamespace
        from unittest.mock import patch
        from fastapi import HTTPException
        from studio.bridge import ENDPOINT
        from studio.engine import Engine

        with TemporaryDirectory(dir='/tmp') as folder, patch('studio.engine.subprocess.Popen') as spawn:
            runs = Path(folder)
            launcher = runs / 'start.sh'
            launcher.touch(mode=0o700)
            engine = Engine(SimpleNamespace(runs=runs, db=runs / 'db'), launcher)
            endpoint = runs / ENDPOINT
            with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as owner:
                owner.bind(str(endpoint))
                self.assertFalse(engine.status(lambda: {'online': False})['can_launch'])
                with self.assertRaises(HTTPException):
                    engine.launch()
            self.assertTrue(engine.status(lambda: {'online': False})['can_launch'])
            self.assertTrue(engine.launch()['started'])
            spawn.assert_called_once()
            self.assertTrue(endpoint.is_socket())  # KitBridge unlinks under flock.

    async def test_station_heartbeat_must_match_time_path_distro(self):
        data = {"time": time.time(), "packages": ["rviz2"], "parent": str(self.runs), "ros": "jazzy"}
        for change in (
            {"time": 0},
            {"time": time.time() + 99},
            {"parent": "/wrong"},
            {"ros": "humble"},
            {},
        ):
            (self.runs / ".mrp-station.json").write_text(json.dumps({**data, **change}))
            self.assertEqual((await self.client.get("/api/station")).json()["online"], not change)

    async def test_scene_preview_and_registration(self):
        url = "/api/scene/" + self.draft["source"]
        scene = (await self.client.post(url)).raise_for_status().json()
        self.assertEqual(len(scene["faces"]), 12)
        layout = scene["defaults"]
        layout["offsets"][0][0] = 120
        moved = (await self.client.post(url, json=layout)).raise_for_status().json()
        self.assertNotEqual(moved["png"], scene["png"])
        self.assertAlmostEqual(
            moved["faces"][0]["station_map"][0] - scene["faces"][0]["station_map"][0], 0.12
        )
        pairs = [dict(a, world=a["map_xy"]) for a in scene["anchors"]]
        result = (await self.client.post("/api/registration", json=pairs)).raise_for_status().json()
        self.assertTrue(result["ok"])
        self.assertEqual((await self.client.post("/api/registration", json=pairs[:2])).status_code, 422)
        site_url = "/api/scene/" + self.setup["templates"][1]["draft"]["source"]
        self.assertEqual((await self.client.post(site_url, json=layout)).status_code, 422)

    async def test_assembly_zip_and_map(self):
        png = (await self.client.get("/api/map/" + self.draft["source"])).json()
        with Image.open(io.BytesIO(base64.b64decode(png["png"]))) as img:
            self.assertAlmostEqual(img.width * png["resolution"], png["width"])
            self.assertAlmostEqual(img.height * png["resolution"], png["height"])
        response = await self.client.post("/api/assembly?archive=true", json=self.draft)
        with ZipFile(io.BytesIO(response.content)) as f:
            self.assertTrue(
                {"index.html", "vehicle.glb", "assembly.FCMacro", "deck.dxf", "parts.csv"}
                <= set(f.namelist())
            )
            self.assertEqual(f.read("vehicle.glb")[:4], b"glTF")

    async def test_offline_and_repeat(self):
        self.assertFalse((await self.client.get("/api/kit")).json()["online"])
        for action, code in [("attach", 503), ("shell", 422)]:
            r = await self.client.post(
                "/api/kit", json={"action": action, "run": "r-offline", "token": "0" * 32}
            )
            self.assertEqual(r.status_code, code)
        project = await self.save(self.draft)
        source = (await self.client.post(f"/api/projects/{project['id']}/prepare?revision=1")).json()
        again = (await self.client.post("/api/repeat/" + source["id"])).raise_for_status().json()
        self.assertNotEqual(source["id"], again["id"])
        self.assertEqual(
            verify_run(Path(again["path"])).settings, verify_run(Path(source["path"])).settings
        )
        self.assertFalse((Path(again["path"]) / "ros.request").exists())

    async def test_workbench_repeat_subsets_and_evidence(self):
        from vehicle_core.batch import completion, roster
        from vehicle_core.course import digest, write_json

        self.draft.update(stops=[{"id": "A", "face": "P01A", "gap_mm": 120}], station_repeats=2)
        project = await self.save(self.draft)
        response = await self.client.post(f"/api/projects/{project['id']}/prepare?revision=1")
        root = Path(response.raise_for_status().json()["path"])
        rows = roster(root)
        self.assertEqual([r["repeat"] for r in rows], [1, 2])
        retry = "/api/repeat/" + root.name + "?subset="
        self.assertEqual((await self.client.post(retry + "remaining")).status_code, 422)
        for i, row in enumerate(rows):
            folder = root / row["run"]
            (folder / "raw_gt.jsonl").write_text("fixture")
            write_json(folder / "isaac_result.json", {"status": "done"})
            write_json(
                folder / "evaluation.json",
                {
                    "status": "failed" if i == 0 else "passed",
                    "case_sha256": digest(folder / "case.json"),
                    "raw_sha256": digest(folder / "raw_gt.jsonl"),
                    "arrival": {"seq": 1},
                },
            )
            write_json(folder / "evaluated.json", completion(folder, row))
            if i == 0:
                self.assertEqual((await self.client.post(retry + "failed")).status_code, 422)
                write_json(root / "halt.json", {"reason": "test"})
                pending = Path(
                    (await self.client.post(retry + "remaining")).raise_for_status().json()["path"]
                )
                self.assertEqual([r["previous_run"] for r in roster(pending)], ["r00002"])
        failed = Path((await self.client.post(retry + "failed")).raise_for_status().json()["path"])
        self.assertEqual([r["previous_run"] for r in roster(failed)], ["r00001"])
        self.assertFalse((failed / "r00001/evaluated.json").exists())
        self.assertTrue((root / "r00001/evaluated.json").exists())
        (root / "r00001/raw_gt.jsonl").write_text("changed")
        self.assertEqual((await self.client.post(retry + "failed")).status_code, 422)

    async def test_browser_and_root_boundaries(self):
        for headers, expected in [
            ({"origin": "https://example.invalid"}, 403),
            ({"host": "example.invalid"}, 400),
            ({"X-MRP-Studio": ""}, 403),
        ]:
            self.assertEqual(
                (await self.client.get("/api/start", headers=headers)).status_code, expected
            )
        self.assertEqual((await self.client.get("/api/runs/0/%2e%2e")).status_code, 404)
        (self.runs / "alias").symlink_to(self.home)
        self.assertEqual((await self.client.get("/api/runs/0/alias")).status_code, 404)
        for extra in ({"source": str(FAB)}, {"usd": "arbitrary.usd"}):
            self.assertEqual(
                (await self.client.post("/api/projects", json={**self.draft, **extra})).status_code, 422
            )

    async def test_supplier_templates_and_limits(self):
        for model in ("differential", "mecanum", "orthogonal_omni", "dual_steer"):
            spec = (await self.client.get("/api/vendor/template/"+model)).raise_for_status().json()
            spec["motion"].update(reverse=.31, linear_accel=.45, fine_speed=.025)
            spec["navigation"] = dict(planner="smac", controller="mppi")
            response = await self.client.post("/api/vendor/spec",json=dict(specification=spec))
            patch = response.raise_for_status().json()
            self.assertEqual(patch["vendor"]["defaults"],[])
            project = await self.save({**self.draft, **patch})
            prepared = await self.client.post(f"/api/projects/{project['id']}/prepare?revision=1")
            case = verify_run(Path(prepared.raise_for_status().json()["path"]))
            self.assertEqual(case.model.name,model)
            self.assertEqual((case.model.reverse,case.model.linear_accel,case.model.fine_speed),(.31,.45,.025))
            self.assertEqual(case.settings["navigation"],spec["navigation"])
        for changes in [dict(motion={"fine_speed":.3}),dict(parameters={"track":True}),
                        dict(navigation={"planner":"smac","controller":"rpp"}),
                        dict(motion={"friction":.1})]:
            bad = await self.client.post("/api/vendor/spec",json=dict(specification={**spec,**changes}))
            self.assertEqual(bad.status_code,422)
        self.assertIn("amr-spec.json",(await self.client.get("/api/vendor/guide")).text)

    async def test_only_supplier_specs_are_accepted(self):
        for path in ("mesh?fmt=urdf&units=m","archive","native","physics"):
            result = await self.client.post("/api/vendor/"+path,content=b"test")
            self.assertIn(result.status_code,(404,405))
        spec = (await self.client.get("/api/vendor/template/differential")).json()
        self.assertNotIn("mesh",spec)
        response = await self.client.post("/api/vendor/spec",json={"specification":spec,"asset":{}})
        self.assertEqual(response.status_code,422)
        self.assertFalse((self.home/"vendor").exists())

    async def test_legacy_asset_is_inert_through_prepare_and_replay(self):
        spec = dict(maker="Demo",product="old",model="differential",size_mm=[840,510,612],
                    speed_m_s=1.2,mesh={"units":"m","rotation":90})
        patch = (await self.client.post("/api/vendor/spec",json={"specification":spec})).raise_for_status().json()
        draft = {**self.draft, **patch}
        draft["vendor"]["asset"] = dict(digest="a"*64,format="urdf",units="m",rotation=90,bundle=True)
        project = await self.save(draft)
        restored = (await self.client.get("/api/start")).json()["projects"][0]["draft"]
        self.assertEqual(restored["vendor"]["asset"],draft["vendor"]["asset"])
        self.assertEqual((await self.client.post("/api/dependencies",json=restored)).json(),[])
        preview = (await self.client.post("/api/assembly/parts?visual=true",json=restored)).raise_for_status().json()
        self.assertGreater(len(preview["parts"]),100)
        run = (await self.client.post(f"/api/projects/{project['id']}/prepare?revision=1")).raise_for_status().json()
        verify_run(Path(run["path"]))
        body = (await self.client.get("/api/runs/0/"+run["id"]+"?geometry=true")).raise_for_status().json()
        self.assertNotIn("vendor",body)
        self.assertEqual(body["assembly"]["parts"],preview["parts"])
        self.assertFalse((self.home/"vendor").exists())

    async def test_fleet_prepare(self):
        from vehicle_core.fleet import members
        payload = dict(draft=self.draft, jobs=[dict(start=[3,1.6,0], goal=[5,1.6,0]),
                                              dict(start=[9,1.6,0], goal=[11,1.6,0])],
                       zones=[dict(kind="junction", bounds=[6,1,8,2])])
        response = await self.client.post("/api/fleet", json=payload)
        self.assertEqual(response.status_code, 200, response.text)
        self.assertEqual(len(members(Path(response.json()))), 2)
        from studio.bridge import run_folder
        root = Path(response.json())
        self.assertEqual(run_folder(self.runs, root.name, advanced=True), root)

    async def test_replay_contact_and_isolation(self):
        folder = self.runs / "trace"
        folder.mkdir()
        path = folder / "raw_gt.jsonl"
        path.write_text("".join(json.dumps(dict(xyz=[i,0,0],xyzw=[0,0,0,1],stamp_ns=i*1000000000,
                                               wheel_rad_s=[1,2],collision_count=min(1,i)))+"\n"
                                for i in range(3)))
        url = "/api/runs/0/trace?trajectory=true"
        frames = (await self.client.get(url)).json()
        self.assertEqual([r["hit"] for r in frames], [False,True,False])
        path.unlink()
        path.symlink_to(self.other)
        self.assertEqual((await self.client.get(url)).status_code,422)

    async def test_integrated_closed_loop_batch(self):
        values=dict(low_front=True,low_rear=True,front_camera=True,side_cameras=True,rear_camera=True,
                    roof_lidar=True,integrated_sensors=True,mounted_navigation=True)
        d=dict(self.draft,model='differential',structure=dict(model='differential',values=values))
        info=(await self.client.post('/api/check',json=d)).raise_for_status().json()
        for axis,expected in zip(('length','width','height'),(840,510,612), strict=True):
            self.assertAlmostEqual(info['envelope_'+axis+'_mm'],expected)
        report=(await self.client.post('/api/navigation-safety',json=d)).raise_for_status().json()
        self.assertIsNone(report['scan']['origin'])
        self.assertEqual(set(report['scan']['sources']),{'scan_low_front','scan_low_rear'})
        batch=(await self.client.post('/api/matrix',json=dict(drafts=[d],screen=False))).raise_for_status().json()
        directory=self.runs/batch['id']/'r00001'
        text=(directory/'nav2.yaml').read_text()
        for topic in ['scan_low_front','scan_low_rear']:
            self.assertEqual(text.count('/robot01/'+topic),2)
        self.assertNotIn('/robot01/scan"',text)
        self.assertTrue(json.loads((directory/'case.json').read_text())['vehicle']['design']['mounted_navigation'])
        for bad in [dict(mode='fleet'),dict(entry_mm=250),dict(design_physics={})]:
            self.assertEqual((await self.client.post('/api/vehicle-check',json=dict(d,**bad))).status_code,422)
        values['scan_loss_pct']=2
        self.assertEqual((await self.client.post('/api/check',json=d)).status_code,422)

    async def test_loaded_sensor_layouts_preserve_goal_and_dimensions(self):
        switches=dict(front_camera=True,roof_lidar=True)
        plan=dict(all=False,nav=False,axes=[[0,0,1]]*3,sensor_layouts=switches,loads=True)
        d=dict(self.draft,model='differential',matrix_plan=plan,mode='matrix')
        grid=(await self.client.post('/api/comparison-grid',json=d)).raise_for_status().json()
        self.assertEqual(len(grid['rows']),6)
        drafts=[]
        for row in grid['rows']:
            fields=dict(row['sensor_values'],loaded=row['loaded'])
            candidate=dict(d,structure=dict(model='differential',values=fields))
            result=(await self.client.post('/api/check',json=candidate)).raise_for_status().json()
            self.assertAlmostEqual(result['envelope_length_mm'],840)
            report=result['sensor_coverage']
            if fields['roof_lidar'] and fields['loaded']:
                self.assertGreater(report['roof_blocked_deg'],0)
            if fields['low_front']:
                self.assertEqual(report['directions']['前进'],100)
            drafts.append(candidate)
        batch=(await self.client.post('/api/matrix',json=dict(drafts=drafts,screen=False))).raise_for_status().json()
        self.assertEqual(batch['total'],6)
        saved=json.loads((self.runs/batch['id']/'studio.json').read_text())
        self.assertEqual(len(saved['sensor_layout_labels']),6)
        url='/api/runs/0/'+batch['id']
        report=(await self.client.get(url)).raise_for_status().json()['sensor_layouts']
        self.assertEqual(len(report),6)
        self.assertEqual(report[0]['roof_blocked_deg'],'')
        self.assertEqual(report[-1]['height_mm'],852)
        self.assertEqual(report[-1]['roof_blocked_deg'],149)
        bad=await self.client.post('/api/comparison-grid',json=dict(d,vehicle_source='supplier'))
        self.assertEqual(bad.status_code,422)

    async def test_mounted_camera_is_frozen_and_visible(self):
        values=dict(front_camera=True,roof_lidar=True,record_rgb=True,mast_height_mm=180)
        d=dict(self.draft,model='differential',structure=dict(model='differential',values=values))
        preview=(await self.client.post('/api/assembly/parts',json=d)).raise_for_status().json()
        self.assertAlmostEqual(preview['dimensions']['envelope_height_mm'],820)
        self.assertTrue(preview['sensors']['record_rgb'])
        batch=(await self.client.post('/api/matrix',json=dict(drafts=[d],screen=False))).raise_for_status().json()
        frozen=json.loads((self.runs/batch['id']/'r00001/case.json').read_text())
        self.assertTrue(frozen['native_sensors']['rgb'])
        self.assertEqual(frozen['vehicle_model']['design']['mast_height_mm'],180)
        values['loaded']=True
        info=(await self.client.post('/api/check',json=d)).raise_for_status().json()
        self.assertGreater(info['sensor_coverage']['roof_blocked_deg'],0)
        values['mast_x_mm']=220
        self.assertEqual((await self.client.post('/api/vehicle-check',json=d)).status_code,422)

    async def test_safety_preview_and_invalid_coverage(self):
        d=dict(self.draft,model='differential',speed=1.2,low_rtf=True,nav_tuning=dict(mark_range_m=.5))
        result=(await self.client.post('/api/navigation-safety',json=d)).raise_for_status().json()
        self.assertTrue(result['errors'])
        self.assertEqual(result['scan']['hz'],10)
        self.assertEqual(len(result['scan']['heights_m']),3)
        self.assertAlmostEqual(result['stopping_m'],1.68)
        for path in ('vehicle-check','navigation-preview','check'):
            self.assertEqual((await self.client.post('/api/'+path,json=d)).status_code,422)
        d['nav_tuning']=dict(mark_range_m=6,local_publish_hz=7,collision_horizon_s=3)
        preview=(await self.client.post('/api/navigation-preview',json=d)).raise_for_status().json()
        self.assertEqual(preview['costmaps']['local']['publish_frequency'],7)
        self.assertEqual(preview['monitor']['FootprintApproach']['time_before_collision'],3)

    async def test_policy_history_and_recalculation(self):
        path = '/api/navigation-presets/'
        d = dict(self.draft,model='differential',controller='rpp',speed=1.2,nav_tuning={'rpp_speed_mps':.8})
        request = dict(draft=d,name='FAB 试验',revision=0,note='测试')
        saved = await self.client.post(path+'save',json=request)
        self.assertEqual(saved.status_code,200,saved.text)
        self.assertEqual((await self.client.post(path+'save',json=request)).status_code,422)
        d['nav_tuning']['rpp_speed_mps']=.4
        d['speed']=.6
        request['revision']=1
        self.assertEqual((await self.client.post(path+'save',json=request)).json()['revision'],2)
        rows = (await self.client.post(path+'list',json=d)).json()
        self.assertEqual([r['revision'] for r in rows],[2,1])
        result = (await self.client.post(path+'compare',params=dict(name=request['name'],revision=1),json=d)).json()
        self.assertEqual(result['policy']['nav_tuning']['rpp_speed_mps'],.8)
        self.assertNotIn('speed',result['policy'])
        for section in ('drift','changes'):
            self.assertTrue(any(r['key'].endswith('desired_linear_vel') and r['after']==.6 for r in result[section]))
        other = dict(d,model='mecanum',controller='dwb')
        self.assertEqual((await self.client.post(path+'list',json=other)).json(),[])

    async def test_dual_axis_frozen_grid(self):
        plan = dict(all=False,nav=False,axes=[[0,0,1]]*3,sweep=dict(key='dwb_sim_time_s',values=[1.,2.]),
                    secondary=dict(key='dwb_path_dist_scale',values=[12.,18.]))
        d = dict(self.draft,model='differential',controller='dwb',matrix_plan=plan)
        grid=(await self.client.post('/api/comparison-grid',json=d)).raise_for_status().json()
        drafts=[dict(d,nav_tuning=row['nav_tuning']) for row in grid['rows']]
        self.assertEqual(len(drafts),4)
        result=(await self.client.post('/api/matrix',json=dict(drafts=drafts,screen=False))).raise_for_status().json()
        root=self.runs/result['id']
        rows=json.loads((root/'batch.json').read_text())
        self.assertEqual(len(rows),4)
        self.assertEqual(len({(root/r['run']/'nav2.yaml').read_text() for r in rows}),4)
        from studio.tests.test_sensitivity import finish
        for i,r in enumerate(rows):
            finish(root,r,seconds=[1,2,3,4][i],clearance=[100,150,110,120][i])
        study=(await self.client.get('/api/runs/0/'+root.name+'?sensitivity=true')).json()
        self.assertEqual(len(study['groups']),4,study)
        self.assertEqual([r['frontier'] for r in study['joint'][0]['rows']],[True,True,False,False])
        self.assertTrue(all(len(g['fixed'])==1 for g in study['groups']))
        plan['secondary']=plan['sweep']
        self.assertEqual((await self.client.post('/api/comparison-grid',json=d)).status_code,422)
        plan.update(sweep=dict(key='rpp_lookahead_m',values=[.2,.3]),secondary=dict(key='rpp_time_s',values=[1,2]))
        self.assertEqual((await self.client.post('/api/comparison-grid',json=dict(d,controller='rpp'))).status_code,422)

    async def test_single_parameter_sweep_freezes_each_variant(self):
        plan = dict(all=False, nav=False, axes=[[0,0,1]]*3,
                    sweep=dict(key='rpp_time_s', values=[1.1,1.7]))
        d = dict(self.draft, model='differential', controller='rpp', matrix_plan=plan,
                 nav_tuning=dict(rpp_lookahead_m=.45, tolerance=.032))
        grid = (await self.client.post('/api/comparison-grid', json=d)).raise_for_status().json()
        drafts = [dict(d, nav_tuning=row['nav_tuning']) for row in grid['rows']]
        self.assertEqual(len(drafts), 2)
        batch = (await self.client.post('/api/matrix', json=dict(drafts=drafts, screen=False))).raise_for_status().json()
        root = self.runs/batch['id']
        rows = json.loads((root/'batch.json').read_text())
        self.assertEqual(len(rows), 2)
        for row, value in zip(rows, [1.1,1.7], strict=True):
            self.assertEqual(row['nav_tuning'], dict(rpp_time_s=value, tolerance=.032))
            yaml = (root/row['run']/'nav2.yaml').read_text()
            self.assertIn(f'lookahead_time: {value}', yaml)
            self.assertIn('use_velocity_scaled_lookahead_dist: true', yaml)
        self.assertIn('rpp_time_s = 1.7', (root/'results.html').read_text())
        from vehicle_core.batch import series
        self.assertEqual(len(series(root)), 2)
        for other in (drafts[0], dict(drafts[1],speed=.51), dict(drafts[1],nav_tuning={'rpp_time_s':1.7})):
            bad = await self.client.post('/api/matrix', json=dict(drafts=[drafts[0],other],screen=True))
            self.assertEqual(bad.status_code,422,bad.text)
        for key, values in [('rpp_time_s',[1,1]), ('rpp_time_s',[0,1]), ('batch_size',[64,128])]:
            plan['sweep'] = dict(key=key,values=values)
            self.assertEqual((await self.client.post('/api/comparison-grid', json=d)).status_code,422)

    async def test_station_rule_frozen_in_batch_and_audit(self):
        rule=dict(source='fixture / v1',offset_x_mm=400,offset_y_mm=20,normal_mm=1,tangent_mm=.5,yaw_deg=.1,gap_error_mm=1)
        d=dict(self.draft,stops=[dict(id='A',face='P01A',gap_mm=120,interface=rule)])
        response=await self.client.post('/api/matrix',json=dict(drafts=[d],screen=False))
        self.assertEqual(response.status_code,200,response.text)
        name=response.json()['id']
        case=json.loads((self.runs/name/'r00001/case.json').read_text())
        self.assertEqual(case['comparison']['target']['interface'],rule)
        audit=(await self.client.get(f'/api/runs/0/{name}?audit=true&member=r00001')).raise_for_status().json()
        self.assertEqual(audit['checks'][0]['status'],'pending')
        self.assertEqual(audit['checks'][0]['source'],rule['source'])
        rule['tangent_mm']=0
        self.assertEqual((await self.client.post('/api/check',json=d)).status_code,422)

    async def test_screen_then_prepare_matrix(self):
        from vehicle_core.batch import roster
        for stops in ([], [dict(id="A",face="P01A",gap_mm=120)]):
            first = dict(self.draft, stops=stops)
            for screen in (True,False):
                response = await self.client.post("/api/matrix", json=dict(
                    drafts=[first,dict(first,planner="smac")],screen=screen))
                self.assertEqual(response.status_code,200,response.text)
                result = response.json()
                self.assertEqual(result["total"],2)
                root = self.runs/result["id"]
                if screen:
                    self.assertFalse((root/"batch.json").exists())
                else:
                    self.assertEqual(len(roster(root)),2)

    async def test_native_frame_and_cleanup(self):
        from unittest.mock import patch

        def capture(parent, action, run, ticket):
            self.assertEqual(action, "frame")
            Image.new("RGB", (8, 4)).save(parent / (".view-" + ticket) / "frame.png")

        with patch("studio.server.rpc", side_effect=capture):
            response = await self.client.get("/api/viewport")
        self.assertEqual(Image.open(io.BytesIO(response.content)).size, (8,4))
        self.assertFalse(list(self.runs.glob(".view-*")))

    async def test_generated_scene_for_replay(self):
        info = (await self.client.post("/api/scene/"+self.draft["source"],json=None)).json()
        layout = info["defaults"]
        layout["offsets"][0][0] = 10
        project = await self.save(dict(self.draft,layout=layout))
        trial = (await self.client.post(f"/api/projects/{project['id']}/prepare?revision=1")).raise_for_status().json()
        geometry = (await self.client.get("/api/runs/0/"+trial["id"]+"?geometry=true")).json()
        self.assertTrue(geometry["scene"].startswith("generated-"))
        self.assertTrue(geometry["wheels"][0]["spinning"])
        self.assertEqual((await self.client.get("/api/usd/"+geometry["scene"])).status_code,200)
        self.assertEqual((await self.client.get("/api/usd/"+geometry["scene"]+"0")).status_code,422)

    async def test_recycle_keeps_runs_and_blocks_stale_writes(self):
        saved = await self.save(self.draft)
        base = "/api/projects/" + saved["id"]
        trial = (await self.client.post(base + "/prepare?revision=1")).raise_for_status().json()
        for n, action in enumerate(["archive","restore","archive","purge"],1):
            url = base + f"/recycle?revision={n}&action={action}"
            self.assertEqual((await self.client.post(url)).status_code, 200)
            self.assertEqual((await self.client.post(url)).status_code, 422)
            state = (await self.client.get("/api/start")).json()
            self.assertEqual(len(state["projects"]),int(action=="restore"))
            self.assertEqual(len(state["trash"]),int(action=="archive"))
        verify_run(Path(trial["path"]))

    async def test_arrival_checker_and_dwb_share_goal_radius(self):
        url = '/api/navigation-preview'
        options = dict(goal_xy_m=.06, goal_yaw_rad=.09, goal_stopped=1, goal_linear_mps=.02,
                       goal_angular_rps=.04, progress_radius_m=.08, smoothing_hz=40)
        draft = dict(self.draft, controller='dwb', model='mecanum', nav_tuning=options)
        data = (await self.client.post(url,json=draft)).raise_for_status().json()
        self.assertEqual(data['goal']['plugin'], 'nav2_controller::StoppedGoalChecker')
        self.assertFalse(data['goal']['stateful'])
        self.assertEqual(data['goal']['rot_stopped_velocity'], .04)
        self.assertEqual(data['smoother']['smoothing_frequency'],40.)
        self.assertEqual(data['progress']['required_movement_radius'], .08)
        writes = {r['key']:r['generated'] for r in data['review']['writes']}
        self.assertEqual(set(writes['goal_xy_m'].values()),{.06})
        self.assertEqual(len(writes['goal_xy_m']),2)
        self.assertEqual(list(writes['goal_linear_mps'].values()), [.02]*2)
        options['goal_stopped'] = 0
        data = (await self.client.post(url,json=draft)).raise_for_status().json()
        self.assertNotIn('trans_stopped_velocity',data['goal'])
        self.assertIn('goal_linear_mps',data['review']['inactive'])
        options['goal_xy_m'] = .11
        self.assertEqual((await self.client.post(url,json=draft)).status_code,422)

    async def test_navigation_registry_matches_profiles_validation_and_grid(self):
        from vehicle_core.nav_config import sweep_keys, tuning
        template = self.setup['templates'][0]
        fields = template['nav_fields']
        self.assertEqual(set(fields), set(template['nav_limits']))
        for key, field in fields.items():
            self.assertEqual(field['bounds'], template['nav_limits'][key])
            self.assertTrue(field['source'] and field['label'] and field['group'])
            self.assertTrue(field['binding'] and field['effect'])
            if field['step'] >= 1:
                with self.assertRaises(ValueError):
                    tuning({'nav_tuning': {key: field['bounds'][0] + .5}})
        for planner in ('navfn', 'smac'):
            for controller in ('dwb','mppi','rpp'):
                self.assertEqual(sweep_keys(planner, controller),
                                 {k for k,v in fields.items() if v['sweep'] and
                                  v['owner'] in (None, planner, controller)})
        for profile in template['profiles'].values():
            for key, field in fields.items():
                if field['group'] not in ('全局规划','局部控制','轨迹评分','到达与停车'):
                    continue
                if field['owner'] in ('hybrid','rpp') and profile['lateral']:
                    continue
                if key in ('vy_samples','mppi_vy_std') and not profile['lateral']:
                    continue
                for name in (('navfn_tolerance','smac_tolerance') if key == 'tolerance' else (key,)):
                    tuning({'nav_tuning': {key: profile[name]}})
        self.assertEqual(fields['angle_quantization_bins']['step'], 2)
        self.assertFalse(fields['vy_samples']['sweep'])

    async def test_terminal_preset_matches_generated_plugin(self):
        options = self.setup['templates'][0]['direct_approach']['mppi']
        draft = dict(self.draft, model='differential', planner='navfn', controller='mppi', nav_tuning=options)
        response = await self.client.post('/api/navigation-preview',json=draft)
        self.assertEqual(response.status_code,200,response.text[:300])
        preview = response.json()
        self.assertEqual(preview['controllers']['FollowPath']['terminal_range'],options['terminal_range_m'])
        self.assertEqual(preview['goal']['xy_goal_tolerance'],options['goal_xy_m'])
        self.assertEqual(preview['goal']['yaw_goal_tolerance'],options['goal_yaw_rad'])
        opts = dict(options, terminal_position_gain=.6, terminal_heading_gain=3.5,
                    progress_radius_m=.12, progress_timeout_s=12.)
        async def check(overrides):
            res = await self.client.post('/api/navigation-preview', json=dict(draft,nav_tuning=overrides))
            return res.raise_for_status().json()
        slow = await check(opts)
        controller = slow['controllers']['FollowPath']
        self.assertEqual(controller['terminal_position_gain'], .6)
        self.assertEqual(controller['terminal_heading_gain'], 3.5)
        self.assertGreater(slow['review']['convergence']['seconds'], 12.)
        self.assertLess((await check(dict(opts,progress_radius_m=.01)))['review']['convergence']['seconds'], 12.)
        native = await check(dict(opts,terminal_range_m=0))
        self.assertIn('terminal_position_gain', native['review']['inactive'])
        self.assertNotIn('terminal_heading_gain',native['controllers']['FollowPath'])
        self.assertIsNone(native['review']['convergence'])
        draft['model'] = 'mecanum'
        draft['controller'] = 'nmpc'
        self.assertEqual((await self.client.post('/api/navigation-preview',json=draft)).status_code,422)

    def test_fleet_replay_requires_common_ticks_even_if_one_robot_finishes_first(self):
        from studio.planar_evidence import verify_fleet_ticks
        def trace(*times):
            return dict(samples=[[t] for t in times])
        verify_fleet_ticks([trace(.02, .04), trace(.02, .04, .06)])
        for peer in (trace(), trace(.02,.05), trace(.04,.06), trace(.02,.04,.04), trace(.02,.04,.31)):
            with self.assertRaises(ValueError):
                verify_fleet_ticks([trace(.02,.04), peer])
        with self.assertRaises(ValueError):
            verify_fleet_ticks([trace(.3), trace(.3)])

    async def test_fleet_rehearsal_freezes_each_profile_and_requires_supported_jobs(self):
        jobs = [[3,1.6,0,5,1.6,0,2], [9,1.6,0,11,1.6,0,1]]
        first = dict(model='differential', size=[840,510,612], speed=.6, planner='navfn', controller='mppi')
        second = dict(first, controller='rpp', nav_tuning=self.setup['templates'][0]['native_rpp_straight'])
        plan = dict(jobs=jobs, profiles=[first,second], auto=False, zones=[])
        draft = dict(self.draft, mode='fleet', fleet_plan=plan, precision_stop=True)
        async def preview(**changes):
            return await self.client.post('/api/planar/preview', json=dict(draft, fleet_plan=dict(plan, **changes)))
        data = (await preview()).raise_for_status().json()
        self.assertEqual([m['controller'] for m in data['members']], ['mppi','rpp'])
        self.assertIs(data['precision_stop'], False)
        self.assertIsNone(data['arrival_profile'])
        enabled = (await preview(precision_stop=True)).raise_for_status().json()
        self.assertTrue(enabled['precision_stop'])
        self.assertTrue(all(m['precision_stop'] for m in enabled['members']))
        self.assertNotEqual(enabled['key'], data['key'])
        self.assertEqual(enabled['members'][0]['goal_mm'], 100)
        selected = dict(draft, **first, fleet_plan=dict(plan, precision_stop=True))
        actual = (await self.client.post('/api/navigation-preview', json=selected)).raise_for_status().json()
        self.assertEqual(actual['goal']['xy_goal_tolerance']*1000, enabled['members'][0]['goal_mm'])
        self.assertAlmostEqual(actual['goal']['yaw_goal_tolerance'], enabled['members'][0]['goal_yaw_rad'])
        # Park single-point path options without changing the underlying single-car draft.
        carry = dict(draft, hybrid_approach='turn', link_grid_goal=True, align_before_goal=True,
                     straighten_pivot=True)
        for route in ('planar/preview', 'navigation-preview'):
            original = (await self.client.post('/api/'+route, json=draft)).raise_for_status().json()
            scoped = (await self.client.post('/api/'+route, json=carry)).raise_for_status().json()
            self.assertEqual(original, scoped)
        self.assertEqual((await self.client.post('/api/planar/preview',
            json=dict(carry, drive_rise_ms=80))).status_code, 422)
        self.assertAlmostEqual(data['members'][0]['goal_yaw_rad'], radians(.01))
        for index in (1, 2):
            self.assertEqual(sum(c['message'].startswith(f'车 {index} · ') for c in data['preflight']), 2)
        self.assertEqual(data['members'][1]['goal_mm'], .01)
        self.assertAlmostEqual(data['members'][0]['box'][2], .84)
        self.assertAlmostEqual(data['members'][0]['box'][3], .51)
        hybrid = dict(first, planner='smac', controller='rpp', nav_tuning={})
        grid = dict(hybrid, planner='smac2d')
        pair = (await preview(profiles=[hybrid, grid])).raise_for_status().json()
        self.assertEqual([m['planner'] for m in pair['members']], ['smac', 'smac2d'])
        self.assertNotEqual(pair['key'], (await preview(profiles=[hybrid, hybrid])).json()['key'])
        plugin = dict(hybrid, nav_tuning=dict(goal_stopped=1, terminal_range_m=.2))
        terminal = (await preview(profiles=[grid, plugin])).raise_for_status().json()
        self.assertFalse(terminal['members'][0]['terminal'])
        self.assertTrue(terminal['members'][1]['terminal'])
        second['speed'] = .55
        self.assertNotEqual((await preview()).json()['key'], data['key'])
        rejected = await self.client.post('/api/planar/project', json=dict(draft=draft, key=data['key']))
        self.assertEqual(rejected.status_code, 409)
        for invalid in (dict(auto=True), dict(missing_goals=[1]), dict(jobs=[jobs[0]]*2),
                        dict(routes=[dict(ids=['S1']),None]), dict(zones=[{'kind':'lane_x'}])):
            self.assertEqual((await preview(**invalid)).status_code, 422)

    async def test_fleet_radius_is_a_preset_suggestion_and_point_checker_is_separate(self):
        draft = dict(self.draft, model='differential', vehicle_source='design', size=[840,510,612],
                     planner='smac', controller='graceful', mode='fleet', single_goal=True,
                     speed=.6, motion=dict(linear_accel=.5), nav_tuning={'graceful_slowdown_m':.18})
        async def preview(**changes):
            return (await self.client.post('/api/navigation-preview', json=dict(draft, **changes))).raise_for_status().json()
        fleet = await preview()
        self.assertEqual(fleet['fleet_graceful_slowdown_m'], .5)
        self.assertEqual(fleet['review']['braking']['distance'], .25)
        self.assertEqual(fleet['controllers']['FollowPath']['slowdown_radius'], .18)
        self.assertNotIn('formal_goal', fleet)
        self.assertNotIn('fleet_graceful_slowdown_m', await preview(model='mecanum'))
        self.assertEqual((await preview(speed=.3))['fleet_graceful_slowdown_m'], .18)
        single = await preview(mode='single', precision_stop=False)
        self.assertNotIn('fleet_graceful_slowdown_m', single)
        self.assertEqual(single['goal']['xy_goal_tolerance'], .00075)
        self.assertNotIn('formal_goal', single)

    async def test_reserved_exchange_and_crossing(self):
        from math import pi
        from studio.planar_evidence import verify_reservations
        first = dict(model='differential', size=[840,510,612], speed=.6, planner='navfn', controller='mppi')
        async def preview(jobs,bays=()):
            plan = dict(jobs=jobs, profiles=[first,first], auto=False, zones=[],bays=bays)
            draft = dict(self.draft,mode='fleet',fleet_plan=plan)
            return await self.client.post('/api/planar/preview', json=draft)
        exchange = [[3,1.6,0,7,1.6,0,2],[7,1.6,pi,3,1.6,pi,1]]
        for invalid in ([], [[5,1.6,pi]], [[5,4,pi]]):
            self.assertEqual((await preview(exchange, invalid)).status_code,422)
        data = (await preview(exchange, [[5,2.85,pi]])).raise_for_status().json()
        plan = data['reservations']
        self.assertEqual(plan['robot01']['after'], ['robot02:clear'])
        self.assertEqual(plan['robot02']['after'], ['robot01:arrived'])
        self.assertEqual(plan['robot02']['bay'], [5,2.85,pi])
        traces = [dict(robot=k,reservation=plan[k],navigation_passed=True,
                       traffic=[dict(event=e,seconds=t) for e,t in events]) for k,events in
                  [('robot01',[('start',2),('arrived',3)]),('robot02',[('clear',1),('start',4),('arrived',5)])]]
        verify_reservations(traces,plan)
        # Nav2 may have succeeded while the centre missed the independent target.
        failed = dict(traces[1], failures=['Final centre outside target'])
        with self.assertRaisesRegex(ValueError, 'reservation sequence'):
            verify_reservations([traces[0],failed], plan)
        verify_reservations([traces[0],dict(failed, traffic=failed['traffic'][:-1])], plan)
        traces[0]['traffic'][0]['seconds'] = .5
        with self.assertRaisesRegex(ValueError,'corridor release'):
            verify_reservations(traces,plan)
        cross = [[3,2.15,0,7,2.15,0,1],[5,1.05,pi/2,5,3.25,pi/2,2]]
        flow = (await preview(cross)).raise_for_status().json()['reservations']
        self.assertEqual(flow['robot01']['after'],['robot02:arrived'])
        self.assertEqual(flow['robot02']['after'],[])

    async def test_native_smac_2d_uses_grid_search_on_differential(self):
        self.assertNotIn('continuous_turn', self.setup['templates'][0])
        opts = dict(smac_cost=3., smac_iterations=4321, reverse_penalty=7., hybrid_forward=0)
        for planner, hybrid in [('smac2d',False), ('smac',True)]:
            data = (await self.client.post('/api/navigation-preview', json=dict(self.draft,
                model='differential', planner=planner, controller='rpp', nav_tuning=opts))).raise_for_status().json()
            plan = data['planner']
            self.assertEqual(plan['plugin'], 'nav2_smac_planner::SmacPlanner'+('Hybrid' if hybrid else '2D'))
            self.assertEqual(plan['max_iterations'],4321)
            self.assertEqual(plan['cost_penalty' if hybrid else 'cost_travel_multiplier'],3.)
            self.assertEqual('minimum_turning_radius' in plan, hybrid)
            self.assertEqual('reverse_penalty' in plan, hybrid)
            follow = data['controllers']['FollowPath']
            self.assertIn('RegulatedPurePursuitController', follow['plugin'])
            self.assertEqual(follow['allow_reversing'],hybrid)
            self.assertEqual(follow['use_rotate_to_heading'],not hybrid)

    async def test_rpp_native_turn_budget(self):
        template = self.setup['templates'][0]
        opts = template['native_rpp_turn']
        async def preview(**changes):
            return await self.client.post('/api/navigation-preview',json=dict(self.draft, model='differential',
                planner='navfn',controller='rpp',nav_tuning=dict(opts,**changes)))
        data = (await preview()).raise_for_status().json()
        self.assertEqual(data['goal']['xy_goal_tolerance'], .000005)
        self.assertLessEqual(data['goal']['yaw_goal_tolerance']*.12 + .000005,.00001)
        self.assertEqual(data['control_hz'],100.)
        self.assertEqual(data['controllers']['FollowPath']['max_angular_accel'], .32)
        self.assertTrue(all(w['generated'] for w in data['review']['writes']))
        for patch in (dict(goal_stopped=0),dict(smoothing_hz=30),dict(terminal_range_m=.00001)):
            self.assertEqual((await preview(**patch)).status_code,422)
        self.assertEqual((await preview(rpp_center_budget=0)).json()['goal']['xy_goal_tolerance'],.00001)

    async def test_project_planar_snapshot(self):
        draft = dict(self.draft, mode='single', single_goal=True, size=[800,500,600],
                     start=[7.485,1.6,0], goal=[9.4,1.6,0], speed=.6, model='differential',
                     nav_tuning={'goal_xy_m':.05,'goal_stopped':1})
        async def preview(**changes):
            response = await self.client.post('/api/planar/preview', json={**draft,**changes})
            self.assertEqual(response.status_code, 200, response.text[:300])
            return response.json()
        data = await preview()
        changed = dict(draft, nav_tuning=dict(draft['nav_tuning'],goal_xy_m=.023))
        self.assertNotEqual((await preview(**changed))['key'], data['key'])
        stale = await self.client.post('/api/planar/project',json={'draft':changed,'key':data['key']})
        self.assertEqual(stale.status_code,409)
        stress = await self.client.post('/api/planar/preview?stress=true',json=draft)
        self.assertNotEqual(data['key'],stress.json()['key'])
        self.assertIsNone(data['disturbance'])
        self.assertEqual(stress.json()['disturbance']['delay_ms'],100)
        dock = await preview(single_goal=False,entry_mm=400,size=[840,510,612],
                             stops=[dict(id='A',face='P01A',gap_mm=120)])
        self.assertEqual(dock['entries'][0]['preferred_mm'],400)
        self.assertAlmostEqual(dock['entries'][0]['back_m'],.16)
        self.assertNotEqual(dock['entries'][0]['gate'],dock['stops'][0][1])
        self.assertNotIn('spin_clear',dock)
        for key in ('missing_start','missing_goal'):
            for endpoint in ('planar/preview','check'):
                res=await self.client.post('/api/'+endpoint,json={**draft,key:True})
                self.assertEqual(res.status_code,422)
        await preview(missing_goal=True,single_goal=False,stops=[dict(id='A',face='P01A',gap_mm=120)])
        self.assertEqual(data['goal_mm'],50)
        self.assertEqual(data['start'],draft['start'])
        self.assertEqual(data['stops'][0][1],draft['goal'])
        self.assertAlmostEqual(data['footprint'][1][0]-data['footprint'][0][0],.8)
        self.assertTrue(data['image'].startswith('data:image/png;base64,'))
        self.assertNotEqual(data['key'],(await preview(speed=.4))['key'])
        stale = await self.client.post('/api/planar/project',json={'draft':dict(draft,speed=.4),'key':data['key']})
        self.assertEqual(stale.status_code,409)
        patrol = await preview(single_goal=False,stops=[{'id':'A','gap_mm':150,'goal_center_map':draft['goal']}],
                               route={'ids':['A'],'cycles':2,'return_home':True})
        self.assertTrue(patrol['continuous'])
        self.assertEqual(len(patrol['stops']),4)
        self.assertEqual(patrol['stops'][-1][1],draft['start'])

    async def test_live_plan_cache_never_hides_a_changed_path(self):
        from fastapi import FastAPI
        from studio.planar import Lab, mount
        lab = Lab(self.home)
        app = FastAPI()
        mount(app, lab, None)
        lab.status = dict(id='one', state='running', live=dict(plan_version='p1', plan=[[1, 2]], yaw=1.))
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url='http://test') as client:
            same = (await client.get('/api/planar/live?plan_version=p1')).raise_for_status().json()
            self.assertEqual(same['live'], dict(plan_version='p1', yaw=1.))
            full = (await client.get('/api/planar/live')).raise_for_status().json()
            self.assertEqual(full['live']['plan'], [[1, 2]])
            lab.status['live'].update(plan_version='p2', plan=[[3, 4]])
            changed = (await client.get('/api/planar/live?plan_version=p1')).raise_for_status().json()
            self.assertEqual(changed['live']['plan'], [[3, 4]])

    async def test_planar_history_loads_only_the_selected_snapshot(self):
        job = 'a' * 32
        data = dict(id=job, planned=2, spec=dict(model='mecanum', controller='mppi'),
                    rows=[dict(failures=[], details='only in full summary')],
                    project=dict(key='frozen', disturbance=True, members=[{}, {}]))

        def save():
            root = self.home / 'planar'
            folder = root / job
            folder.mkdir(parents=True, exist_ok=True)
            temp = folder / 'summary.tmp'
            temp.write_text(json.dumps(data))
            temp.replace(folder / 'summary.json')
            return root

        root = await to_thread(save)
        await to_thread((root / ('b' * 32)).symlink_to, root / job, target_is_directory=True)
        broken = root / ('c' * 32)
        await to_thread(broken.mkdir)
        await to_thread((broken / 'summary.json').write_text, '{}')
        url = '/api/planar/history'
        items = (await self.client.get(url + '?compact=true')).json()
        self.assertEqual(items, [dict(id=job, planned=2, count=1, model='mecanum', controller='mppi',
                                      project_key='frozen', fleet=True, disturbance=True)])
        self.assertEqual((await self.client.get(url)).json(), [data])
        self.assertEqual((await self.client.get(url + '/' + job)).json(), data)
        for invalid in ('x', 'b' * 32, 'c' * 32):
            self.assertEqual((await self.client.get(url + '/' + invalid)).status_code, 422)
        data['rows'].append(dict(failures=['failure']))
        await to_thread(save)
        self.assertEqual((await self.client.get(url + '?compact=true')).json()[0]['count'], 2)
        self.assertEqual((await self.client.get(url + '/' + job)).json(), data)

    async def test_planar_api_guards(self):
        from studio.planar import Trial, command
        import json
        data = dict(scene='corner',model='mecanum',planner='smac',controller='dwb')
        spec = Trial(**data,use_candidate=True)
        self.assertEqual(spec.options()['goal_xy_m'],.05)
        self.assertEqual(spec.options()['travel_mode'],1)
        for overrides in ({}, {'goal_xy_m':.023,'goal_stopped':0}):
            self.assertEqual(Trial(**data, overrides=overrides).options(), overrides)
            forced = Trial(**data, overrides=overrides, tolerance_mm=30).options()
            self.assertEqual(forced, {'goal_xy_m':.03,'goal_stopped':1})
            args = command(Trial(**data, overrides=overrides), 'project')
            self.assertEqual(json.loads(args[args.index('--tuning')+1]), overrides)
        self.assertEqual((await self.client.get('/api/planar')).json()['state'],'idle')
        self.assertEqual((await self.client.get('/api/planar/history')).json(),[])
        for patch in [dict(motion={'length':1}),dict(motion={'fine_speed':.06}),dict(use_candidate=True,motion={'forward':.4}),dict(controller='rpp'),dict(repeat=20),dict(scene='..'),dict(overrides={'unknown':1}),dict(path='/tmp')]:
            res = await self.client.post('/api/planar',json={**data,**patch})
            self.assertEqual(res.status_code,422,res.text)
        self.assertEqual((await self.client.get('/api/planar/trace/invalid/0')).status_code,422)

    async def test_dwb_ratio_limits_forward_not_smoother(self):
        draft = dict(self.draft, model='differential', planner='navfn', controller='dwb',
                     nav_tuning={'dwb_forward_ratio': .5})
        data = (await self.client.post('/api/navigation-preview', json=draft)).raise_for_status().json()
        self.assertAlmostEqual(data['controllers']['FollowPath']['max_vel_x'], data['forward'] * .5)
        self.assertAlmostEqual(data['smoother']['max_velocity'][0], data['forward'])

    async def test_hybrid_direction_couples_rpp_only_for_hybrid(self):
        for planner, expected in [('navfn', None), ('smac', 'DUBIN')]:
            draft = dict(self.draft, model='differential', planner=planner, controller='rpp',
                         nav_tuning={'hybrid_forward': 1, 'reverse_penalty': 3})
            data = (await self.client.post('/api/navigation-preview', json=draft)).raise_for_status().json()
            self.assertEqual(data['planner'].get('motion_model_for_search'), expected)
            self.assertTrue(data['controllers']['FollowPath']['use_rotate_to_heading'])
            self.assertFalse(data['controllers']['FollowPath']['allow_reversing'])
            self.assertTrue(data['controllers']['FollowPath']['use_collision_detection'])
            self.assertEqual(bool(data['review']['writes']), bool(expected))

    async def test_every_registered_override_has_a_generated_destination(self):
        from vehicle_core.nav_config import NAV_FIELDS, SAFETY_FIELDS, editor_profile
        from vehicle_core.model import MODELS
        seen = set()
        for model, planner, controller, fixed in [('differential', 'navfn', 'dwb', False),
                                                   ('differential', 'smac', 'rpp', True),
                                                   ('differential', 'smac', 'rpp', False),
                                                   ('mecanum', 'smac', 'mppi', False),
                                                   ('mecanum', 'smac', 'dwb', False),
                                                   ('mecanum', 'smac', 'graceful', False),
                                                   ('dual_steer', 'lattice', 'nmpc', False)]:
            profile = editor_profile(MODELS[model])
            opts = {k: profile[k] for k in NAV_FIELDS if k in profile}
            opts.update({k: v[0] for k,v in SAFETY_FIELDS.items()})
            opts['goal_stopped'] = 1
            opts['tolerance'] = .04
            base = dict(self.draft, model=model, planner=planner, controller=controller, nav_tuning={})
            safety = (await self.client.post('/api/navigation-safety', json=base)).raise_for_status().json()
            opts.update(safety['defaults'])
            if controller == 'graceful':
                opts['travel_mode'] = 2
            if model == 'differential':
                opts.pop('vy_samples', None)
            if model in ('differential', 'dual_steer') or controller == 'mppi':
                opts['terminal_range_m'] = .2
            if not fixed:
                opts.pop('rpp_lookahead_m', None)
            if controller != 'nmpc':
                for key in [k for k in opts if k.startswith('terminal_nmpc') or k == 'terminal_fine_switch']:
                    opts.pop(key)
            if not MODELS[model].holonomic or not opts.get('terminal_range_m'):
                opts.pop('terminal_lateral_speed', None)
                opts.pop('terminal_lateral_gain', None)
            draft = dict(self.draft, model=model, planner=planner, controller=controller, nav_tuning=opts)
            res = await self.client.post('/api/navigation-preview', json=draft)
            self.assertEqual(res.status_code, 200, res.text[:500])
            for row in res.json()['review']['writes']:
                self.assertTrue(row['generated'], row)
                seen.add(row['key'])
        self.assertEqual(seen, set(NAV_FIELDS))

    async def test_navigation_review_separates_clamps_from_dormant_overrides(self):
        draft = dict(self.draft, speed=.4, planner='navfn', controller='rpp', low_rtf=True,
                     nav_tuning=dict(rpp_speed_mps=.9, batch_size=900, reverse_penalty=4,
                                     rpp_lookahead_m=.3, rpp_time_s=2))
        response = await self.client.post('/api/navigation-preview', json=draft)
        nav = response.raise_for_status().json()
        self.assertFalse(nav['controllers']['FollowPath']['use_velocity_scaled_lookahead_dist'])
        audit = nav['review']
        self.assertEqual(set(audit['inactive']), {'batch_size', 'reverse_penalty', 'rpp_time_s'})
        changes = {x['key']: x for x in audit['changes']}
        self.assertEqual(changes['rpp_speed_mps']['actual'], .4)
        self.assertAlmostEqual(audit['braking']['distance'], .4**2/(2*audit['braking']['decel']))
        self.assertFalse(audit['braking']['explicit'])
        self.assertEqual(audit['braking']['approach'], .6)
        writes = {row['key']:row['generated'] for row in audit['writes']}
        self.assertEqual(set(writes), {'rpp_lookahead_m','rpp_speed_mps'})
        self.assertEqual(writes['rpp_speed_mps'], {'controller_server.FollowPath.desired_linear_vel': .4})
        self.assertNotIn('local_publish_hz', changes)
        draft.update(controller='mppi')
        audit = (await self.client.post('/api/navigation-preview', json=draft)).raise_for_status().json()['review']
        self.assertNotIn('batch_size', [c['key'] for c in audit['changes']])
        self.assertNotIn('batch_size', audit['inactive'])

    def test_graceful_recomputes_offset_centre_over_the_full_hold(self):
        from studio.planar_evidence import verify_graceful
        packet = dict(settings={'planar_profile':'graceful-v1', 'nav_tuning':{'minimum_turning_radius':1.3}},
                      target=[1., 2., 0.], vehicle={'model':'differential'})
        observed = {'controller_server.FollowPath.plugin':'nav2_graceful_controller::GracefulController',
                    'planner_server.GridBased.plugin':'nav2_smac_planner::SmacPlannerHybrid',
                    'planner_server.GridBased.minimum_turning_radius':1.3}
        trace = dict(planar_profile='graceful-v1', navigation_readback=dict(status='matched', observed=observed),
                     native_target_passed=True, execution='planner_controller',
                     elapsed_s=0., at_success=dict(x=1.12,y=2.),
                     samples=[[i/10, 1.12, 2., 0., 0., 0., 0.] for i in range(6)])
        verify_graceful(trace, packet, True)
        for column, value in [(0,.48), (1,1.), (3,.001), (4,.02), (6,.01)]:
            bad = [row.copy() for row in trace['samples']]
            bad[1][column] = value
            with self.assertRaises(ValueError):
                verify_graceful(dict(trace, samples=bad), packet, True)
        # A perfect settled pose cannot rescue a miss at action completion.
        late = dict(trace, at_success=dict(x=1., y=2.), samples=[[-.1, 1., 2., 0., 0., 0., 0.], *trace['samples']], elapsed_s=-.1)
        with self.assertRaisesRegex(ValueError, '导航动作返回'):
            verify_graceful(late, packet, True)
        observed['planner_server.GridBased.plugin'] = 'nav2_smac_planner::SmacPlanner2D'
        with self.assertRaises(ValueError):
            verify_graceful(trace, packet, True)

    async def test_graceful_rehearsal_is_explicit_and_preserves_vehicle_and_target(self):
        for model in ('differential', 'mecanum', 'orthogonal_omni', 'dual_steer'):
            d = dict(self.draft, model=model, controller='dwb', planner='navfn', single_goal=True,
                     speed=.24, stops=[], entry_mm=None, low_rtf=True, nav_tuning={'yaw_samples': 41})
            regular = (await self.client.post('/api/planar/preview', json=d)).raise_for_status().json()
            from vehicle_core.model import MODELS
            from vehicle_core.nav_config import graceful_profile
            d.update(graceful_profile(MODELS[model]))
            run = (await self.client.post('/api/planar/preview', json=d)).raise_for_status().json()
            preview = (await self.client.post('/api/navigation-preview', json=d)).raise_for_status().json()
            self.assertEqual(preview['goal'], run['study']['checker'])
            self.assertEqual(preview['controllers']['FollowPath'], run['study']['controller'])
            self.assertFalse(preview['review']['inactive'])
            self.assertNotIn('study', regular)
            self.assertNotEqual(regular['key'], run['key'])
            self.assertEqual((run['model'], run['start'], run['stops']), (model, d['start'], regular['stops']))
            self.assertEqual(run['settings']['navigation'], {'planner':'smac','controller':'graceful'})
            opts = run['settings']['nav_tuning']
            self.assertNotIn('minimum_turning_radius', opts)
            self.assertEqual(run['planner']['minimum_turning_radius'], preview['inventory']['turn']['auto'])
            offset = abs(MODELS[model].center_x)
            self.assertEqual(opts['goal_xy_m'], .00075 if offset else .001)
            self.assertEqual(opts['goal_yaw_rad'], min(radians(1), .00025/offset) if offset else radians(1))
            self.assertEqual(opts['progress_radius_m'], .005)
            self.assertEqual(opts['progress_timeout_s'], 20.)
            self.assertEqual(preview['progress']['required_movement_radius'], .005)
            self.assertEqual(preview['progress']['movement_time_allowance'], 20.)
            self.assertEqual(run['planner']['max_planning_time'], 8.)
            self.assertFalse(opts.get('terminal_range_m'))
            self.assertFalse(run['settings']['low_rtf'])
            self.assertNotIn('yaw_samples', opts)
            self.assertEqual(run['study']['controller']['v_linear_max'], .24)
            self.assertEqual(run['study']['controller']['v_linear_min'], .000001)
            self.assertEqual(run['study']['controller']['slowdown_radius'], .18 if model == 'differential' else .32)
            self.assertEqual(run['study']['controller']['max_lookahead'], .45 if model == 'differential' else .55)
            self.assertIs(run['study']['controller']['prefer_final_rotation'], True)
            self.assertEqual(run['study']['checker']['xy_goal_tolerance'], opts['goal_xy_m'])
            self.assertEqual(run['study']['checker']['yaw_goal_tolerance'], opts['goal_yaw_rad'])
            self.assertEqual(run['study']['hz'], 50.)
            self.assertEqual(opts.get('travel_mode'), 2 if model in ('mecanum','orthogonal_omni','dual_steer') else None)
            mismatch = await self.client.post('/api/planar/project', json=dict(key=regular['key'], draft=d))
            self.assertEqual(mismatch.status_code, 409)
            d['nav_tuning'].update(graceful_speed_mps=.19, minimum_turning_radius=1.12,
                                   progress_radius_m=.001, progress_timeout_s=90., max_planning_time=30.)
            edited = (await self.client.post('/api/planar/preview', json=d)).raise_for_status().json()
            self.assertNotEqual(edited['key'], run['key'])
            self.assertEqual(edited['study']['controller']['v_linear_max'], .19)
            self.assertEqual(edited['settings']['nav_tuning']['minimum_turning_radius'], 1.12)
            self.assertEqual(edited['settings']['nav_tuning']['progress_radius_m'], .001)
            self.assertEqual(edited['settings']['nav_tuning']['progress_timeout_s'], 90.)
            self.assertEqual(edited['planner']['max_planning_time'], 30.)

    async def test_retired_low_rtf_does_not_change_new_project_trials(self):
        for saved in [True, False]:
            draft = dict(self.draft, model='differential', planner='navfn', controller='dwb',
                         low_rtf=saved, nav_tuning=dict(yaw_samples=41, vx_samples=25))
            data = (await self.client.post('/api/navigation-preview', json=draft)).raise_for_status().json()
            self.assertEqual(data['controllers']['FollowPath']['vtheta_samples'], 41)
            self.assertEqual(data['controllers']['FollowPath']['vx_samples'], 25)
            project = await self.save(draft)
            run = (await self.client.post(f"/api/projects/{project['id']}/prepare?revision=1")).raise_for_status().json()
            self.assertIn('vtheta_samples: 41', (Path(run['path'])/'nav2.yaml').read_text())

    async def test_navigation_preview_reports_caps_and_overrides(self):
        for controller, values, expected in [
            ('rpp', {'rpp_curve_radius_m': .7, 'rpp_approach_dist_m': .4},
             {'regulated_linear_scaling_min_radius': .7, 'approach_velocity_scaling_dist': .4}),
            ('mppi', {'mppi_cost_weight': 4.6, 'mppi_path_angle_weight': 2.8},
             {'CostCritic': {'consider_footprint': True, 'collision_cost': 1000000., 'cost_weight': 4.6},
              'PathAngleCritic': {'cost_weight': 2.8}}),
            ('mppi', {'mppi_temperature': .25, 'mppi_gamma': .02, 'mppi_iterations': 2},
             {'temperature': .25, 'gamma': .02, 'iteration_count': 2}),
            ('dwb', {'dwb_path_forward_m': .14, 'dwb_goal_forward_m': .13, 'dwb_slowing': 4},
             {'PathAlign.forward_point_distance': .14, 'GoalAlign.forward_point_distance': .13,
              'RotateToGoal.slowing_factor': 4.0}),
            ('rpp', {'rpp_min_m': .25, 'rpp_max_m': .85}, {'min_lookahead_dist': .25, 'max_lookahead_dist': .85, 'desired_linear_vel': .5}),
            ('mppi', {'mppi_vx_std': .18, 'mppi_wz_std': .31, 'batch_size': 1200}, {'vx_std': .18, 'wz_std': .31, 'batch_size': 1200}),
            ('dwb', {'dwb_linear_step_m': .02, 'dwb_angular_step_rad': .04}, {'linear_granularity': .02, 'angular_granularity': .04}),
        ]:
            draft = dict(self.draft, speed=1.2, controller=controller, low_rtf=True, nav_tuning=values)
            data = (await self.client.post('/api/navigation-preview', json=draft)).raise_for_status().json()
            self.assertEqual(data['forward'], 1.2)
            for row in data['review']['writes']:
                self.assertTrue(row['generated'], row)
            for key, value in expected.items():
                self.assertEqual(data['controllers']['FollowPath'][key], value)
        draft = dict(self.draft, controller='rpp', nav_tuning={'rpp_min_m': .7, 'rpp_max_m': .4})
        self.assertEqual((await self.client.post('/api/navigation-preview', json=draft)).status_code, 422)

    async def test_static_clearance_override_reaches_costmaps_and_run(self):
        base = (await self.client.post('/api/navigation-preview', json=self.draft)).raise_for_status().json()
        self.assertEqual(base['costmaps']['local']['footprint_padding'], .10)
        for value in (0., .05, .25):
            draft = dict(self.draft, static_clearance_m=value)
            preview = (await self.client.post('/api/navigation-preview', json=draft)).raise_for_status().json()
            self.assertEqual(preview['costmaps']['local']['footprint_padding'], value)
            self.assertEqual(preview['costmaps']['global']['footprint_padding'], value)
            resp = await self.client.post('/api/planar/preview', json=draft)
            if value > .05:
                self.assertEqual(resp.status_code, 422)
                self.assertIn('footprint', resp.json()['detail'])
            else:
                self.assertEqual(resp.status_code, 200, resp.text)
                self.assertEqual(resp.json()['static_clearance_m'], value)
            project = await self.save(draft)
            response = await self.client.post(f"/api/projects/{project['id']}/prepare?revision=1")
            if value > .05:
                self.assertEqual(response.status_code, 422)
            else:
                self.assertEqual(response.status_code, 200, response.text)
                trial = response.json()
                text = (Path(trial['path']) / 'nav2.yaml').read_text()
                self.assertIn(f'footprint_padding: {value}', text)
        self.assertEqual((await self.client.post('/api/navigation-preview', json=dict(self.draft, static_clearance_m=1.2))).status_code, 422)

    async def test_smac_rpp_editor_matches_prepared_run(self):
        template = self.setup['templates'][0]
        profile = template['profiles']['differential']
        self.assertEqual((profile['smac_tolerance'], profile['max_planning_time']), (.02, 4))
        self.assertIn('rpp_time_s', template['nav_limits'])
        values = dict(rpp_time_s=1.8, rpp_speed_mps=.23, reverse_penalty=3.5, minimum_turning_radius=.42)
        project = await self.save(dict(self.draft, planner='smac', controller='rpp', nav_tuning=values))
        trial = (await self.client.post(f"/api/projects/{project['id']}/prepare?revision=1")).raise_for_status().json()
        text = (Path(trial['path'])/'nav2.yaml').read_text()
        for item in ('lookahead_time: 1.8', 'desired_linear_vel: 0.23', 'reverse_penalty: 3.5',
                     'minimum_turning_radius: 0.42', 'use_velocity_scaled_lookahead_dist: true'):
            self.assertIn(item, text)

    async def test_motion_and_navigation_reach_frozen_parameters(self):
        for controller, expected in [("dwb","sim_time: 2.35"), ("mppi","time_steps: 53"),
                                     ("rpp","lookahead_dist: 0.62")]:
            draft = dict(self.draft, controller=controller, low_rtf=False,
                         motion={"reverse":.31,"linear_accel":.42},
                         nav_tuning={"tolerance":.032,"dwb_sim_time_s":2.35,
                                     "mppi_time_steps":53,"rpp_lookahead_m":.62})
            p = await self.save(draft)
            trial = (await self.client.post(f"/api/projects/{p['id']}/prepare?revision=1")).raise_for_status().json()
            path = Path(trial["path"])
            self.assertEqual(verify_run(path).model.reverse,.31)
            nav = (path/"nav2.yaml").read_text()
            for item in (expected, "tolerance: 0.032","0.42"):
                self.assertIn(item, nav)
        for values in ({"mppi_time_steps":2.2},{"batch_size":999999},{"bad":0}):
            self.assertEqual((await self.client.post("/api/check",json=dict(self.draft,nav_tuning=values))).status_code,422)

    async def test_fleet_travel_modes_are_per_vehicle(self):
        from vehicle_core.fleet import load_fleet
        jobs = [[3,1.6,0,5,1.6,0,2],[9,1.6,0,11,1.6,0,1]]
        profiles = [dict(model=m, size=[840,510,612], speed=.8, planner="navfn", controller="mppi",
                         nav_tuning=opts) for m,opts in [("dual_steer",{}),("mecanum",{"travel_mode":1})]]
        plan = dict(jobs=jobs, profiles=profiles, zones=[], auto=False, dispatch="async")
        draft = dict(self.draft, mode="fleet", fleet_plan=plan)
        await self.save(draft)
        restored = (await self.client.get("/api/start")).json()["projects"][0]["draft"]
        payload = dict(draft=restored, jobs=[dict(start=j[:3],goal=j[3:6],priority=j[-1]) for j in jobs])
        response = await self.client.post("/api/fleet",json=payload)
        self.assertEqual(response.status_code,200,response.text)
        root = Path(response.json())
        cases = load_fleet(root)
        for name, policy, motion in [("robot01","axis","Omni"),("robot02","omni","Omni")]:
            self.assertEqual(cases[name].settings["travel_policy"],policy)
            self.assertIn(f'motion_model: "{motion}"', (root/name/"nav2.yaml").read_text())

    async def test_independent_fleet_profiles(self):
        from vehicle_core.fleet import load_fleet
        jobs = [[3,1.6,0,5,1.6,0,2],[9,1.6,0,11,1.6,0,1]]
        profiles = [
            dict(model="differential", size=[840,510,612],speed=.73,planner="navfn",
                 controller="rpp", motion={"reverse":.27},nav_tuning={"rpp_lookahead_m":.63}),
            dict(model="mecanum",size=[820,530,660],speed=.91,planner="smac",
                 controller="mppi",nav_tuning={"mppi_time_steps":51,"batch_size":670}),
        ]
        plan = dict(jobs=jobs,profiles=profiles,zones=[],auto=False)
        draft = dict(self.draft,mode="fleet",fleet_plan=plan,low_rtf=False,
                     nav_tuning={"tolerance":.43})
        await self.save(draft)
        restored = (await self.client.get("/api/start")).json()["projects"][0]["draft"]
        payload = dict(draft=restored, jobs=[dict(start=j[:3],goal=j[3:6],priority=j[-1]) for j in jobs])
        before = list(self.runs.iterdir())
        check = await self.client.post("/api/fleet/check",json=payload)
        self.assertEqual(check.status_code,200,check.text)
        self.assertEqual([r["controller"] for r in check.json()],["rpp","mppi"])
        self.assertEqual(list(self.runs.iterdir()),before)
        response = await self.client.post("/api/fleet",json=payload)
        self.assertEqual(response.status_code,200,response.text)
        root = Path(response.json())
        cases = load_fleet(root)
        for i, (name,case) in enumerate(cases.items()):
            profile = profiles[i]
            self.assertEqual(case.model.name,profile["model"])
            self.assertAlmostEqual(case.model.forward,profile["speed"])
            self.assertAlmostEqual(case.model.width,profile["size"][1]/1000)
            self.assertEqual(case.settings["navigation"],{k:profile[k] for k in ("planner","controller")})
            self.assertEqual(case.settings["nav_tuning"],profile["nav_tuning"])
            yaml = (root/name/"nav2.yaml").read_text()
            self.assertIn(["lookahead_dist: 0.63","time_steps: 51"][i],yaml)
            self.assertNotIn("tolerance: 0.43",yaml)
        self.assertAlmostEqual(cases["robot01"].model.reverse,.27)
        rows = (await self.client.get("/api/runs/0/"+root.name)).json()["rows"]
        self.assertEqual([(r["model"],r["planner"],r["controller"]) for r in rows],
                         [("differential","navfn","rpp"),("mecanum","smac","mppi")])
        payload["jobs"].reverse()
        mismatch = await self.client.post("/api/fleet/check",json=payload)
        self.assertEqual(mismatch.status_code,422)
        self.assertIn("不同步",mismatch.text)
        payload["jobs"].reverse()
        restored["fleet_plan"]["profiles"][1]["controller"]="rpp"
        bad = await self.client.post("/api/fleet",json=payload)
        self.assertEqual(bad.status_code,422)
        self.assertIn("车辆 2",bad.text)
        restored["fleet_plan"]["profiles"].pop()
        self.assertEqual((await self.client.post("/api/projects",json=restored)).status_code,422)

    async def test_play_rechecks_attached_state_before_rpc(self):
        from unittest.mock import patch
        project = await self.save(self.draft)
        prepared = await self.client.post(f"/api/projects/{project['id']}/prepare?revision=1")
        name = prepared.json()["id"]
        packages = (await self.client.get("/api/preflight/"+name)).json()["packages"]
        root = self.runs/name
        (root/"runner.lock").touch()
        cmd = dict(action="play",run=name,token="0"*32)
        with patch("studio.server.station",return_value=dict(online=True,packages=packages,reason="")), \
             patch("studio.server.rpc",return_value={}) as rpc:
            self.assertEqual((await self.client.post("/api/kit",json=cmd)).status_code,200)
            (root/"halt.json").write_text("{}")
            blocked = await self.client.post("/api/kit",json=cmd)
            self.assertEqual(blocked.status_code,422)
            self.assertIn("已中止",blocked.text)
            self.assertEqual((await self.client.post("/api/kit",json=dict(cmd,run="../wrong"))).status_code,422)
            rpc.assert_called_once()

    async def test_saved_fleet_cannot_be_prepared_as_single(self):
        project = await self.save(dict(self.draft,mode="fleet"))
        response = await self.client.post(f"/api/projects/{project['id']}/prepare?revision=1")
        self.assertEqual(response.status_code,422)
        self.assertIn("单车任务",response.text)

    async def test_fleet_project_can_start_with_only_first_vehicle(self):
        job = [*self.draft["start"], *self.draft["goal"], 1]
        profile = dict(model="differential", size=[840,510,612], speed=.8,
                       planner="navfn", controller="dwb")
        plan = dict(jobs=[job], profiles=[profile], routes=[None],
                    zones=[], auto=False, dispatch="async")
        project = await self.save(dict(self.draft, mode="fleet", fleet_plan=plan))
        restored = (await self.client.get("/api/start")).json()["projects"][0]["draft"]
        self.assertEqual(restored["mode"], "fleet")
        self.assertEqual(restored["fleet_plan"]["jobs"], [job])
        response = await self.client.post(
            f"/api/projects/{project['id']}/prepare-fleet?revision=1")
        self.assertEqual(response.status_code,422)
        self.assertIn("至少两台车",response.text)

    async def test_fleet_preparation_uses_saved_revision(self):
        jobs = [[3,1.6,0,5,1.6,0,2],[9,1.6,0,11,1.6,0,1]]
        for dispatch in ("async", "rounds"):
            plan = dict(jobs=jobs, zones=[], auto=False, dispatch=dispatch)
            project = await self.save(dict(self.draft, mode="fleet", fleet_plan=plan))
            url = f"/api/projects/{project['id']}/prepare-fleet?revision="
            self.assertEqual((await self.client.post(url+"2")).status_code, 422)
            result = (await self.client.post(url+"1")).raise_for_status().json()
            root = Path(result["path"])
            self.assertEqual(root.name, result["id"])
            self.assertTrue(await to_thread(Path(result["usd"]).is_file))
            import json
            meta = json.loads((root/"studio.json").read_text())
            self.assertEqual((meta["project"], meta["revision"]), (project["id"], 1))
            self.assertEqual(meta["draft"]["fleet_plan"]["jobs"], jobs)
            self.assertEqual(len(meta["members"]), 2)

    async def test_scene_and_fleet_must_match(self):
        jobs = [[3,1.6,0,5,1.6,0,2],[9,1.6,0,11,1.6,0,1]]
        plan = dict(jobs=jobs, zones=[], auto=False)
        payload = dict(draft=dict(self.draft, mode="fleet", fleet_plan=plan),
                       jobs=[dict(start=j[:3],goal=j[3:6],priority=j[-1]) for j in jobs])
        for patch in [dict(auto=True),dict(zones=[dict(kind="lane_x",bounds=[3,1,5,2])]),
                      dict(jobs=list(reversed(payload["jobs"])))]:
            for url in ("/api/fleet/check", "/api/fleet"):
                response = await self.client.post(url, json={**payload, **patch})
                self.assertEqual(response.status_code,422,response.text)
                self.assertIn("不同步",response.text)

    async def test_station_target_ignores_unused_goal(self):
        from vehicle_core.course import read_json
        stops = [dict(id="装配位",goal_center_map=[5,1.6,0],gap_mm=120)]
        draft = dict(self.draft,start=[3,1.6,0],goal=[7,1.6,0],stops=stops,route=dict(ids=["装配位"]))
        project = await self.save(draft)
        response = await self.client.post(f"/api/projects/{project['id']}/prepare?revision=1")
        self.assertEqual(response.status_code,200,response.text)
        root=Path(response.json()["path"])
        tasks=read_json(root/"mission.json")["tasks"]
        self.assertEqual([t["goal_center_map"] for t in tasks],[[5,1.6,0]])
        self.assertEqual((await self.client.get("/api/preflight/"+root.name)).status_code,200)

    async def test_patrol(self):
        from studio.bridge import run_folder
        from vehicle_core import course, mission
        stops = [dict(id=k, goal_center_map=[x,1.6,0],gap_mm=120) for k,x in zip("ABCD",[5,7,11,13], strict=True)]
        draft = dict(self.draft, start=[3,1.6,0], stops=stops, route=dict(ids=["B","A"],cycles=2,return_home=True))
        p = await self.save(draft)
        check = await self.client.post("/api/check",json=draft)
        self.assertEqual(check.status_code,200,check.text)
        result = await self.client.post(f"/api/projects/{p['id']}/prepare?revision=1")
        self.assertEqual(result.status_code,200,result.text)
        root = Path(result.json()["path"])
        self.assertEqual(run_folder(self.runs,root.name,advanced=True),root)
        self.assertEqual((await self.client.get("/api/preflight/"+root.name)).status_code,200)
        state = course.read_json(root/"mission.json")
        self.assertEqual([t["comparison"]["target"]["id"] for t in state["tasks"]],["B","A","返回起点"]*2)
        draft["route"] = dict(ids=["A"],cycles=2)
        self.assertEqual((await self.client.post("/api/check",json=draft)).status_code,422)
        jobs = [[3,1.6,0,5,1.6,0,2],[9,1.6,0,11,1.6,0,1]]
        plan = dict(jobs=jobs, zones=[],auto=False,routes=[dict(ids=["A","B"],cycles=2),dict(ids=["C"],return_home=True)],
                    profiles=[dict(model=m,size=[810,510,650],speed=.8,planner="navfn",controller="dwb",
                                   nav_tuning={"tolerance":v}) for m,v in [("differential",.04),("mecanum",.09)]])
        payload = dict(draft=dict(draft,mode="fleet",fleet_plan=plan),
                       jobs=[dict(start=j[:3],goal=j[3:6],priority=j[-1]) for j in jobs])
        original = plan["routes"][1]
        plan["routes"][1] = dict(ids=["B"])
        blocked = await self.client.post("/api/fleet/check",json=payload)
        self.assertIn("最终停车位重叠",blocked.text)
        plan["routes"][1] = original
        result = await self.client.post("/api/fleet/check",json=payload)
        self.assertEqual(result.status_code,200,result.text)
        self.assertEqual([r["visits"] for r in result.json()],[4,2])
        result = await self.client.post("/api/fleet",json=payload)
        self.assertEqual(result.status_code,200,result.text)
        root = Path(result.json())
        self.assertEqual(run_folder(self.runs,root.name,advanced=True),root)
        previous = {}
        for i in range(4):
            state = course.read_json(root/"mission.json")
            leg = mission.verify_leg(root,state)
            jobs = state["rounds"][-1]["jobs"]
            proofs = {}
            for name in jobs:
                path = (leg/name if len(jobs)>1 else leg)/"case.json"
                case = course.read_json(path)
                self.assertEqual(case["nav_tuning"]["tolerance"],.04 if name=="robot01" else .09)
                self.assertEqual(case["comparison"]["target"]["id"], ("ABAB" if name=="robot01" else ["C","返回起点"])[i])
                if i:
                    self.assertEqual(case["start_center_map"],previous[name]["final_center_map"])
                pose = case["goal_center_map"][:]
                pose[0] += .0001
                proofs[name] = dict(status="passed",final_center_map=pose,case_sha256=course.digest(path),
                                    position_error_mm=.1,shortest_yaw_error_deg=i*.01)
            previous = proofs
            evidence = dict(status="passed",robots=proofs) if len(jobs)>1 else proofs["robot01"]
            course.write_json(leg/"evaluation.json",evidence)
            mission.finish(root,state,evidence)
        self.assertEqual(len(course.read_json(root/"complete.json")["done"]),6)
        rows = (await self.client.get("/api/runs/0/"+root.name)).json()["rows"]
        self.assertEqual(len(rows),6)
        self.assertIn("第 2 圈",rows[3]["target"])
        self.assertAlmostEqual(rows[3]["shortest_yaw_error_deg"],.03)
        self.assertAlmostEqual(rows[-1]["shortest_yaw_error_deg"],.01)
        self.assertAlmostEqual(rows[-1]["position_error_mm"],.1)

    async def test_async_patrol_keeps_each_vehicle_and_frozen_visits(self):
        from vehicle_core import course, fleet
        from studio.bridge import run_folder
        self.assertEqual(self.draft["size"], [840,510,612])
        for model in ("differential","dual_steer","mecanum","orthogonal_omni"):
            response = await self.client.post("/api/check",json=dict(self.draft,model=model))
            self.assertEqual(response.status_code,200,response.text)
        stops = [dict(id=k,goal_center_map=[x,1.6,0],gap_mm=120) for k,x in zip("ABC",[5,7,11], strict=True)]
        jobs = [[3,1.6,0,5,1.6,0,2],[9,1.6,0,11,1.6,0,1]]
        profiles = [dict(model=m,size=self.draft["size"],speed=.8,planner=p,controller=c)
                    for m,p,c in [("differential","navfn","rpp"),("mecanum","smac","mppi")]]
        plan = dict(jobs=jobs,zones=[],auto=False,dispatch="async",profiles=profiles,
                    routes=[dict(ids=["A","B"],cycles=2),dict(ids=["A","C"])])
        payload = dict(draft=dict(self.draft,stops=stops,mode="fleet",fleet_plan=plan),
                       jobs=[dict(start=j[:3],goal=j[3:6],priority=j[-1]) for j in jobs])
        before = list(self.runs.iterdir())
        result = await self.client.post("/api/fleet/check",json=payload)
        self.assertEqual(result.status_code,200,result.text)
        self.assertEqual([r["visits"] for r in result.json()],[4,2])
        self.assertEqual(list(self.runs.iterdir()),before)
        result = await self.client.post("/api/fleet",json=payload)
        self.assertEqual(result.status_code,200,result.text)
        root = Path(result.json())
        self.assertEqual(run_folder(self.runs,root.name,advanced=True),root)
        report = (await self.client.get("/api/preflight/"+root.name)).raise_for_status().json()
        self.assertEqual(report["count"],2)
        self.assertIn("nav2_regulated_pure_pursuit_controller",report["packages"])
        self.assertIn("nav2_mppi_controller",report["packages"])
        marker = root/"robot02"/"ros_trial.started"
        marker.touch()
        self.assertEqual((await self.client.get("/api/preflight/"+root.name)).status_code,422)
        marker.unlink()
        self.assertFalse((root/"mission.json").exists())
        cases = fleet.load_fleet(root)
        for i, case in enumerate(cases.values()):
            self.assertEqual(case.settings["navigation"]["controller"],profiles[i]["controller"])
            self.assertEqual((case.model.length,case.model.width,case.model.height),(.84,.51,.612))
            visits = case.settings["fleet"]["patrol"]
            self.assertEqual([v["comparison"]["target"]["id"] for v in visits],list(["ABAB","AC"][i]))
        rows = (await self.client.get("/api/runs/0/"+root.name)).json()["rows"]
        self.assertEqual(len(rows),6)
        self.assertEqual(rows[-1]["controller"],"mppi")
        self.assertIn("第 2 圈",rows[2]["target"])
        case = cases["robot01"]
        case.settings["fleet"]["patrol"][-1]["goal_center_map"][0] += 1
        with self.assertRaisesRegex(ValueError,"patrol goal"):
            course.load_case(root/"robot01/case.json",case.settings)
        plan["routes"][1] = dict(ids=["B"])
        self.assertIn("最终停车位重叠",(await self.client.post("/api/fleet/check",json=payload)).text)

    async def test_delete_checks_engine_even_when_status_fails(self):
        from unittest.mock import patch

        project = await self.save(self.draft)
        prepared = await self.client.post(f"/api/projects/{project['id']}/prepare?revision=1")
        name = prepared.raise_for_status().json()["id"]
        with patch('studio.server.rpc') as rpc:
            for error in (TimeoutError(), ValueError("invalid reply")):
                rpc.side_effect = error
                result = await self.client.post('/api/runs/delete', json={'name': name})
                self.assertEqual(result.status_code, 503)
            rpc.side_effect = None
            for state in ({'pending': name}, {'controlled': True, 'run': name}, {'busy': True, 'controlled': False}):
                rpc.return_value = state
                result = await self.client.post('/api/runs/delete', json={'name': name})
                self.assertEqual(result.status_code, 422)
            self.assertTrue((self.runs / name).is_dir())
            rpc.return_value = {'controlled': False, 'busy': False, 'run': name}
            (await self.client.post('/api/runs/delete', json={'name': name})).raise_for_status()

    async def test_recycle_preserves_linked_evidence_and_supports_screen(self):
        import sqlite3
        from contextlib import closing

        project = await self.save(self.draft)
        prepared = await self.client.post(f"/api/projects/{project['id']}/prepare?revision=1")
        name = prepared.raise_for_status().json()["id"]
        bench = self.runs / 'bench'
        bench.mkdir()
        (bench / 'dynamics.json').write_text(json.dumps({'run': str(self.runs / name)}))
        result = await self.client.post('/api/runs/delete', json={'name': name})
        self.assertEqual(result.status_code, 422)
        self.assertIn('bench', result.text)
        (await self.client.post('/api/runs/delete', json={'name': 'bench'})).raise_for_status()
        with closing(sqlite3.connect(self.home / 'studio.sqlite3')) as db, db:
            db.execute('INSERT INTO acceptance_runs(id) VALUES (?)', (name,))
        result = await self.client.post('/api/runs/delete', json={'name': name})
        self.assertEqual(result.status_code, 422)
        self.assertTrue((self.runs / name).is_dir())
        screen = self.runs / 'screen'
        screen.mkdir()
        (screen / 'screen.json').write_text('[{"screened": true}]')
        (await self.client.post('/api/runs/delete', json={'name': 'screen'})).raise_for_status()
        self.assertFalse(screen.exists())

    async def test_delete_run_moves_to_trash_and_validates(self):
        project = await self.save(self.draft)
        prepared = await self.client.post(f"/api/projects/{project['id']}/prepare?revision=1")
        name = prepared.raise_for_status().json()["id"]
        self.assertTrue((self.runs / name).is_dir())
        for bad in ("", ".", "..", "../x", ".hidden"):
            r = await self.client.post("/api/runs/delete", json={"name": bad})
            self.assertEqual(r.status_code in (404, 422), True, (bad, r.text))
        self.assertEqual((await self.client.post("/api/runs/delete", json={"name": "missing"})).status_code, 404)
        trash = self.home / "trash-runs"
        self.assertFalse(trash.exists() and (trash / name).exists())
        result = (await self.client.post("/api/runs/delete", json={"name": name})).raise_for_status().json()
        self.assertEqual(result["id"], name)
        self.assertFalse((self.runs / name).exists())
        moved = Path(result["trash"])
        self.assertTrue(await to_thread(moved.is_dir) and moved.parent == trash)
        rows = (await self.client.get("/api/runs")).json()
        self.assertFalse([r for r in rows if r["source"] == 0])

    def test_explicit_scene_paths_override_defaults(self):
        from studio.__main__ import scene_paths
        alias = self.home / 'alias.json'
        alias.symlink_to(self.other)
        self.assertEqual(scene_paths([alias, self.other], FAB), [self.other])
        self.assertEqual(scene_paths([], FAB), [FAB.resolve()])

    async def test_failed_physics_preparation_leaves_no_partial_run(self):
        from unittest.mock import patch
        source = self.runs / 'r-1234567890'
        source.mkdir()
        (source / 'manifest.json').write_text('{}')
        before = set(self.runs.iterdir())
        def fail(config, root):
            root.mkdir()
            (root / 'dynamics.json').write_text('{')
            raise ValueError('partial')
        with patch('studio.server.read_run', return_value={'kind':'single','status':'passed'}), \
                patch('isaac_runtime.dynamics.prepare', side_effect=fail):
            result = await self.client.post('/api/physics/' + source.name, json={})
        self.assertEqual(result.status_code, 422)
        self.assertIn('partial', result.text)
        self.assertEqual(set(self.runs.iterdir()), before)

    async def test_physics_requires_passed_single(self):
        project = await self.save(self.draft)
        prepared = await self.client.post(f"/api/projects/{project['id']}/prepare?revision=1")
        name = prepared.raise_for_status().json()["id"]
        result = await self.client.post(f"/api/physics/{name}", json={})
        self.assertEqual(result.status_code, 422)
        self.assertIn("仅支持已通过的单车试验", result.text)
        self.assertFalse((self.runs / ".studio-scenes").exists())
