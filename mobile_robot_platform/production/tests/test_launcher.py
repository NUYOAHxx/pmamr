import importlib.util
import json
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import MagicMock, Mock, patch

from test_production import Files, ROOT
from evaluation.dashboard import generate
from vehicle_core import launcher, station
from vehicle_core.carter import navigation_model
from vehicle_core.course import digest, read_json, verify_run, write_json
from vehicle_core.model import MODELS, recorded_model


class Launch(Files):
    def setUp(self):
        super().setUp()
        self.job = self.work/'job.json'
        self.data = dict(course=self.course.name, variants=[dict(id='D',vehicle=dict(model='differential'))],
                         targets=[dict(id='A',goal_center_map=[.7,0,0]),dict(id='B',goal_center_map=[.5,0,0])])
        write_json(self.job,self.data)

    def test_speed_and_legacy_replay(self):
        self.assertEqual(navigation_model().forward,.8)
        for model in MODELS.values():
            self.assertEqual((model.forward,model.reverse,model.fine_speed),(1.2,.5,.05))
            old = dict(vehicle=dict(model=model.name),vehicle_model=dict(model.snapshot(),forward=.8))
            self.assertEqual(recorded_model(old).forward,.8)
            old['vehicle_model']['forward'] = .7
            with self.assertRaises(ValueError):
                recorded_model(old)

    def test_all_four_can_reach_the_new_cap_in_straight_line(self):
        from vehicle_core.drive import Actuation,actuate
        for model in MODELS.values():
            state = Actuation.stopped(model)
            command = model.twist([2,0,0,0,0,0])
            for _ in range(180):
                state = actuate(model,state,command,1/60)
                for wheel,rate in zip(model.wheels,state.rates, strict=True):
                    self.assertLessEqual(abs(rate),wheel.max_rad_s)
            self.assertAlmostEqual(state.twist.v,1.2)

    def test_shared_folder_and_persistence(self):
        with patch.object(launcher,'PREFS',self.work/'prefs.json'):
            launcher.remember(parent=self.work,config=self.job)
            launcher.remember(run=self.run_dir)
            self.assertEqual(launcher.preferences()['config'],str(self.job))
            self.assertEqual(launcher.scene(self.job),Path(self.settings['usd']).resolve())
            a,b = launcher.destination(self.work),launcher.destination(self.work)
            self.assertNotEqual(a,b)
            self.assertEqual(a.parent,self.work)
            with self.assertRaises(ValueError):
                launcher.absolute('')

    def test_single_repeat_and_chart(self):
        root = self.run_dir
        launcher.build('single',self.course,root)
        initial = digest(root/'case.json')
        self.course.unlink()
        launcher.rerun(root,self.work/'s')
        self.assertEqual(verify_run(self.work/'s').model.forward,1.2)
        self.assertEqual(digest(root/'case.json'),initial)
        write_json(root/'isaac_result.json',dict(status='done'))
        write_json(root/'evaluation.json',dict(status='failed',reason='<script>oops</script>',position_error_mm=7.1))
        (root/'raw_gt.jsonl').write_text('\n'.join(json.dumps(dict(stamp_ns=t,phase='nav',measured_vxyw=[.6,.8,0]))
                                                for t in (0,2000000000)))
        page = generate(root).read_text()
        self.assertIn('7.1',page)
        self.assertIn('各阶段实测平移速度峰值',page)
        self.assertIn('&lt;script&gt;',page)
        self.assertNotIn('<script>',page)
        self.assertNotIn('最短航向误差',page)

    def test_series_repeat_preserves_inputs_only(self):
        root = self.run_dir
        rows = launcher.build('series',self.job,root)
        self.assertEqual(len(rows),2)
        self.job.unlink()
        self.course.unlink()
        (root/'kit.lock').touch()
        (root/'r00001'/'raw_gt.jsonl').touch()
        target = self.work/'s'
        self.assertEqual(len(launcher.rerun(root,target)),2)
        self.assertFalse((target/'kit.lock').exists())
        self.assertFalse((target/'r00001'/'raw_gt.jsonl').exists())
        self.assertEqual(digest(root/'r00002'/'manifest.json'),digest(target/'r00002'/'manifest.json'))
        self.assertIn('results.html',generate(target).read_text())
        with self.assertRaises(ValueError):
            launcher.rerun(root,target)

    def test_separate_screen_and_series(self):
        self.data['variants'].append(dict(id='M',vehicle=dict(model='mecanum')))
        write_json(self.job,self.data)
        with self.assertRaisesRegex(ValueError,'one vehicle'):
            launcher.build('series',self.job,self.run_dir)
        launcher.build('screen',self.job,self.run_dir)
        self.assertIn('不代表闭环通过',generate(self.run_dir).read_text())
        write_json(self.job,dict(self.data,repeats=3))
        with self.assertRaisesRegex(ValueError,'Source changed'):
            launcher.rerun(self.run_dir,self.work/'s')

    def fleet(self,mode):
        data = read_json(ROOT/'configs/fleet.example.json')
        data['course'] = self.course.name
        for index,y in enumerate((-.55,.55)):
            data['robots'][index]['start_center_map'] = [-.85,y,0.]
            data['tasks'][index]['goal_center_map'] = [.85,y,0.]
        write_json(self.job,data)
        launcher.build(mode,self.job,self.run_dir)
        (self.run_dir/('kit.lock' if mode=='mission' else 'isaac.started')).touch()
        self.assertEqual(launcher.prepared_scene(self.run_dir),Path(self.settings['usd']).resolve())
        station.request(self.run_dir)

    def test_fleet_dispatch_waits_for_every_robot(self):
        self.fleet('fleet')
        robots = {name:dict(status='passed',position_error_mm=1) for name in ('robot01','robot02')}
        with patch('vehicle_core.batch.wait_for') as wait,patch('vehicle_core.station.subprocess.run') as launch, \
             patch('evaluation.verify.evaluate',return_value=dict(status='passed',robots=robots)):
            launch.return_value.returncode = 0
            station.dispatch(self.run_dir,None)
            self.assertEqual(wait.call_count,4)
            self.assertEqual(launch.call_count,1)
        self.assertIn('robot02',generate(self.run_dir).read_text())

    def test_mission_dispatch_uses_its_own_lock(self):
        temp = TemporaryDirectory(dir='/tmp')
        self.addCleanup(temp.cleanup)
        self.run_dir = Path(temp.name)/'m'
        self.fleet('mission')
        with patch('vehicle_core.mission.run') as run:
            station.dispatch(self.run_dir,None)
            run.assert_called_once_with(self.run_dir,'false')
            self.assertFalse((self.run_dir/'runner.lock').exists())
        self.assertIn('R1 /',generate(self.run_dir).read_text())

    def test_bench_chart_not_a_navigation_verdict(self):
        self.run_dir.mkdir()
        write_json(self.run_dir/'dynamics.json',{})
        write_json(self.run_dir/'bench_result.json',dict(status='recorded',travel_m=3.2))
        (self.run_dir/'physx.jsonl').write_text('{"elapsed_s":1,"error_m":0.012}\n')
        html = generate(self.run_dir).read_text()
        self.assertIn('不是导航验收',html)
        self.assertIn('12</b>',html)


class Startup(TestCase):
    def setUp(self):
        spec = importlib.util.spec_from_file_location('mock_panels',ROOT/'exts/mrp.fullkit/mrp_fullkit/panels.py')
        self.ui = importlib.util.module_from_spec(spec)
        mods = {name:MagicMock() for name in ('omni','omni.timeline','omni.ui','omni.usd','isaacsim.core.utils.stage')}
        with patch.dict(sys.modules,mods):
            spec.loader.exec_module(self.ui)
        self.panel = self.ui.Panels()
        self.panel._run = self.panel._preparing = self.panel._scene_wait = self.panel._scene_pending = None
        self.panel._status = SimpleNamespace(text='')
        self.panel._loading = True
        self.panel._window = Mock()
        self.panel._monitor = Mock()
        self.ui.is_stage_loading.return_value = False
        self.ui.monotonic = Mock(return_value=1)

    def test_page_changes_hide_other_forms(self):
        self.panel._title = SimpleNamespace(text='')
        self.panel._tabs = list('abcdefgh')
        self.panel._pages = [SimpleNamespace(visible=False) for _ in self.panel._tabs]
        for index in (0,5,3,7,0):
            self.panel._page(index)
            self.assertEqual([i for i,p in enumerate(self.panel._pages) if p.visible],[index])
            self.assertEqual(self.panel._title.text,self.panel._tabs[index])

    def test_docking_handles_slow_layout_and_retry(self):
        window = self.ui.ui.Workspace.get_window
        window.return_value = None
        self.panel._dock()
        self.ui.monotonic.return_value = 60
        window.return_value = Mock()
        self.panel._window.dock_in.side_effect = [RuntimeError('busy'),True,True]
        for second in (60,62,67,70):
            self.ui.monotonic.return_value = second
            self.panel._dock()
        self.assertEqual(self.panel._monitor.dock_in.call_count,2)
        self.assertTrue(self.panel._docked)

    def test_scene_waits_opens_once_and_protects_an_existing_stage(self):
        context = self.ui.omni.usd.get_context.return_value
        stage = context.get_stage.return_value
        root = stage.GetRootLayer.return_value
        root.realPath = ''
        root.anonymous = True
        stage.GetUsedLayers.return_value = []
        with TemporaryDirectory() as base,patch.object(launcher,'PREFS',Path(base)/'prefs.json'):
            scene = Path(base).resolve()/'scene.usda'
            scene.touch()
            with patch.dict(os.environ,MRP_USD=str(scene)):
                self.panel._startup_scene({})
            self.ui.is_stage_loading.return_value = True
            self.panel._dock()
            context.open_stage.assert_not_called()
            self.ui.is_stage_loading.return_value = False
            for second in (2,4,6):
                self.ui.monotonic.return_value = second
                self.panel._dock()
            context.open_stage.assert_called_once_with(str(scene))
            root.realPath = str(scene)
            self.panel._dock()
            self.assertEqual(launcher.preferences()['usd'],str(scene))
            root.realPath = ''
            root.dirty = True
            # 守卫 startup_only 会读 prim 形状（name/typeName/children/properties），
            # mock 须按真实 UsdPrim 形状给——非 /World 空壳即用户内容
            root.rootPrims = [SimpleNamespace(name='Unsaved', typeName='Xform',
                                              children=[SimpleNamespace()], properties=['xformOp:translate'])]
            stage.GetUsedLayers.return_value = [root]
            self.panel._scene_pending = scene
            self.panel._dock()
            self.assertIn('protected', self.panel._status.text)
            context.open_stage.assert_called_once()
            root.realPath = '/other.usd'
            root.anonymous = False
            stage.GetUsedLayers.return_value = [SimpleNamespace(dirty=True,realPath='',rootPrims=[])]
            self.panel._scene_pending = scene
            self.panel._dock()
            self.assertIn('protected',self.panel._status.text)
            context.open_stage.assert_called_once()
