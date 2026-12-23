"""Offline tests for warm batches, fine approach, observer and scene revisions."""
import importlib.util
from math import hypot
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

from test_production import Files, ROOT
from vehicle_core import batch, station
from vehicle_core.approach import guard_braking
from vehicle_core.course import digest, prepare, read_json, verify_run, write_json
from vehicle_core.drive import Actuation
from vehicle_core.model import MODEL, MODELS, Pose, Twist, load_model
from vehicle_core.monitor import HEADER, preview, targets
from vehicle_core.nav_config import vehicle_profile
from vehicle_core.visual import map_parts, observer_profile
from vehicle_core.workbench import camera_views, sized_vehicle


class RvizControl(TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.parent = Path(temp.name)
        self.control = self.parent/'.mrp-rviz.json'

    def test_only_boolean_overrides_cli(self):
        for default in (False,True):
            self.assertIs(station.rviz_enabled(self.parent,default),default)
            for text in ('{','[]','{}','{"enabled":"false"}','{"enabled":1}'):
                self.control.write_text(text)
                self.assertIs(station.rviz_enabled(self.parent,default),default)
            write_json(self.control,dict(enabled=not default))
            self.assertIs(station.rviz_enabled(self.parent,default),not default)
            self.control.unlink()

    def test_heartbeat_reads_next_trial_setting_each_tick(self):
        packages = SimpleNamespace(get_packages_with_prefixes=lambda: {'rviz2':'prefix'})
        stop = Mock()
        stop.is_set.side_effect = [False,False,False,True]
        states = []
        def tick(seconds):
            data = read_json(self.parent/'.mrp-station.json')
            self.assertIs(data['rviz_control'],True)
            states.append(data['rviz'])
            if len(states)==1:
                write_json(self.control,dict(enabled=False))
            elif len(states)==2:
                self.control.unlink()
        stop.wait.side_effect = tick
        with patch.dict(sys.modules,{'ament_index_python.packages':packages}):
            station.heartbeat(self.parent,True,stop)
        self.assertEqual(states,[True,False,True])

    def test_toggle_between_queued_trials_and_idle_cleanup(self):
        for name in 'abcde':
            root = self.parent/name
            root.mkdir()
            (root/'ros.request').touch()
        first,second = Mock(),Mock()
        seen = []
        def dispatch(root,observer):
            if root.name in ('a','d'):
                write_json(self.control,dict(enabled=True))
            elif root.name=='c':
                write_json(self.control,dict(enabled=False))
            elif root.name=='e':
                self.control.unlink()
            seen.append((observer,first.close.call_count,second.close.call_count))
        def idle(seconds):
            second.close.assert_called_once_with()
            raise KeyboardInterrupt
        with patch.object(sys,'argv',['station','--runs',str(self.parent),'--rviz','false']), \
             patch.dict(station.os.environ,ROS_DISTRO='jazzy'), patch('threading.Thread'), \
             patch.object(station,'Observer',side_effect=[first,second]), \
             patch.object(station,'dispatch',side_effect=dispatch), \
             patch.object(station.time,'sleep',side_effect=idle), self.assertRaises(KeyboardInterrupt):
            station.main()
        self.assertEqual(seen,[(None,0,0),(first,0,0),(first,0,0),(None,1,0),(second,1,0)])
        first.close.assert_called_once_with()
        second.close.assert_called_once_with()


class Station(Files):
    def setUp(self):
        super().setUp()
        temp = TemporaryDirectory(dir='/tmp')
        self.addCleanup(temp.cleanup)
        self.run_dir = Path(temp.name)/'runs'
        self.config = self.work/'compare.json'

    def nine(self,extra=False):
        variants = [dict(id='diff',vehicle={'model':'differential'})]
        if extra:
            variants.append(dict(id='wide',vehicle={'model':'differential'},dimensions_mm=[950,600,700]))
        write_json(self.config,dict(course=self.course.name,variants=variants,
                    targets=[dict(id='P'+str(i),goal_center_map=[.5+i*.04,0.,0.]) for i in range(9)]))
        return batch.prepare_batch(self.config,self.run_dir)

    def test_one_launch_nine_independent_results(self):
        rows = self.nine()
        root = self.run_dir
        self.assertEqual([len(g) for g in batch.series(root)],[9])
        (root/'kit.lock').touch()
        station.request(root)
        def launch(args):
            self.assertIn('series_end:=r00009',args)
            self.assertIn('rviz:=false',args)
            for row in rows:
                folder = root/row['run']
                write_json(folder/'isaac_result.json',dict(status='done'))
                result = dict(status='passed',arrival={'seq':1},case_sha256=digest(folder/'case.json'))
                with patch('evaluation.verify.evaluate',return_value=result):
                    batch.confirm_trial(root,row)
            return SimpleNamespace(returncode=0)
        observer = Mock()
        with patch('vehicle_core.batch.wait_for'),patch('vehicle_core.batch.subprocess.run',side_effect=launch) as process, \
                patch('vehicle_core.station.report'):
            station.dispatch(root,observer)
            self.assertEqual(process.call_count,1)
            observer.show.assert_called_once_with(root/'r00001')
        self.assertEqual(batch.series(root),[])
        with self.assertRaises(FileExistsError):
            station.dispatch(root,observer)

    def test_new_size_needs_separate_group_and_no_false_success(self):
        self.nine(True)
        self.assertEqual([len(g) for g in batch.series(self.run_dir)],[9,9])
        with patch('vehicle_core.batch.wait_for'),patch('vehicle_core.batch.subprocess.run') as process:
            process.return_value.returncode = 0
            with self.assertRaisesRegex(ValueError,'safely'):
                batch.drive_series(self.run_dir,'true')
            self.assertEqual(process.call_count,1)

    def test_revision_after_scene_save(self):
        scene = self.work/'scene.usda'
        scene.write_text('#usda 1.0')
        self.settings['usd'] = str(scene)
        write_json(self.course,self.settings)
        prepare(self.course,self.run_dir)
        before = digest(self.run_dir/'manifest.json')
        scene.write_text('#usda 1.0\n# revision')
        with self.assertRaisesRegex(ValueError,'scene.usda'):
            verify_run(self.run_dir)
        new = station.fresh_run(self.run_dir)
        verify_run(new)
        self.assertEqual(before,digest(self.run_dir/'manifest.json'))
        self.assertNotEqual(before,digest(new/'manifest.json'))

    def test_targets_and_new_batch(self):
        self.nine()
        new = station.fresh_run(self.run_dir,self.config)
        folder = new/'r00003'
        case = verify_run(folder)
        queue = targets(folder,case)
        self.assertEqual(len(queue),9)
        self.assertEqual(queue[2],('P2',case.goal,'active'))
        self.assertEqual(queue[3][2],'pending')
        with self.assertRaises(ValueError):
            station.fresh_run(folder)

    def test_tampered_request_halts(self):
        self.nine()
        (self.run_dir/'kit.lock').touch()
        station.request(self.run_dir)
        write_json(self.run_dir/'ros.request',{})
        with self.assertRaisesRegex(ValueError,'changed request'):
            station.dispatch(self.run_dir,None)
        self.assertTrue((self.run_dir/'halt.json').is_file())

    def test_rolling_preview_and_rviz(self):
        folder = self.work/'native'
        folder.mkdir()
        path = folder/'preview.rgb'
        path.write_bytes(HEADER.pack(10,1,1)+b'rgb')
        self.assertEqual(preview(self.work,0),(10,1,1,b'rgb'))
        self.assertIsNone(preview(self.work,10))
        path.write_bytes(HEADER.pack(11,2,1)+b'rgb')
        with self.assertRaises(ValueError):
            preview(self.work,10)
        template = (ROOT/'ros2_ws/src/mrp_bringup/rviz/single_course.rviz').read_text()
        case = SimpleNamespace(frame=str,settings={})
        self.assertNotIn('camera/front',observer_profile(template,case))
        case.settings['native_sensors'] = {'rgb':True}
        profile = observer_profile(template,case)
        self.assertIn('camera/front/image_raw',profile)
        self.assertIn('course_targets',profile)

    def load_trial(self):
        path = ROOT/'ros2_ws/src/mrp_bringup/mrp_bringup/trial.py'
        spec = importlib.util.spec_from_file_location('warm_test',path)
        module = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules,{key:Mock() for key in ('action_msgs.msg','action_msgs.srv','lifecycle_msgs.msg',
                 'lifecycle_msgs.srv','nav2_msgs.action','nav2_msgs.srv','rclpy','rclpy.utilities','mrp_bringup.bridge')}):
            spec.loader.exec_module(module)
        return module

    def test_nine_goal_runner_reuses_one_bridge(self):
        self.nine()
        module = self.load_trial()
        module.remove_ros_args.return_value = ['single_trial','--run',str(self.run_dir/'r00001'),
                                               '--series-end','r00009']
        bridge = module.Bridge.return_value
        bridge.mounted_evidence = None  # Legacy central scanner in these warm-run fixtures.
        bridge.plan_observations,bridge.timing,bridge.travel_changes = [],[],[]
        bridge.goals.get_subscription_count.return_value = 0
        def confirm(root,row):
            folder = root/row['run']
            evidence = read_json(folder/'ros_trial.json')
            self.assertEqual(evidence['status'],'finished')
            self.assertEqual(evidence['reused_nav2'],row['run']!='r00001')
            self.assertEqual('handoff_wall_s' in evidence,evidence['reused_nav2'])
        with patch.dict(module.os.environ,{'ROS_DISTRO':'jazzy'}),patch.object(module,'Trial') as trial, \
                patch('vehicle_core.batch.wait_for'),patch('vehicle_core.batch.confirm_trial',side_effect=confirm):
            self.assertEqual(module.main(),0)
            self.assertEqual(trial.return_value.navigate.call_count,9)
            self.assertEqual(trial.return_value.precise_stop.call_count,9)
            self.assertEqual(trial.return_value.preflight.call_count,9)
            self.assertEqual(module.Bridge.call_count,1)
            self.assertEqual(bridge.next_run.call_count,8)
            bridge.close.assert_called_once()

    def test_kit_waits_for_confirmation_after_block(self):
        from isaac_runtime.hosted import HostedBatch
        self.nine()
        session = HostedBatch(Mock(),self.run_dir)
        session.folder = self.run_dir/'r00001'
        session.current = Mock(closed=True,fault='blocked',isolated_failure='blocked')
        with patch.object(session,'start_next') as advance:
            session.update()
            session.poll_at = 0
            session.update()
            self.assertFalse(session.closed)
            advance.assert_not_called()
            (session.folder/'evaluated.json').touch()
            session.poll_at = 0
            session.update()
            advance.assert_called_once()
        self.assertFalse((self.run_dir/'halt.json').exists())

    def test_third_goal_abort_keeps_warm_runner(self):
        self.nine()
        module = self.load_trial()
        module.remove_ros_args.return_value = ['single_trial','--run',str(self.run_dir/'r00001'),
                                               '--series-end','r00009']
        bridge = module.Bridge.return_value
        bridge.case.settings = {'comparison':{}}
        bridge.mounted_evidence = None  # Legacy central scanner in these warm-run fixtures.
        bridge.plan_observations,bridge.timing,bridge.travel_changes = [],[],[]
        bridge.goals.get_subscription_count.return_value = 0
        def confirm(root,row):
            evidence = read_json(root/row['run']/'ros_trial.json')
            if row['run']=='r00003':
                self.assertTrue(evidence['cancel_confirmed'])
                self.assertEqual(evidence['status'],'failed')
                return evidence['target_failure']
            self.assertEqual(evidence['status'],'finished')
        with patch.dict(module.os.environ,{'ROS_DISTRO':'jazzy'}),patch.object(module,'Trial') as trial, \
                patch('vehicle_core.batch.wait_for'),patch('vehicle_core.batch.confirm_trial',side_effect=confirm):
            trial.return_value.navigate.side_effect = [None,None,module.TargetFailure('nav_aborted','blocked')]+[None]*6
            trial.return_value.stop_and_cancel.return_value = True
            self.assertEqual(module.main(),0)
            self.assertEqual(trial.return_value.preflight.call_count,9)
            self.assertEqual(trial.return_value.precise_stop.call_count,8)
            self.assertEqual(module.Bridge.call_count,1)
            self.assertEqual(bridge.next_run.call_count,8)

    def test_clear_waits_for_new_scan(self):
        module = self.load_trial()
        b = Mock(sample={'stamp_ns':20},scan_stamp=20,active_goals=set())
        b.tick.side_effect = lambda: setattr(b,'scan_stamp',21)
        trial = module.Trial(b,{})
        trial.clear_costmaps()
        self.assertEqual(b.tick.call_count,1)
        self.assertEqual(b.destroy_client.call_count,2)
        self.assertEqual(trial.evidence['post_clear_scan_ns'],21)
        self.assertIsNone(b.nav)


class Precision(TestCase):
    def channel(self,twist):
        state = Actuation(twist,MODEL.wheel_rates(twist),(0.,0.),'tracking')
        scene = Mock()
        scene.chassis_hits.return_value = []
        return SimpleNamespace(control=SimpleNamespace(phase='fine'),model=MODEL,scene=scene,
                               candidate=Pose(0.,0.,0.),next_state=state,record_block=Mock())

    def test_corner_sweep_blocks_during_final_yaw(self):
        ch = self.channel(Twist(0.,.4))
        ch.scene.chassis_hits.side_effect = lambda pose,d: ['/Machine'] if pose.yaw>.01 else []
        with self.assertRaisesRegex(ValueError,'braking sweep'):
            guard_braking({'one':ch},{},.01,Mock())
        ch.record_block.assert_called_once_with('fine_braking_static',['/Machine'])
        self.assertEqual(ch.candidate.yaw,0.)

    def test_braking_near_parked_vehicle(self):
        ch = self.channel(Twist(.05,0.))
        block = Mock()
        parked = {'parked':(MODEL.envelope_pose(Pose(.821,0.,0.)),0.)}
        with self.assertRaisesRegex(ValueError,'relative sweep'):
            guard_braking({'one':ch},parked,.01,block)
        block.assert_called_once_with('one','parked')
        guard_braking({'one':ch},{},.01,block)

    def test_scaled_envelope_and_manual_distances(self):
        m = load_model(sized_vehicle(dict(model='differential'),[1620,1020,950]))
        profile = vehicle_profile(m)
        radius = max(hypot(abs(x)+.01,abs(y)+.01) for x,y in m.footprint)
        self.assertAlmostEqual(profile['global_inflation_m'],radius,delta=.001)
        self.assertGreater(profile['window_m'],5)
        self.assertEqual(vehicle_profile(m,dict(inflation_m=dict(local=1.5)))['local_inflation_m'],1.5)
        for v in (-1,0,True,float('nan')):
            with self.assertRaises(ValueError):
                vehicle_profile(m,dict(inflation_m=dict(local=v)))

    def test_camera_and_compact_display(self):
        for m in MODELS.values():
            follow,top = camera_views(m)
            self.assertLess(follow[1][0],m.envelope[0])
            self.assertGreater(top[1][2],m.envelope_height)
            q = [0.]*len(m.wheels)
            def names(detail):
                return {p.name for p in map_parts(m,q,q,Pose(0.,0.,0.),detail=detail)}
            compact = names('compact')
            self.assertTrue(compact<names('full'))
            self.assertTrue(all(w.name+'/Tire' in compact for w in m.wheels))


class InterruptedTrial(Files):
    def setUp(self):
        super().setUp()
        import test_production
        import json
        self.settings['comparison'] = dict(variant='d',target={'id':'P03','goal_center_map':self.settings['goal_center_map']},repeat=1)
        test_production.OfflineAcceptance.write_observations(self)
        self.folder = self.run_dir
        self.row = dict(run=self.folder.name,manifest=digest(self.folder/'manifest.json'),
                        variant='d',target='P03',repeat=1,model='differential',loaded=False,
                        load_profile='empty',**batch.dimensions(verify_run(self.folder).model))
        self.samples = [json.loads(line) for line in (self.folder/'raw_gt.jsonl').read_text().splitlines()]
        self.trial = read_json(self.folder/'ros_trial.json')
        self.isaac = read_json(self.folder/'isaac_result.json')
        (self.folder/'arrival.json').unlink()

    def interrupt(self,code,phase,cancel=True):
        import json
        last = next(s for s in self.samples if s['phase']==phase)
        samples = self.samples[:last['seq']]
        (self.folder/'raw_gt.jsonl').write_text(''.join(json.dumps(s)+'\n' for s in samples))
        block = None
        if code=='blocked':
            block = dict(kind='fine_braking_static',phase=phase,hits=['/World/Wall'],
                         stamp_ns=last['stamp_ns']+16666667,center_map=[0.,0.,0.])
        write_json(self.folder/'isaac_result.json',dict(self.isaac,status='failed',fault='locked',
                   last_seq=len(samples),collision_count=int(bool(block)),blocked=block,isolated_failure=code))
        write_json(self.folder/'ros_trial.json',dict(self.trial,status='failed',fault='stopped',
                   cancel_confirmed=cancel,target_failure=None if block else code,
                   events=[e for e in self.trial['events'] if e['seq']<=len(samples)]))

    def test_intercept_records_failure_and_skips_only_this_point(self):
        self.interrupt('blocked','fine')
        self.assertEqual(batch.confirm_trial(self.work,self.row,1),'blocked')
        self.assertEqual(batch.next_trial(self.work,[self.row,dict(run='P04')]),self.work/'P04')
        info = batch.summarize(self.work,self.row)
        self.assertEqual(info['status'],'failed',info)
        self.assertEqual(info['collision_count'],1)
        self.assertNotIn('arrival',read_json(self.folder/'evaluation.json'))
        (self.folder/'raw_gt.jsonl').write_text('')
        self.assertEqual(batch.summarize(self.work,self.row)['status'],'invalid')
        write_json(self.folder/'ros_trial.json',{})
        with self.assertRaises(ValueError):
            batch.completed(self.folder,self.row)

    def test_target_failures_require_matching_phase(self):
        from evaluation.verify import evaluate
        for code,phase in [('nav_aborted','nav_stop'),('navigation_timeout','nav'),
                           ('capture_missed','nav_stop'),('precision_timeout','fine'),('goal_rejected','ready')]:
            with self.subTest(code=code):
                self.interrupt(code,phase)
                result = evaluate(self.folder)
                self.assertEqual(result.get('isolated_failure'),code,result)
                self.assertEqual(result['status'],'failed')

    def test_missing_cancel_clock_fault_and_corrupt_trace_halt(self):
        for args in [('blocked','fine',False),('precision_timeout','nav'),(None,'nav'),('clock','fine')]:
            self.interrupt(*args)
            with self.assertRaises(ValueError):
                batch.confirm_trial(self.work,self.row)
            self.assertFalse((self.folder/'evaluated.json').exists())
        self.interrupt('navigation_timeout','nav')
        (self.folder/'raw_gt.jsonl').write_text('')
        with self.assertRaises(ValueError):
            batch.confirm_trial(self.work,self.row)
