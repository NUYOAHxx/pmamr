from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import time
import unittest

from test_production import Files,ROOT
from vehicle_core import workspace as ws
from vehicle_core.batch import calc_note, prepare_batch
from vehicle_core.course import read_json,write_json,load_case,verify_run,digest
from vehicle_core.heights import binding
from vehicle_core.stability import AdaptiveGuard
from vehicle_core.model import Pose,Twist,STOP
from vehicle_core.live_bay import replay,Watch
from isaac_runtime.hosted import HostedBatch


class CountNote(unittest.TestCase):
    def test_note_handles_empty_and_nonuniform_heights(self):
        self.assertIn('暂无记录', calc_note([]))
        note = calc_note([
            dict(model='differential', load_profile='empty', target='P01', body_length_mm=840,
                 body_width_mm=510, height_mm=612, status='passed'),
            dict(model='differential', load_profile='empty', target='P01', body_length_mm=900,
                 body_width_mm=510, height_mm=650, status='failed'),
        ])
        self.assertIn('高 612–650', note)
        self.assertIn('总行数 2', note)


class Projects(Files):
    def setUp(self):
        super().setUp()
        self.job = self.work/'comparison.json'
        self.data = dict(course=self.course.name,targets=[dict(id='A',goal_center_map=[.7,0,0]),
                         dict(id='B',goal_center_map=[.5,0,0])],
                         variants=[dict(id='D',vehicle={'model':'differential'})])
        write_json(self.job,self.data)

    def test_new_from_course_then_map(self):
        target = self.work/'job.json'
        ws.create(self.course,target,dict(vehicle=dict(model='mecanum'),dimensions_mm=[810,510,650],linked=True))
        self.assertEqual(ws.project(target)['variants'][0]['vehicle']['model'],'mecanum')
        self.assertIn('goal_center_map',ws.editor(target).read_text())
        with self.assertRaises(FileExistsError):
            ws.duplicate(self.job,target)

    def test_edit_copy_history_and_map(self):
        out = self.work/'new.json'
        ws.duplicate(self.job,out)
        with self.assertRaises(FileExistsError):
            ws.duplicate(self.job,out)
        ws.change(out,'earlier','B')
        ws.change(out,'update','A',[.45,.1,1.])
        ws.change(out,'settings',repeats=3,algorithm='smac/mppi')
        ws.change(out,'settings',repeats=2,algorithm='Keep')
        job = read_json(out)
        self.assertEqual(job['algorithms']['controllers'],['mppi'])
        self.assertEqual(job['targets'][0]['id'],'B')
        self.assertEqual(job['targets'][1]['goal_center_map'],[.45,.1,1.])
        ws.change(out,'remove','A')
        self.assertEqual(read_json(self.job),self.data)
        with patch.object(ws,'HISTORY',self.work/'recent.json'):
            ws.remember(out,self.run_dir)
            ws.remember(out,self.run_dir)
            self.assertEqual(len(read_json(ws.HISTORY)),1)
        page = ws.editor(out).read_text()
        self.assertIn('Math.atan2(y-v,u-x)',page)
        self.assertNotIn('PAYLOAD',page)
        with self.assertRaises(ValueError):
            ws.change(self.course,'remove','A')

    def test_station_stale_or_missing_plugins(self):
        path = self.work/'.mrp-station.json'
        host = SimpleNamespace(check_stage=lambda x:None)
        info = dict(parent=str(self.work.resolve()),time=time.time(),ros='jazzy',rviz=False,packages=[])
        write_json(path,info)
        with self.assertRaisesRegex(ValueError,'missing packages'):
            ws.diagnose(self.job,self.run_dir,host)
        info['packages'] = ['nav2_navfn_planner','dwb_core','mrp_bringup','nav2_bringup','nav2_collision_monitor']
        write_json(path,info)
        self.assertIn('station OK',ws.diagnose(self.job,self.run_dir,host))
        write_json(path,dict(info,time=0))
        with self.assertRaisesRegex(ValueError,'station unavailable'):
            ws.diagnose(self.job,self.run_dir,host)

    def test_height_cache_freeze_and_report(self):
        original = load_case(self.course)
        self.settings.update(map_from_world=[0,0,0],height_profile='box.json')
        write_json(self.course,self.settings)
        usd = original.assets['usd']
        box = dict(schema=1,binding=binding(self.settings),dependencies={str(usd):digest(usd)},
                   boxes={'/World/Wall':[.49,-.1,.68,.55,.1,.82]})
        write_json(self.work/'box.json',box)
        data = self.data
        data['variants'].append(dict(id='T',vehicle={'model':'differential'},dimensions_mm=[810,510,700]))
        write_json(self.job,data)
        rows = prepare_batch(self.job,self.run_dir)
        self.assertEqual(['rejected' in r for r in rows],[False,False,True,True])
        case = verify_run(self.run_dir/'r00001')
        self.assertEqual(case.grid.data,original.grid.data)
        self.assertIn('USD AABB',(self.run_dir/'recommendation.md').read_text())
        self.assertIn('暂无',(self.run_dir/'recommendation.html').read_text())
        box['dependencies'][str(usd)] = 'bad'
        write_json(self.work/'box.json',box)
        with self.assertRaisesRegex(ValueError,'dependencies changed'):
            verify_run(self.run_dir/'r00001')

    def test_pause_only_between_runs(self):
        self.run_dir.mkdir()
        with patch('vehicle_core.batch.roster',return_value=[]),patch('vehicle_core.batch.next_trial',return_value=self.work):
            session = HostedBatch(SimpleNamespace(playing=lambda:True),self.run_dir)
            session.pause_requested = True
            session.can_advance = lambda:True
            session.deadline = time.monotonic()+1
            with patch.object(session,'start_next') as start:
                session.update()
                self.assertTrue((self.run_dir/'paused').exists())
                start.assert_not_called()
                session.pause_requested = False
                session.poll_at = 0
                session.update()
                start.assert_called_once()
                self.assertFalse((self.run_dir/'paused').exists())

    def test_watch_requires_two_scans_and_skips_blocked_choices(self):
        case = load_case(self.course)
        plans = [dict(back_m=.2,lateral_m=0,turn_rad=t) for t in (1.57,-1.57)]
        case.settings['comparison'] = dict(entry_options=plans,entry_plan=plans[0])
        watch = Watch(case)
        watch.boxes = [[(.5,0.,1.,0.,.1,.1)],[(.5,1.,1.,0.,.1,.1)]]
        rays = [None]*360
        rays[180] = .5
        origin = Pose(0,0,0)
        self.assertIsNone(watch.update(origin,rays,10))
        self.assertEqual(watch.update(origin,rays,20)['index'],1)
        watch.accept(1)
        self.assertEqual(case.settings['comparison']['entry_plan'],plans[1])
        with self.assertRaises(ValueError):
            watch.accept(0)
        watch.boxes[1] = watch.boxes[0]
        watch.update(origin,rays,30)
        self.assertIsNone(watch.update(origin,rays,40)['index'])


class Guard(unittest.TestCase):
    def test_low_rtf_and_oscillation(self):
        g = AdaptiveGuard(dict(low_rtf=True))
        g.observe(.05)
        for i in range(10):
            g.filter(i*100000000,Twist(.3*(-1)**i))
        self.assertTrue(g.oscillating)
        self.assertLess(g.scale,.6)
        self.assertEqual(g.filter(900000000,STOP),STOP)
        # 低 RTF 同戳不同值顺序放行（12-16 定版）：落回正常路径，dt=0 不推scale
        scale_before = g.scale
        out = g.filter(900000000,Twist(.1))
        self.assertEqual(out, Twist(.1).scale(scale_before))
        self.assertEqual(g.scale, scale_before)
        for i in range(10,70):
            g.observe(1.)
            g.filter(i*100000000,Twist(.2))
        self.assertAlmostEqual(g.scale,1.)
        self.assertFalse(g.oscillating)

    def test_gate_evidence(self):
        case = dict(comparison=dict(entry_plan='a',entry_options=['a','b']))
        r = dict(seq=1,phase='nav',drive_vxyw=[0]*3,demand_vxyw=[0]*3,gate_index=0,stamp_ns=10,
                 gate_request=dict(index=1,stamp_ns=9,phase='nav'))
        s = dict(r,seq=2,gate_index=1,stamp_ns=11)
        log = dict(gate_changes=[dict(seq=2,index=1,cancelled=True,old_uuid='a',new_uuid='b')])
        with self.assertRaises(ValueError):
            replay([dict(r,gate_request=None),s],case,log)
        with self.assertRaises(ValueError):
            replay([r,dict(s,drive_vxyw=[.1,0,0])],case,log)
        self.assertEqual(replay([r,s],case,log),1)

    def test_exit_requires_same_gate_and_opposite_turn(self):
        a = dict(back_m=.25,lateral_m=.1,turn_rad=1.57)
        b = dict(a,turn_rad=-1.57)
        case = dict(comparison=dict(entry_plan=a,entry_options=[a,b]))
        row = dict(seq=10,phase='settle',drive_vxyw=[0]*3,demand_vxyw=[0]*3,gate_index=0,stamp_ns=10,
                   gate_request=dict(index=1,stamp_ns=9,phase='settle'))
        samples = [row,dict(row,seq=11,gate_index=1,stamp_ns=11)]
        log = dict(exit_change=dict(index=1,seq=11))
        b['back_m'] = .22
        with self.assertRaises(ValueError):
            replay(samples,case,log)
        b['back_m'] = .25
        self.assertEqual(replay(samples,case,log),1)

    def test_laser_face_offsets_and_missing_returns(self):
        from vehicle_core.model import MODEL
        from vehicle_core.perception import face_ranges
        rays = [None]*360
        rays[180] = .705
        rays[90] = .455
        gaps = face_ranges(MODEL,rays)
        self.assertAlmostEqual(gaps['front'],.285)
        self.assertAlmostEqual(gaps['right'],.2)
        self.assertIsNone(gaps['left'])
        self.assertIsNone(gaps['rear'])

    def test_scan_editor_keeps_site_calibration(self):
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as root:
            data = read_json(ROOT/'configs/site-scan.example.json')
            path = Path(root)/'edit.json'
            write_json(path,data)
            dims = dict(data['scan'],height_mm=[600,750,25])
            ws.ranges(path,['dual_steer'],dims)
            self.assertEqual(read_json(path)['site_search'],data['site_search'])
            self.assertEqual(read_json(path)['scan']['height_mm'],[600,750,25])
            with self.assertRaises(ValueError):
                ws.ranges(path,['dual_steer'],dict(dims,width_mm=[500,550,0]))
