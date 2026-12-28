from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
import json

from test_production import Files, ROOT
import test_production
from evaluation.verify import evaluate
from evaluation.comparison import standings
from vehicle_core.batch import completion, entries, prepare_batch, report
from vehicle_core.course import Grid, read_json, write_json, verify_run, digest
from vehicle_core.experiments import choices
from vehicle_core.model import MODEL, Pose, load_model
from vehicle_core.visual import body_parts
from vehicle_core.workbench import dimensions, target_center
from vehicle_core.screening import Corridor
from vehicle_core.telemetry import ACTIVE, Minimum, SweepLog, diagnostics
from vehicle_core.perception import scan_heights


def template():
    return read_json(ROOT/'configs/selection.example.json')


class Cargo(TestCase):
    def test_overhang_and_loaded_motion(self):
        cargo = template()['loads'][1]['load']
        for name in template()['scan']['models']:
            model = load_model(dict(model=name,load=cargo))
            self.assertAlmostEqual(model.envelope_height,.912)
            self.assertGreater(scan_heights(model)[-1],.85)
            self.assertAlmostEqual(model.envelope[2]-model.center_x,.50)
            self.assertGreaterEqual(dimensions(model)['envelope_width_mm'],620)
            self.assertAlmostEqual(model.linear_accel,.25)
            self.assertAlmostEqual(model.twist([.8,0,0,0,0,1]).v,.45)
            self.assertIn('Payload',[p.name for p in body_parts(model)])
            self.assertAlmostEqual(target_center(model,dict(id='dock',station_map=[5,2,0],side='front',
                                   gap_mm=100,machine_root='/Machine'))[0],4.4)

    def test_invalid_profiles(self):
        for attrs in (dict(offset_mm=[900,0]),dict(limits={'forward':1.3}),
                      dict(limits={'linear_accel':-1}),dict(size_mm=[1,0,1])):
            cargo = dict(size_mm=[650,450,50])
            cargo.update(attrs)
            with self.assertRaises(ValueError):
                load_model(dict(model='differential',load=cargo))
        with self.assertRaises(ValueError):
            load_model(dict(model='carter',load=cargo))

    def test_cross_product(self):
        data = template()
        variants = choices(data,entries)
        self.assertEqual(len(variants),144)
        self.assertFalse(any(v['navigation']['controller']=='rpp' and
                             v['vehicle']['model']!='differential' for v in variants))
        data['only'] = [variants[0]['id']]
        self.assertEqual(choices(data,entries),variants[:1])
        data['scan']['length_mm'][2] = 0
        with self.assertRaises(ValueError):
            choices(data,entries)

    def test_offset_valid_on_resized_deck(self):
        from vehicle_core.workbench import sized_vehicle
        vehicle = dict(model='mecanum',load=dict(size_mm=[100,120,100],offset_mm=[440,0]))
        model = load_model(sized_vehicle(vehicle,[1100,600,650]))
        self.assertAlmostEqual(model.payload[3],.44)
        with self.assertRaises(ValueError):
            sized_vehicle(vehicle,[810,510,650])


class GridAnalysis(TestCase):
    def lane(self, gap):
        data = bytes(1 if x<26 or x>=54 or abs(y-20)<=gap else 101
                     for y in range(41) for x in range(80))
        return Corridor(Grid(80,41,.05,[0.,0.,0.],data))

    def test_wall_and_too_narrow(self):
        case = SimpleNamespace(model=MODEL,start=Pose(.7,1.025,0),goal=Pose(3.3,1.025,0),
                               settings={'clearance_m':{'static':.01}})
        for gap in (-1,3):
            self.assertIn('rejected',self.lane(gap).assess(case))
        lane = self.lane(6)
        result = lane.assess(case)
        self.assertNotIn('rejected',result)
        self.assertTrue(result['turn_review'])
        self.assertEqual(lane.rotation(Pose(2.,1.025,0),MODEL,.01),'blocked')
        self.assertEqual(lane.rotation(Pose(.65,1.025,0),MODEL,.01),'clear')
        self.assertEqual(result,lane.assess(case))

    def test_maximum_requires_all_targets_and_full_runs(self):
        example = dict(model='mecanum',body_length_mm=800,body_width_mm=540,height_mm=600,
                       variant='small',status='screened')
        large = dict(example,variant='large',body_length_mm=960)
        self.assertEqual(standings([example,large])['maxima'][0]['variant'],'large')
        result = standings([example,large,dict(large,status='rejected')])
        self.assertEqual(result['maxima'][0]['variant'],'small')
        self.assertFalse(result['ranking'])
        done = dict(example,status='passed',min_clearance_mm=70,sim_s=5,yaw_reversals=2,
                    direction_changes=0,position_error_mm=1,shortest_yaw_error_deg=1)
        best = dict(done,variant='safe',min_clearance_mm=90,sim_s=7)
        self.assertEqual(standings([done,best])['ranking']['empty'][0]['variant'],'safe')
        self.assertFalse(standings([dict(best,previous_run='r1')])['ranking'])


class Measurements(TestCase):
    def test_stalled_callback_and_range_limit(self):
        case = dict(robot='a',measurement_range_m=3.)
        rows = [dict(phase='ready')]
        for seq,ms in enumerate((0,50,100,450,500,550)):
            rows.append(dict(phase='nav',source_ns=None,stamp_ns=seq*10000000,
                             wall_ns=ms*1000000,wire_ms=[],sweep_log={'static':None}))
        result = diagnostics(rows,case,None)
        self.assertEqual(result['stalls_250ms'],1)
        self.assertEqual(result['jitter_spikes'],1)
        self.assertEqual(result['static_min_mm'],3000.)
        self.assertTrue(result['static_capped'])
        self.assertIsNone(result['static_closest'])
        self.assertIsNone(result['wire_p95_ms'])
        self.assertNotIn('peer_min_mm',result)
        rows[-1]['wall_ns'] = 0
        with self.assertRaisesRegex(ValueError,'monotonic'):
            diagnostics(rows,case,None)
        rows[-1]['wall_ns'] = 1300000000
        with self.assertRaisesRegex(ValueError,'feedback stalled'):
            diagnostics(rows,case,None)

    def test_blocked_relative_sweep_logs_both_names(self):
        from vehicle_core.traffic import check_sweeps
        events = []
        box = MODEL.envelope_pose(Pose(0,0,0)),.01
        with self.assertRaisesRegex(ValueError,'blocked relative sweep'):
            check_sweeps({'a':box,'b':box},blocked=lambda a,b: events.append((a,b)))
        self.assertEqual(events,[('a','b')])

    def test_minimum_is_monotone_and_capped(self):
        tracker = Minimum(1.)
        self.assertIsNone(tracker.observe(lambda r: []))
        for threshold in (.62,.21,.16):
            result = tracker.observe(lambda r, threshold=threshold: ['wall'] if r>=threshold else [])
            self.assertLessEqual(result['low'],threshold)
            self.assertLess(threshold-result['low'],.0005)
            self.assertIsNone(tracker.observe(lambda r: ['wall'] if r>.8 else []))

    def test_static_and_moving_sweeps(self):
        def overlap(point,half,yaw):
            return ['/Wall'] if point[0]+half[0]>=.8 else []
        channel = SimpleNamespace(model=MODEL,previous=Pose(0,0,0),name='a',
                    scene=SimpleNamespace(floor_z=0,floor_clearance=.01,overlap=overlap))
        moves = {'a':(MODEL.envelope_pose(channel.previous),.01),
                 'b':(MODEL.envelope_pose(Pose(1.2,0,0)),.02)}
        record = SweepLog(3.).step(channel,moves)
        self.assertAlmostEqual(record['static']['low'],.8-MODEL.envelope[2]-.01,delta=.0005)
        self.assertAlmostEqual(record['peer']['low'],.33,delta=.0005)
        self.assertEqual(record['peer']['hits'],['b'])


class Offline(Files):
    def setUp(self):
        super().setUp()
        tmp = TemporaryDirectory(dir='/tmp')
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.run_dir = self.root/'r00001'
        self.config = self.work/'choose.json'

    def test_screen_only_and_frozen_pair(self):
        data = template()
        data.update(course=self.course.name,targets=[dict(id='A',goal_center_map=[.7,.2,0])])
        data['only'] = ['differential_840x510x612__cargo__smac_mppi']
        write_json(self.config,data)
        path = self.root/'screen'
        rows = prepare_batch(self.config,path,screen=True)
        self.assertTrue(rows[0]['screened'])
        self.assertFalse((path/'batch.json').exists())
        self.assertFalse((path/'r00001').exists())
        self.assertFalse(read_json(path/'selection.json')['ranking'])
        prepared = self.root/'b'
        prepare_batch(self.config,prepared)
        folder = prepared/'r00001'
        case = verify_run(folder)
        self.assertEqual(case.model.forward,.45)
        self.assertEqual(case.settings['navigation']['controller'],'mppi')
        nav = (folder/'nav2.yaml').read_text()
        self.assertIn('vx_max: 0.45',nav)
        self.assertIn('0.31',nav)
        case_file = folder/'case.json'
        write_json(case_file,dict(read_json(case_file),robot='changed'))
        self.assertEqual(report(prepared)[0]['status'],'invalid')

    def test_report_from_raw_observations(self):
        test_production.OfflineAcceptance.write_observations(self)
        folder = self.run_dir
        raw = folder/'raw_gt.jsonl'
        samples = list(map(json.loads,raw.read_text().splitlines()))
        active = [s for s in samples if s['phase'] in ACTIVE]
        for i,row in enumerate(active):
            row.update(sweep_log={'static':None},wall_ns=row['stamp_ns']*2,
                       wire_ms=[4.] if i%5==0 else [])
        active[2]['sweep_log']['static'] = dict(low=.12,high=.1203,hits=['/World/Wall'])
        raw.write_text(''.join(json.dumps(s)+'\n' for s in samples))
        result = evaluate(folder)
        self.assertEqual(result['status'],'passed',result)
        self.assertEqual(result['diagnostics']['rtf'],.5)
        self.assertEqual(result['diagnostics']['wire_p95_ms'],4.)
        self.assertEqual(result['diagnostics']['static_min_mm'],120.)
        self.assertEqual(result['diagnostics']['static_closest']['seq'],active[2]['seq'])
        row = dict(run=folder.name,manifest=digest(folder/'manifest.json'),target='A',variant='diff',
                   model=MODEL.name,**dimensions(MODEL))
        write_json(self.root/'batch.json',[row])
        write_json(folder/'evaluation.json',result)
        write_json(folder/'evaluated.json',completion(folder,row))
        report(self.root)
        self.assertIn('<polyline',(self.root/'results.html').read_text())
        self.assertIn('runPick',(self.root/'results.html').read_text())
        self.assertTrue(read_json(self.root/'selection.json')['ranking'])
        active[2]['sweep_log']['static']['hits'] = ['/World/NotAudited']
        raw.write_text(''.join(json.dumps(s)+'\n' for s in samples))
        self.assertEqual(evaluate(folder)['status'],'invalid')
        active[2]['sweep_log']['static']['hits'] = ['/World/Wall']
        active[2]['sweep_log']['static']['low'] = .08
        raw.write_text(''.join(json.dumps(s)+'\n' for s in samples))
        self.assertEqual(evaluate(folder)['status'],'invalid')
        self.assertEqual(report(self.root)[0]['status'],'invalid')
