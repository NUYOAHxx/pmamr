"""Regression cases for stale traffic, mixed evidence and mission handoff."""
import json
from unittest import TestCase

import test_production
import test_workbench
from evaluation.verify import evaluate
from isaac_runtime.dynamics import Bench
from vehicle_core.batch import report, roster
from vehicle_core.course import digest, load_case, prepare, read_json, verify_run, write_json
from vehicle_core.mission import dispatch, finish, prepare_mission, verify_leg
from vehicle_core.model import STOP, Twist
from vehicle_core.nav_config import nav_parameters
from vehicle_core.protocol import NANO


class Lease(TestCase):
    setUp = test_production.CommandOwnership.setUp
    deliver = test_production.CommandOwnership.deliver
    advance = test_production.CommandOwnership.advance

    def drive(self, source, speed=.3, **extra):
        self.deliver('drive', phase='nav', source_ns=source, twist=Twist(speed,0).components(), **extra)

    def test_repeated_source_does_not_renew(self):
        source = self.stamp
        self.drive(source)
        self.wall += .4
        self.advance()
        self.drive(source)
        self.assertEqual(self.control.target(self.wall + .1), STOP)
        self.assertIn('expired',self.control.fault)

    def test_same_timestamp_can_brake_but_not_restart(self):
        self.drive(self.stamp)
        self.drive(self.stamp,0)
        self.assertEqual(self.control.target(self.wall),STOP)
        self.assertIsNone(self.control.fault)
        self.drive(self.stamp)
        self.assertIn('conflicting',self.control.fault)

    def test_late_fresh_command_does_not_hide_gap(self):
        self.drive(self.stamp)
        self.wall += .51
        self.advance()
        self.drive(self.stamp)
        self.assertIn('expired',self.control.fault)

    def test_advancing_sim_time_does_not_hide_wall_pause(self):
        self.wall += .8
        self.advance()
        self.deliver('heartbeat')
        self.assertIn('stalled',self.control.fault)

    def test_buffered_command_rejected(self):
        self.drive(self.stamp, sent_wall_ns=NANO)
        self.assertIn('transport',self.control.fault)


class Evidence(test_production.Files):
    def test_map_digest_before_launch(self):
        prepare(self.course,self.run_dir)
        path = self.run_dir/'manifest.json'
        write_json(path,dict(read_json(path),map_data_sha256='bad'))
        with self.assertRaisesRegex(ValueError,'map grid'):
            verify_run(self.run_dir)

    def test_reject_modified_motion(self):
        test_production.OfflineAcceptance.write_observations(self)
        path = self.run_dir/'raw_gt.jsonl'
        lines = path.read_text().splitlines()
        rows = list(map(json.loads,lines))
        index = next(i for i,r in enumerate(rows) if r['phase']=='nav' and any(r['drive_vxyw']))
        for key,value in (('phase_stamp_ns',0), ('source_ns',None), ('source_ns',10**16),
                          ('xyz',rows[index]['xyz'][:2]+[.0001])):
            with self.subTest(key=key,value=value):
                changed = lines[:]
                changed[index] = json.dumps(dict(rows[index],**{key:value}))
                path.write_text('\n'.join(changed)+'\n')
                self.assertEqual(evaluate(self.run_dir)['status'],'invalid')

    def test_bad_preflight_cannot_crash_or_pass(self):
        test_production.OfflineAcceptance.write_observations(self)
        path = self.run_dir/'isaac_preflight.json'
        original = read_json(path)
        for bad in (dict(original,probes=original['probes']+[original['probes'][-1]]),
                    dict(original,anchors=original['anchors']*2),dict(original,colliders=[])):
            write_json(path,bad)
            self.assertEqual(evaluate(self.run_dir)['status'],'invalid')

    def test_bench_reopen_preserves_evidence(self):
        path = self.work/'bench_result.json'
        write_json(path,{'status':'recorded'})
        bench = Bench(None,self.work)
        with self.assertRaises(ValueError):
            bench.arm()
        bench.close('failed to arm')
        self.assertEqual(read_json(path),{'status':'recorded'})


class Rounds(test_production.Files):
    def setUp(self):
        test_production.Files.setUp(self)
        from tempfile import TemporaryDirectory
        from pathlib import Path
        tmp = TemporaryDirectory(dir='/tmp')
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)/'m'
        self.config = self.work/'mission.json'
        self.data = read_json(test_production.ROOT/'configs/mission.example.json')
        self.data.update(course=self.course.name,robots=self.data['robots'][:1],tasks=self.data['tasks'][:1])
        self.data['robots'][0]['start_center_map'] = [-.85,-.55,0.]
        self.data['tasks'][0]['goal_center_map'] = [.85,-.55,0.]

    def test_reject_scene_override(self):
        self.data['robots'][0]['coverage'] = {}
        write_json(self.config,self.data)
        with self.assertRaisesRegex(ValueError,'override'):
            prepare_mission(self.config,self.root)

    def test_parked_destination_does_not_block_other_ready_job(self):
        first = self.data['robots'][0]
        robots = {'robot01':first, 'robot02':dict(first,robot='robot02',start_center_map=[.85,-.55,0.])}
        urgent = self.data['tasks'][0]
        other = dict(urgent,id='other',priority=1,goal_center_map=[.85,.55,0.])
        case = load_case(self.course)
        jobs = dispatch(robots,[urgent,other],set(),case.grid,case.settings['clearance_m'])
        self.assertEqual(jobs,{'robot01':other})
        with self.assertRaisesRegex(ValueError,'cyclic'):
            dispatch(robots,[urgent,dict(other,after=['other'])],set(),case.grid,case.settings['clearance_m'])

    def test_checked_single_vehicle_handoff(self):
        write_json(self.config,self.data)
        prepare_mission(self.config,self.root)
        state = read_json(self.root/'mission.json')
        folder = verify_leg(self.root,state)
        state['tasks'][0]['goal_center_map'][0] = 1.
        with self.assertRaisesRegex(ValueError,'assignment'):
            verify_leg(self.root,state)
        state = read_json(self.root/'mission.json')
        proof = dict(status='passed',case_sha256='other',final_center_map=(.85,-.55,0.))
        write_json(folder/'evaluation.json',proof)
        with self.assertRaisesRegex(ValueError,'wrong vehicle'):
            finish(self.root,state,proof)
        self.assertFalse(state['done'])
        proof['case_sha256'] = digest(folder/'case.json')
        write_json(folder/'evaluation.json',proof)
        finish(self.root,state,proof)
        self.assertEqual(read_json(self.root/'complete.json')['done'],['load_a'])

    def test_retreat_budget(self):
        prepare(self.course,self.run_dir)
        case = verify_run(self.run_dir)
        case.settings['fleet'] = {'pullouts':{'robot01':[[0.,0.,0.]]}}
        params = nav_parameters(case)['controller_server']['ros__parameters']
        self.assertGreater(params['progress_checker']['movement_time_allowance'],45.)


class Reports(test_production.Files):
    build = test_workbench.Batch.build

    def test_damaged_batch_member(self):
        rows = self.build()
        rows[0]['body_width_mm'] = 1
        write_json(self.run_dir/'batch.json',rows)
        write_json(self.run_dir/'r00002/evaluation.json',dict(status='failed',arrival={'seq':1}))
        summary = report(self.run_dir)
        self.assertEqual(summary[0]['status'],'invalid')
        self.assertEqual(summary[1]['status'],'incomplete')
        write_json(self.run_dir/'batch.json',[])
        with self.assertRaises(ValueError):
            roster(self.run_dir)
