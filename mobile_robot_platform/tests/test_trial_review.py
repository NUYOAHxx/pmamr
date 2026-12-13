"""Synthetic fault injections only. These are not navigation outcomes."""
from dataclasses import replace
from math import radians
import unittest

from core import load_manifest
from core.models import Pose2D
from core.trial_review import Reset, Sample, Trial, review, error
from sim.preflight import inventory


class EvidenceTests(unittest.TestCase):
    def setUp(self):
        cfg = load_manifest('config/fixture.json')
        goal = replace(cfg.mission.goals[0],center_pose=Pose2D(0,0,0))
        self.cfg = replace(cfg,mission=replace(cfg.mission,goals=(goal,)+cfg.mission.goals[1:]))
        self.trial = Trial(cfg.run_id,goal.id,'unit',1,'req1')
        self.reset = Reset(self.trial,0,.01,.02,cfg.mission.start.base_pose,True,True,True,True,True)
        self.frames = [Sample(self.trial,i,.04+i*cfg.profile.dt_s,Pose2D(0,0,0),0,0,True,(),False)
                       for i in range(32)]
        self.sent = self.frames[1].time_s

    def assess(self, **changes):
        args = dict(cfg=self.cfg,trial=self.trial,reset=self.reset,samples=self.frames,
                    goal_sent_s=self.sent,navigation_ok=True)
        return review(**{**args,**changes})

    def test_precision_M05(self):
        for x,y,yaw,expected in [(.003,0,3,'passed'),(.003001,0,0,'failed'),
                                (0,0,3.001,'failed'),(.0022,.0022,0,'failed'),(.004,0,0,'failed')]:
            frames = self.frames[:1]+[replace(s,world_base=Pose2D(x,y,radians(yaw))) for s in self.frames[1:]]
            self.assertEqual(self.assess(samples=frames)['status'],expected)
        self.assertAlmostEqual(error(Pose2D(0,0,radians(179)),Pose2D(0,0,radians(-179)))[1],2)

    def test_center_and_registration(self):
        transform = Pose2D(2,-3,radians(90))
        offset = Pose2D(.1,0,0)
        c = self.cfg
        goal = replace(c.mission.goals[0],center_pose=offset)
        cfg = replace(c,scene=replace(c.scene,world_T_map=transform),
                      vehicle=replace(c.vehicle,base_T_center=offset),
                      mission=replace(c.mission,goals=(goal,)+c.mission.goals[1:]))
        frames = [replace(s,world_base=transform) for s in self.frames]
        self.assertEqual(self.assess(cfg=cfg,samples=frames)['status'],'passed')
        self.assertIn('RESET_GT',self.assess(cfg=cfg)['invalid'])

    def test_reset_and_identity(self):
        for change in [dict(trial=replace(self.trial,epoch=2)),dict(start_free=False),
                       dict(tf_ready=False),dict(stopped=False),dict(sensors_fresh=False),
                       dict(costmap_cleared=False),dict(acknowledged_s=5.1),
                       dict(map_base=Pose2D(.0011,0,0)),dict(map_base=Pose2D(0,0,radians(.11)))]:
            self.assertEqual(self.assess(reset=replace(self.reset,**change))['status'],'invalid')
        self.assertIn('RESET_GT',self.assess(samples=self.frames[1:])['invalid'])
        self.assertIn('GT_MISSING',self.assess(samples=[])['invalid'])

    def test_coverage_and_gap(self):
        for patch,code in [(dict(seq=100),'GT_GAP'),(dict(time_s=0),'GT_GAP'),
                           (dict(trial=replace(self.trial,trial_id='old')),'IDENTITY'),
                           (dict(hits=None),'COLLISION_COVERAGE'),(dict(pose_write=None),'POSE_WRITE_UNKNOWN'),
                           (dict(yaw_rate_radps=float('nan')),'GT_INVALID')]:
            frames=self.frames.copy()
            frames[3]=replace(frames[3],**patch)
            out=self.assess(samples=frames)
            self.assertIn(code,out['invalid'])
            self.assertIsNone(out['reading'])

    def test_stop_and_deadline(self):
        for patch in [dict(center_speed_mps=.0021),dict(yaw_rate_radps=radians(.21)),dict(zero_command=False)]:
            frames=self.frames.copy()
            frames[14]=replace(frames[14],**patch)
            self.assertIn('NOT_SETTLED',self.assess(samples=frames)['failures'])
        c=replace(self.cfg,profile=replace(self.cfg.profile,goal_timeout_s=.49))
        out=self.assess(cfg=c)
        self.assertIn('TIMEOUT',out['failures'])
        self.assertIsNone(out['reading'])

    def test_contact_and_write(self):
        for i in (2,3,7):
            self.frames[i]=replace(self.frames[i],hits=('body-wall',))
        self.frames[-1]=replace(self.frames[-1],pose_write=True)
        out=self.assess(navigation_ok=False)
        self.assertEqual(out['contact_starts'],2)
        self.assertEqual(out['failures'],['COLLISION','NAV','POSE_WRITE'])

    def test_inventory_scope(self):
        data=inventory()
        self.assertEqual(data['formal_status'],'not_run')
        self.assertEqual(data['formal_trials'],0)
        self.assertEqual({e['drive'] for e in data['fixtures']},{'diff','mecanum','omni4','dual_steer'})
        for entry in data['fixtures']:
            self.assertEqual(len(entry['fixture_goals']),9)
