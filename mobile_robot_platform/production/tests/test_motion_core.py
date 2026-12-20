from unittest import TestCase
from math import inf

from evaluation.motion import diagnostics
from evaluation.standard_motion import run
from vehicle_core.experiments import comparison_grid
from vehicle_core.model import MODELS, Twist, Pose
from vehicle_core.travel import TravelSelector
from vehicle_core.perception import ANGLES


class MotionCore(TestCase):
    def test_four_chassis(self):
        result = run()
        self.assertEqual(len(result['checks']),26)
        self.assertTrue(result['passed'],[row for row in result['checks'] if not row['passed']])

    def test_bend_limit_and_escape(self):
        s = TravelSelector()
        m = MODELS['mecanum']
        p = Pose(0,0,0)
        clear = [inf]*len(ANGLES)
        s.plan(0,[(0,0),(.5,0),(.5,2)])
        s.update(0,p,.6,m,clear)
        turn = s.bound(Twist(.8,.2))
        self.assertLess(turn.v,.8)
        self.assertAlmostEqual(turn.w/turn.v,.25)
        self.assertEqual(s.bound(Twist(w=.4)),Twist(w=.4))
        s.update(100000000,p,.6,m,[.4]*len(clear))
        self.assertLess(s.bound(Twist(-.4)).v,0)
        self.assertGreater(s.bound(Twist(vy=.3)).vy,0)
        s.plan(150000000,[(0,0),(2,0)])
        for i in range(2,20):
            s.update(i*100000000,p,.1,m,clear)
        self.assertEqual(s.controller,'FollowPath')
        self.assertEqual(s.bound(Twist(.7)),Twist(.7))

    def test_grid(self):
        plan=dict(all=True,nav=True,axes=[[0,0,1]]*3)
        def grid(**opts):
            return comparison_grid('differential',[840,510,612],'navfn','dwb',plan,**opts)
        self.assertEqual(len(grid()['rows']),18)
        self.assertEqual(len(grid(fixed=True)['rows']),6)
        plan['axes'][0]=[-100,100,1]
        self.assertEqual(grid(),dict(count_exceeded=True,rows=[]))

    def test_odometry_residual(self):
        m = MODELS['differential']
        rates = list(m.wheel_rates(Twist(.3)))
        before = dict(phase='nav',physical=dict(target_rates=rates,target_angles=[0,0]))
        row = dict(reset=False,wheel_rad_s=rates,steer_rad=[0,0],measured_vxyw=[.2,0,0])
        report = diagnostics([before,row],m)
        self.assertAlmostEqual(report['odometry_error_p95_m_s'],.1)
        self.assertEqual(report['wheel_error_p95_rad_s'],0)
