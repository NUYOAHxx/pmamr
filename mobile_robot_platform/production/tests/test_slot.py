from math import sin,cos,pi
from unittest import TestCase
from vehicle_core.model import MODELS, Pose, STOP
from vehicle_core.drive import Actuation, motion_step
from vehicle_core.slot import entry, straight
from vehicle_core.protocol import Ownership
from evaluation.verify import check_bay


class Slot(TestCase):
    def test_straight_in_and_back(self):
        for m in MODELS.values():
            with self.subTest(model=m.name):
                goal = Pose(2.,4.,pi/3)
                gate = entry(goal,2.25)
                base,state = m.base(gate),Actuation.stopped(m)
                case = dict(goal_center_map=[2.,4.,pi/3],map_from_world=[0,0,0],
                            vehicle_model=m.snapshot(),floor_z_m=0.)
                frames = []
                for phase,target in [('insert',goal),('exit',gate)]:
                    for _ in range(4000):
                        cmd = straight(m,m.center(base),target,phase)
                        frames.append(dict(phase=phase,drive_vxyw=state.twist.vector,demand_vxyw=cmd.vector,
                                           xyz=[base.x,base.y,0.],xyzw=[0,0,sin(base.yaw/2),cos(base.yaw/2)]))
                        if cmd==STOP and state.twist==STOP:
                            break
                        base,state,_ = motion_step(m,base,state,cmd,1/60)
                    else:
                        self.fail('did not converge')
                result = check_bay(frames,case,2.25)
                self.assertTrue(result['exit_passed'])
                self.assertLess(result['exit_error_mm'],.1)
                frames[-20]['demand_vxyw'] = (.01,0.,0.)
                with self.assertRaises(ValueError):
                    check_bay(frames,case,2.25)

    def test_line_departure_is_not_corrected_by_spinning(self):
        for pose in [Pose(0,.004,0),Pose(0,0,.003),Pose(1.01,0,0)]:
            with self.assertRaises(ValueError):
                straight(MODELS['mecanum'],pose,Pose(1,0,0),'insert')

    def test_no_early_completion_or_wrong_direction(self):
        for stage,kind,fields in [('settle','phase',dict(phase='done')),
                                  ('exit','drive',dict(phase='exit',twist=[.01,0,0,0,0,0],source_ns=1)),
                                  ('insert','drive',dict(phase='insert',twist=[0,0,0,0,0,.1],source_ns=1))]:
            control = Ownership('case',bay=True)
            control.check_clock(1,0.)
            control.receive(dict(kind='hello',seq=1,ack_ns=1,case_sha256='case'),0.,STOP)
            control._phase(stage)
            control.receive(dict(kind=kind,seq=2,ack_ns=1,**fields),0.,STOP)
            self.assertEqual(control.phase,'fault')


def replay_bay(case, inspect=None):
    """Exercise the selected approach from rest at the gate, without ROS/Kit."""
    from vehicle_core.slot import rotate, departure
    m = case.model
    base,state = m.base(case.nav_goal),Actuation.stopped(m)
    pivot,end = departure(m,case.nav_goal,case.turn)
    frames = []
    for phase,target in [('insert',case.goal),('exit',case.nav_goal),('turn',pivot),('depart',end)]:
        for _ in range(2500):
            cmd = (rotate(m,base,m.base(target),case.turn) if phase=='turn' else
                   straight(m,m.center(base),target,phase,0. if phase=='depart' else case.entry_slope))
            frames.append(dict(phase=phase,drive_vxyw=state.twist.vector,demand_vxyw=cmd.vector,
                               xyz=[base.x,base.y,0.],xyzw=[0,0,sin(base.yaw/2),cos(base.yaw/2)]))
            if cmd==STOP and state.twist==STOP:
                break
            before = base
            base,state,travel = motion_step(m,before,state,cmd,1/60)
            if state.mode=='aligning' and before!=base:
                raise AssertionError('motion before steering alignment')
            if inspect:
                inspect(before,travel,phase)
        else:
            raise AssertionError(phase+' did not converge')
    return check_bay(frames,case.settings,case.entry_distance)


class Adaptive(TestCase):
    def test_no_room_to_turn(self):
        from vehicle_core.slot import search
        from unittest.mock import Mock
        grid = Mock()
        grid.footprint_free.side_effect = lambda p,*a,**kw: abs(p.yaw)<.01
        with self.assertRaisesRegex(ValueError,'no turn'):
            search(grid,MODELS['differential'],Pose(0,0,0),.25,.10,Pose(-2,0,0),.2)

    def test_wrong_velocity_and_early_done_are_locked(self):
        for phase,fields in [('turn',[.01,0,0,0,0,0]),('turn',[0,0,0,0,0,-.1]),
                             ('insert',[.01,.01,0,0,0,0]),('depart',[.01,0,0,0,0,0]),('exit',None)]:
            control = Ownership('case',MODELS['mecanum'],bay=True,slope=-.5,turn=pi/2)
            control.check_clock(1,0.)
            control.receive(dict(kind='hello',seq=1,ack_ns=1,case_sha256='case'),0.,STOP)
            control._phase(phase)
            control.receive(dict(kind='drive' if fields else 'phase',seq=2,ack_ns=1,
                                 phase=phase if fields else 'done',twist=fields,source_ns=1),0.,STOP)
            self.assertEqual(control.phase,'fault')

    def test_diagonal_sweep_checks_between_endpoints(self):
        from vehicle_core.course import Grid
        m = MODELS['mecanum']
        data = bytearray([1])*40000
        data[100*200+100] = 101
        grid = Grid(200,200,.02,[-2.,-2.,0.],bytes(data))
        for sign in (-1,1):
            for a in (-.7,.7):
                self.assertTrue(grid.footprint_free(Pose(a,a*sign,0.),m,.1))
            self.assertFalse(grid.footprint_free(Pose(0,0,0),m,.1,longitudinal=.7,lateral=sign*.7))
            self.assertFalse(grid.footprint_free(Pose(0,0,0),m,.1,longitudinal=-.7,lateral=-sign*.7))
            self.assertTrue(grid.footprint_free(Pose(-.6,.6*sign,0),m,.1,longitudinal=.7,lateral=sign*.7))
