"""Sizing matrix and cross-consumer checks (SI)."""
import json
from math import pi
from unittest import TestCase
from studio.config import effective, migrate, new_presets, presets, models
from studio.drive import step
from core.kinematics import Kinematics
from sim.chassis import body_layout, wheel_layout


class Resize(TestCase):
    def test_matrix(self):
        for drive,base in new_presets().items():
            for mode in ('auto','fixed','custom'):
                p=dict(base,mode=mode)
                for length,width,height in ((.81,.51,.65),(1.01,.61,.65),(.81,.51,.82)):
                    with self.subTest(drive=drive,mode=mode,length=length,height=height):
                        checked,v,limits=effective(dict(p,length=length,width=width,height=height))
                        self.assertEqual(migrate(json.loads(json.dumps(checked))),checked)
                        self.assertEqual(v,models(checked)[0])
                        self.assertEqual(v.caster_xy_m,tuple((c['x'],c['y']) for c in checked['casters']))
                        for key in ('wheels','casters'):
                            for old,w in zip(base[key],checked[key]):
                                for axis,delta in [('x',length-.81),('y',width-.51)]:
                                    change=delta/2 if mode=='auto' and old[axis] else 0
                                    self.assertAlmostEqual(abs(w[axis]),abs(old[axis])+change)
                        for w in v.wheels:
                            self.assertAlmostEqual(w.xyz_m[2]-w.radius_m,-height/2)
                            self.assertAlmostEqual(w.radius_m,.08)
                            self.assertAlmostEqual(w.width_m,.05)
                        solver=Kinematics(v,limits)
                        twist=(.12,0 if drive=='diff' else .03,.2)
                        for a,b in zip(solver.forward(*solver.inverse(twist)),twist):
                            self.assertAlmostEqual(a,b)
                        state=step(dict(params=checked,scene=dict(start=dict(x=0,y=0,yaw=0),
                            obstacles=[dict(x=.5,y=0,length=.05,width=.1,yaw=0)]),
                            state=None,cmd=dict(vx=0,vy=0,wz=0),dt=0))
                        self.assertEqual(state['collision'],length>1)
                for bad in (dict(length=.22,width=.15),dict(height=.24),dict(wheel_radius=.2)):
                    with self.assertRaises(ValueError):
                        models(dict(p,**bad))

    def test_legacy(self):
        for key,p in presets().items():
            fixed=migrate(dict(p,length=1.01,width=.61))
            self.assertEqual(fixed['mode'],'fixed')
            self.assertEqual(fixed['wheels'],p['wheels'])
            if key=='diff':
                self.assertAlmostEqual(fixed['casters'][0]['x'],.275*1.01/.81)
        p=presets()['omni4']
        p['wheels'][0]['angle']=0
        with self.assertRaisesRegex(ValueError,'旧布局'):
            migrate(p)

    def test_custom(self):
        for drive,p in new_presets().items():
            p.update(mode='custom',wheel_radius=.075,wheel_width=.048)
            if drive!='diff':
                for w in p['wheels']:w['angle']+=pi/180
            checked,v,lim=effective(p)
            for w in v.wheels:
                scale=list(wheel_layout(drive,w.xyz_m[1]>0,w.handedness,w.radius_m,w.width_m))[1][3]
                self.assertAlmostEqual(w.radius_m+150*scale[2],.230)
                if drive=='mecanum':
                    from math import tan
                    self.assertAlmostEqual(1/tan(w.roller_angle_rad),(.048/.05)/(.075/.08))
            self.assertEqual(migrate(dict(checked,manualBackup=checked)),checked)
        p=new_presets()['omni4']
        p.update(mode='custom')
        p['wheels'][0]['angle']+=.03
        with self.assertRaisesRegex(ValueError,'正交'):
            models(p)
        p=new_presets()['dual_steer']
        p.update(mode='custom')
        p['wheels'][0]['y']=.16
        with self.assertRaisesRegex(ValueError,'回转空间'):
            models(p)
        p['wheels'][0]['y']=.04
        p['casters'][0]['y']=-.08
        with self.assertRaisesRegex(ValueError,'干涉'):
            models(p)
        p['casters'].clear()
        with self.assertRaisesRegex(ValueError,'支撑'):
            models(p)
