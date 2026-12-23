"""Offset swivel, tyre roll, mounting datum and full swept clearance."""
from math import hypot,pi
from unittest import TestCase

from vehicle_core.casters import advance,layout
from vehicle_core.design import vertex
from vehicle_core.geometry import surface
from vehicle_core.model import MODELS, Pose, load_model
from vehicle_core.visual import base_parts, frame_bottom


class Casters(TestCase):
    def test_straight_reverse_and_stopped(self):
        c = layout(MODELS['differential'])[0]
        a,b = Pose(0,0,0),Pose(.20,0,0)
        angles = advance(c,(0.,0.),a,b)
        self.assertAlmostEqual(angles[0],0.)
        self.assertAlmostEqual(angles[1],.20/c.radius)
        self.assertEqual(advance(c,angles,b,b),angles)
        back = advance(c,angles,b,a)
        self.assertAlmostEqual(back[0],0.)
        self.assertAlmostEqual(back[1],0.)

    def test_turn_and_sideways_alignment(self):
        a = Pose(0.,0.,0.)
        rear,_,front,_ = layout(MODELS['differential'])
        self.assertLess(advance(rear,(0.,0.),a,Pose(0.,0.,.04))[0],0.)
        self.assertGreater(advance(front,(0.,0.),a,Pose(0.,0.,.04))[0],0.)
        c = layout(MODELS['dual_steer'])[0]
        angle,roll = advance(c,(0.,0.),a,Pose(0.,.40,0.))
        self.assertAlmostEqual(angle,pi/2,places=4)
        self.assertGreater(roll,0.)

    def test_swivel_envelope_and_ground(self):
        for name,model in MODELS.items():
            mounts = layout(model)
            if name not in ('dual_steer','differential'):
                self.assertFalse(mounts)
                continue
            self.assertEqual(len(mounts),4 if name=="differential" else 2)
            for k in range(24):
                q = k*pi/12
                parts = list(base_parts(model,[0.,0.],[0.,0.],[(q,q/2)]*len(mounts)))
                self.assertFalse(any(p.sphere for p in parts))
                for c in mounts:
                    group = {p.name.split('/')[1]:p for p in parts if p.name.startswith(c.name+'/')}
                    self.assertAlmostEqual(group['Plate'].position[2]+.0035,frame_bottom(model))
                    x,y,z = group['Tread'].position
                    self.assertAlmostEqual(hypot(x-c.x,y-c.y),c.trail)
                    self.assertAlmostEqual(z-group['Tread'].size[0]/2,0.)
                    for part in group.values():
                        for pt in surface(part.size,part.cylinder,part.corner)[0]:
                            x,y,z = vertex(part,pt)
                            self.assertLessEqual(hypot(x-c.x,y-c.y),c.sweep+1e-8)
                            self.assertTrue(-1e-8<=z<=c.height+1e-8)

    def test_four_mounts_and_manual_spacing(self):
        m = load_model(dict(model='differential',design=dict(caster_track_mm=280,caster_wheelbase_mm=590)))
        mounts = layout(m)
        self.assertEqual([c.name for c in mounts],['CasterRearLeft','CasterRearRight',
                                                   'CasterFrontLeft','CasterFrontRight'])
        for i,c in enumerate(mounts):
            self.assertAlmostEqual(c.x,m.center_x+(-.295 if i<2 else .295))
            self.assertAlmostEqual(c.y,m.center_y+(.14 if i%2==0 else -.14))
        with self.assertRaisesRegex(ValueError,'state count'):
            list(base_parts(m,[0.,0.],[0.,0.],[(0.,0.)]*2))
        for track in (-10,120,420):
            with self.assertRaises(ValueError):
                load_model(dict(model='differential',design=dict(caster_track_mm=track)))

    def test_rear_only_mounts(self):
        m = load_model(dict(model='differential', design=dict(caster_rear_only=True)))
        self.assertEqual([c.name for c in layout(m)], ['CasterRearLeft', 'CasterRearRight'])
        parts = list(base_parts(m, [0., 0.], [0., 0.], [(0., 0.)]*2))
        self.assertFalse(any(p.name.startswith('CasterFront') for p in parts))

    def test_reject_impossible_installations(self):
        for bad in (dict(caster_trail_mm=0),dict(caster_diameter_mm=175),dict(caster_width_mm=100)):
            with self.assertRaises(ValueError):
                load_model(dict(model='differential',design=bad))
        with self.assertRaisesRegex(ValueError,'caster swivel'):
            load_model(dict(model='dual_steer',overrides=dict(width=.32)))
        with self.assertRaisesRegex(ValueError,'conflicts'):
            load_model(dict(model='differential',overrides=dict(center_x=.29,
                       wheels=dict(Left=dict(y=.08),Right=dict(y=-.08)))))
