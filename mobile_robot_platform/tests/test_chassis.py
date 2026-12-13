"""Preset chassis geometry, directions and preview/export parity."""
import json
from math import hypot, sin, cos
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory
import unittest

from core.kinematics import Kinematics
from sim.chassis import templates
from studio.config import models, presets
from studio.server import assets

try:
    from pxr import Usd, UsdGeom
except ImportError:
    Usd = None


class Chassis(unittest.TestCase):
    def test_sweeps(self):
        # Complete swept disks include fork, drive unit, encoder and eccentric wheel.
        def extent(key):
            return max(hypot(x,y) for points,_,_ in templates()[key].values()
                       for x,y,z in points)
        caster = extent('caster')
        steer = max(extent('steer'),hypot(80,25))
        self.assertLess(caster,73)
        self.assertLess(steer,104)
        self.assertGreater(255-140-steer,11)
        self.assertGreater(280-caster-steer,103)
        self.assertGreater(275-caster-80,122)
        for key in ('plain','omni','positive','negative'):
            vertices = [v for pts,_,_ in templates()[key].values() for v in pts]
            self.assertAlmostEqual(max(hypot(x,z) for x,y,z in vertices),80,places=5)
            self.assertLessEqual(max(abs(y) for x,y,z in vertices),25)
            self.assertAlmostEqual(min(z for x,y,z in vertices),-80)

    def test_pin_projection(self):
        # First pin lies at the contact patch. Its unit X projection is the
        # rolling constraint in the wheel frame, including the handedness.
        for key in ('mecanum','omni4'):
            v,lim = models(presets()[key])
            for twist in ((.2,0,0),(0,.2,0),(0,0,.4)):
                rates,_ = Kinematics(v,lim).inverse(twist)
                for w,rate in zip(v.wheels,rates):
                    shape = {None:'omni',-1:'negative',1:'positive'}[w.handedness]
                    pts = templates()[shape]['pin'][0]
                    a,b = pts[0],pts[10]
                    slope = (b[1]-a[1])/(b[0]-a[0])
                    self.assertAlmostEqual(slope,w.handedness or 0)
                    x,y,_ = w.xyz_m
                    c,s = cos(w.yaw_rad),sin(w.yaw_rad)
                    vx,vy,omega = twist
                    self.assertAlmostEqual(rate*w.radius_m,(c-s*slope)*(vx-y*omega)
                                           +(s+c*slope)*(vy+x*omega))

    @unittest.skipUnless(Usd and shutil.which('node'), 'needs OpenUSD and Node')
    def test_studio_usd(self):
        import numpy as np
        from sim import export_vehicle
        with TemporaryDirectory() as tmp:
            files = assets()
            for name in ('parts','mesh'):
                Path(tmp,name+'.mjs').write_bytes(files['/model3d/'+name+'.js'][1]
                                                  .replace(b'parts.js',b'parts.mjs'))
            for key,p in presets().items():
                script = """import {chassis} from './mesh.mjs';
                const p=JSON.parse(process.argv[1]);
                const wheels=p.wheels.map(w=>({...w,yaw:w.angle}));
                console.log(JSON.stringify(chassis(p,wheels,[],true).map(f=>f.points)))"""
                raw = subprocess.check_output(['node','--input-type=module','-e',script,
                                               json.dumps(p)],cwd=tmp)
                def signature(face):
                    return tuple(tuple(round(float(x)*1e6) for x in v) for v in face)
                preview = sorted(map(signature,json.loads(raw)))
                stage = Usd.Stage.Open(str(export_vehicle(models(p)[0],key+'.usda',root=tmp)))
                faces,contacts = [],set()
                for prim in stage.Traverse():
                    if not prim.IsA(UsdGeom.Mesh):
                        continue
                    mesh = UsdGeom.Mesh(prim)
                    m = np.asarray(mesh.ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
                    pts = np.asarray(mesh.GetPointsAttr().Get())@m[:3,:3]+m[3,:3]+[0,0,.325]
                    self.assertGreaterEqual(pts[:,2].min(),-1e-7)
                    if pts[:,2].min()<1e-7:
                        contacts.add(str(prim.GetPath()))
                    ids = np.asarray(mesh.GetFaceVertexIndicesAttr().Get())
                    i = 0
                    for n in mesh.GetFaceVertexCountsAttr().Get():
                        faces.append(signature(pts[ids[i:i+n]]))
                        i += n
                self.assertEqual(len(contacts),6 if key=='diff' else 4)
                self.assertEqual(len(faces),len(preview))
                # Submicrometre roundoff at half-grid coordinates is acceptable.
                for a,b in zip(sorted(faces),preview):
                    self.assertEqual(len(a),len(b))
                    self.assertTrue(all(abs(i-j)<=1 for u,v in zip(a,b) for i,j in zip(u,v)),
                                    (key,a,b))

    def test_corner_omni_candidates(self):
        from dataclasses import replace
        from math import radians
        v,lim = models(presets()['omni4'])
        for angles,gap in [((135,45,-135,-45),80.89), ((180,90,-90,0),87.99)]:
            wheels = []
            for w,deg in zip(v.wheels,angles):
                a = radians(deg)
                if gap<81:
                    self.assertAlmostEqual(a,w.yaw_rad)
                wheels.append(replace(w,yaw_rad=a,axis=(-sin(a),cos(a),0)))
                x,y,z = (round(t*1000) for t in w.xyz_m)
                self.assertEqual((abs(x),abs(y),z),(285,155,-245))
                pts = [(x+u*cos(a)-b*sin(a),y+u*sin(a)+b*cos(a),80+h)
                       for key in ('omni','inward') for vertices,_,_ in templates()[key].values()
                       for u,b,h in vertices]
                self.assertAlmostEqual(min(t for _,_,t in pts),0)
                self.assertTrue(all(abs(i)<405 and abs(j)<255 and i*x>0 and j*y>0
                                    for i,j,t in pts))
                self.assertTrue(all(173<abs(i)<350 for i,j,t in pts if t>=206))
                # Use the full 80 x 25 half-envelope for every wheel phase.
                inward = max(80*abs(sin(a))+25*abs(cos(a)),
                             max(155-abs(j) for _,j,_ in pts))
                if y>0:
                    upper = inward
                else:
                    self.assertGreater(310-upper-inward,gap)
            solver = Kinematics(replace(v,wheels=tuple(wheels)),lim)
            for row in solver.rows:
                self.assertGreater(row[2],0)
            for twist in ((.1,0,0),(0,.1,0),(0,0,.1)):
                rates,_ = solver.inverse(twist)
                for actual,target in zip(solver.forward(rates),twist):
                    self.assertAlmostEqual(actual,target)
