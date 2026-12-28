from collections import Counter
from dataclasses import replace
import json
from math import pi, hypot, tan
from pathlib import Path
from struct import unpack_from
from tempfile import TemporaryDirectory
from unittest import TestCase

from vehicle_core.design import export, parts_for, vertex
from vehicle_core.geometry import surface
from vehicle_core.model import MODELS, load_model
from vehicle_core.visual import base_parts, mounting_pattern, wheel_parts, multiply
from vehicle_core.workbench import sized_vehicle
from vehicle_core.viewer import write_viewer


class ReviewGeometry(TestCase):
    def test_manifold_and_positive_orientation(self):
        seen = set()
        for m in MODELS.values():
            for p in parts_for(m):
                key = p.size,p.cylinder,p.corner,p.sphere,p.wall,p.pattern
                if key in seen:
                    continue
                seen.add(key)
                pts,faces = surface(*key)
                edges = Counter((i,j) for f in faces for i,j in zip(f,f[1:]+f[:1], strict=True))
                self.assertTrue(all(count==1 and edges[b,a]==1 for (a,b),count in edges.items()),p.name)
                volume = 0
                for f in faces:
                    for i in range(1,len(f)-1):
                        (a,b,c),(d,e,g),(x,y,z) = (pts[j] for j in (f[0],f[i],f[i+1]))
                        volume += a*(e*z-g*y)+b*(g*x-d*z)+c*(d*y-e*x)
                self.assertGreater(volume,0,p.name)
                if p.pattern:
                    self.assertEqual(len(pts)-len(edges)//2+len(faces),2-2*(len(p.pattern)//3 if p.cylinder else 4))

    def test_resize_and_envelope(self):
        for name in MODELS:
            for size in ([700,490,420],[900,550,680],[1000,700,700]):
                m = load_model(sized_vehicle({'model':name},size))
                parts = parts_for(m)
                self.assertEqual(sum(p.name.startswith('Driver') for p in parts),len(m.wheels))
                self.assertAlmostEqual(max(p.position[2]+p.size[2]/2 for p in parts
                                           if p.name.startswith('Grip')),m.height)
                self.assertEqual(len(mounting_pattern(m)),4)

    def test_steering_extremes_and_spin(self):
        m = MODELS['dual_steer']
        a,b,c,d = m.envelope
        for angle in (m.wheels[0].steer_min,0.,pi/2,m.wheels[0].steer_max):
            for spin in (0.,1.1):
                parts = {p.name:p for p in base_parts(m,[spin]*2,[angle]*2)}
                mount = parts['FrontLeft/Housing']
                self.assertGreater(mount.position[2]-mount.size[2]/2,2*m.wheels[0].radius)
                for name,p in parts.items():
                    if '/' not in name:
                        continue
                    for pt in surface(p.size,p.cylinder)[0]:
                        x,y,z = vertex(p,pt)
                        self.assertTrue(a-1e-8<=x<=c+1e-8 and b-1e-8<=y<=d+1e-8 and z>=-1e-8,name)

    def test_accessories_and_validation(self):
        m = load_model(dict(model='mecanum',design=dict(vent_count=9,hub_bolts=5,roller_count=14,
                       optical_windows=False,hole_mm=11,wall_mm=3)))
        parts = parts_for(m)
        self.assertEqual(sum('Vent' in p.name for p in parts),18)
        self.assertEqual(sum('Stud' in p.name for p in parts),40)
        self.assertEqual(sum('/Roller' in p.name for p in parts),56)
        self.assertFalse(any('Lens' in p.name for p in parts))
        self.assertEqual(m.snapshot()['design']['hole_mm'],11)
        self.assertEqual(m.footprint,MODELS[m.name].footprint)
        for bad in (dict(vent_count=0),dict(roller_count=99),dict(hole_mm=True),dict(extra=1)):
            with self.assertRaises(ValueError):
                load_model(dict(model=m.name,design=bad))
        with self.assertRaises(ValueError):
            parts_for(replace(m,height=.19))

    def test_roller_crown_and_envelope(self):
        for name in ('mecanum','orthogonal_omni'):
            for n in range(8,15):
                model = load_model(dict(model=name,design=dict(roller_count=n)))
                wheel = model.wheels[0]
                parts = list(wheel_parts(model,wheel))
                for part in parts:
                    points = [vertex(part,v) for v in surface(part.size,part.cylinder,part.corner,
                                                               part.sphere,part.wall,part.pattern)[0]]
                    self.assertLessEqual(max(abs(y) for x,y,z in points),wheel.width/2+1e-8)
                    reach = max(hypot(x,z) for x,y,z in points)
                    self.assertLessEqual(reach,wheel.radius+1e-8)
                    if part.name.startswith('Roller'):
                        self.assertGreater(part.corner,0)
                        self.assertAlmostEqual(reach,wheel.radius)
                self.assertEqual(sum(p.name.startswith('Pin') for p in parts),
                                 2*n if name=='mecanum' else 4*n)

    def test_mecanum_ground_axis_matches_velocity_projection(self):
        m = MODELS['mecanum']
        for w in m.wheels:
            for angle in (pi/6,pi/4,pi/3):
                wheel = replace(w,roller_angle=angle)
                roller = next(p for p in wheel_parts(m,wheel) if p.name=='Roller9')
                q = roller.rotation
                x,y,z,_ = multiply(multiply(q,(0.,0.,1.,0.)),tuple(-a for a in q[:3])+(q[3],))
                self.assertAlmostEqual(z,0.)
                self.assertAlmostEqual(y/x,wheel.roller_hand*tan(angle))

    def test_gearmotor_output_aligned_with_axle(self):
        for name in ('differential','mecanum'):
            m = MODELS[name]
            parts = {p.name:p for p in parts_for(m)}
            for i,w in enumerate(m.wheels):
                for key in ('Motor','Gearbox','Axle'):
                    part = parts[key+str(i)]
                    self.assertAlmostEqual(part.position[0],w.x)
                    self.assertAlmostEqual(part.position[2],w.radius)
                self.assertAlmostEqual(abs(part.position[1]-w.y),w.width/2+part.size[2]/2)

    def test_exports(self):
        with TemporaryDirectory() as path:
            root = Path(path)
            designs = []
            for name in MODELS:
                out = root/name
                designs.append(export({'model':name},out))
                data = (out/'vehicle.glb').read_bytes()
                magic,version,total,size,kind = unpack_from('<4sIIII',data)
                self.assertEqual((magic,version,total,kind),(b'glTF',2,len(data),0x4e4f534a))
                header = json.loads(data[20:20+size])
                self.assertEqual(len(header['nodes']),1+len(designs[-1]['parts']))
                self.assertEqual(header['buffers'][0]['byteLength'],total-size-28)
                for acc in header['accessors']:
                    view = header['bufferViews'][acc['bufferView']]
                    self.assertEqual(view['byteLength'],12*acc['count'])
                    self.assertLessEqual(view['byteOffset']+view['byteLength'],total-size-28)
                self.assertEqual((out/'deck.dxf').read_text().splitlines().count('CIRCLE'),4)
                self.assertEqual(load_model(json.loads((out/'vehicle.json').read_text())),MODELS[name])
                compile((out/'assembly.FCMacro').read_text(),'macro','exec')
                with self.assertRaises(FileExistsError):
                    export({'model':name},out)
            write_viewer(root/'index.html',designs)
            html = (root/'index.html').read_text()
            self.assertNotIn('/*DATA*/',html)
            self.assertNotIn('https://',html)
