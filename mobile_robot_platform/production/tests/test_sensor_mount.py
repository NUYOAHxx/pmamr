import unittest
from vehicle_core.model import MODELS, load_model, recorded_model
from vehicle_core.mechanics import selection
from vehicle_core.sensor_mount import layout, parts, body_boxes, optical_bay
from vehicle_core.design import parts_for
from vehicle_core.perception import scan_heights
from vehicle_core.sensor_coverage import coverage,sample
from vehicle_core.model import Pose


class Mount(unittest.TestCase):
    def build(self, name='differential', **kwargs):
        values = dict(roof_lidar=True,front_camera=True)
        values.update(kwargs)
        return selection(name,[840,510,612],1.2,values)

    def test_mount_is_external_and_frame_agrees(self):
        for name in MODELS:
            spec=self.build(name)
            model=load_model(spec)
            rig=layout(model)
            self.assertAlmostEqual(model.envelope_height,.8)
            self.assertEqual(scan_heights(model),scan_heights(MODELS[name]))
            self.assertEqual(recorded_model(dict(vehicle=spec,vehicle_model=model.snapshot())),model)
            self.assertGreater(rig['camera'][0],rig['lidar'][0]+.045)
            self.assertGreater(rig['camera'][2],model.height)
            self.assertEqual(len([p for p in parts_for(model) if p.name.startswith('Sensor')]),8)
            for p in parts(model):
                self.assertGreaterEqual(p.position[2]-p.size[2]/2,model.height-1e-9)
                self.assertGreater(abs(p.position[2]-rig['lidar'][2]),p.size[2]/2)

    def test_usd_camera_extrinsics(self):
        try:
            from pxr import Usd, Gf
        except ImportError:
            self.skipTest('OpenUSD unavailable')
        from isaac_runtime.sensors import install_camera
        from math import sin,cos,radians
        m=load_model(self.build(camera_pitch_deg=15))
        stage=Usd.Stage.CreateInMemory()
        camera=install_camera(stage,'/Robot',m)
        transform=camera.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        axis=transform.TransformDir(Gf.Vec3d(0,0,-1))
        self.assertAlmostEqual(axis[0],cos(radians(15)),places=5)
        self.assertAlmostEqual(axis[2],-sin(radians(15)),places=5)
        for a,b in zip(transform.ExtractTranslation(),layout(m)['camera'], strict=True):
            self.assertAlmostEqual(a,b)
        self.assertAlmostEqual(camera.GetHorizontalApertureAttr().Get() / camera.GetFocalLengthAttr().Get(),2.)

    def test_pitch_reduces_blind_zone_until_body_blocks_view(self):
        normal=layout(load_model(self.build()))
        tilted=layout(load_model(self.build(camera_pitch_deg=15)))
        self.assertLess(tilted['ground_near_m'],normal['ground_near_m'])
        self.assertLess(tilted['camera'][2],normal['camera'][2])
        self.assertIn('车身',coverage(load_model(self.build(camera_pitch_deg=35)))['cameras'][0]['blocked'])

    def test_occlusion_and_cargo(self):
        for args in [dict(mast_x_mm=400),dict(mast_y_mm=250),
                     dict(loaded=True,mast_x_mm=220,mast_height_mm=400),
                     dict(front_camera=False,record_rgb=True),dict(camera_fov_deg=170)]:
            with self.subTest(args=args), self.assertRaises(ValueError):
                self.build(**args)
        m=load_model(self.build(loaded=True,mast_height_mm=300))
        self.assertGreater(layout(m)['lidar'][2],m.height+m.payload[2])
        self.assertAlmostEqual(m.envelope_height,.94)
        self.assertIsNone(layout(MODELS['differential']))
        self.assertNotIn('mast_x_mm',load_model(dict(model='differential',design={'wall_mm':1.5})).snapshot()['design'])

    def test_high_load_is_valid_and_shadows_only_rear(self):
        m=load_model(self.build(loaded=True,load_height=500))
        r=coverage(m)
        self.assertTrue(0<r['roof_blocked_deg']<180)
        self.assertTrue(r['masks']['Roof'][180])
        self.assertFalse(r['masks']['Roof'][0])
        self.assertAlmostEqual(m.envelope_height,1.112)
        self.assertEqual(coverage(load_model(self.build(loaded=True,mast_height_mm=300)))['roof_blocked_deg'],0)
        self.assertIn('车身',coverage(load_model(self.build(mast_x_mm=0)))['cameras'][0]['blocked'])

    def test_low_pair_and_side_coverage(self):
        for name in MODELS:
            m=load_model(self.build(name,front_camera=False,roof_lidar=False,loaded=True,
                         low_front=True,low_rear=True,side_cameras=True,rear_camera=True))
            self.assertEqual(len(layout(m)['scanners']),2)
            self.assertEqual(len(layout(m)['cameras']),3)
            self.assertAlmostEqual(m.envelope[2]-m.envelope[0],.875)
            self.assertEqual(coverage(m)['directions']['倒车'],100.)
            self.assertEqual('左移' in coverage(m)['directions'],m.holonomic)
            self.assertEqual(recorded_model(dict(vehicle=self.build(name,front_camera=False,roof_lidar=False,loaded=True,
                         low_front=True,low_rear=True,side_cameras=True,rear_camera=True),vehicle_model=m.snapshot())),m)

    def test_integrated_full_kit_preserves_actual_envelope(self):
        for name,base in MODELS.items():
            with self.subTest(name=name):
                spec = self.build(name, integrated_sensors=True, mounted_navigation=True,
                                  low_front=True, low_rear=True, rear_camera=True, side_cameras=True,
                                  mast_x_mm=2500, mast_y_mm=-2500, camera_pitch_deg=35)
                model = load_model(spec)  # selection() checks every transformed part vertex.
                self.assertEqual(model.envelope,base.envelope)
                self.assertEqual(model.envelope_height,base.height)
                self.assertEqual(recorded_model(dict(vehicle=spec,vehicle_model=model.snapshot())),model)
                rig = layout(model)
                self.assertIsNone(rig['mount'])
                self.assertAlmostEqual(rig['camera'][0],model.center_x+model.length/2)
                report = coverage(model)
                self.assertEqual(len(report['cameras']),4)
                self.assertTrue(all(not c['blocked'] for c in report['cameras']))
                self.assertTrue(0 < report['roof_blocked_deg'] < 120)
                self.assertFalse(any(report['masks']['Roof'][::90]))
                self.assertEqual(report['directions']['倒车'],100.)

    def test_integrated_beams_and_supports(self):
        model = load_model(self.build(integrated_sensors=True,low_front=True,low_rear=True))
        rig = layout(model)
        floor,ceiling = optical_bay(model)
        solids = dict(body_boxes(model))
        self.assertAlmostEqual(solids['Geometry'][5],floor)
        self.assertAlmostEqual(solids['Deck'][2],ceiling)
        kit = {p.name:p for p in parts(model)}
        def limits(p):
            return p.position[2]-p.size[2]/2,p.position[2]+p.size[2]/2
        for i in range(4):
            lo,hi = limits(kit[f'SensorPost{i}'])
            self.assertAlmostEqual(lo,floor)
            self.assertAlmostEqual(hi,ceiling)
        self.assertAlmostEqual(limits(kit['SensorLidarBase'])[0],floor)
        self.assertAlmostEqual(limits(kit['SensorLidarCap'])[1],ceiling)
        for label,pos in [('Lidar',rig['lidar'])]+[(r['name'],r['origin']) for r in rig['scanners']]:
            for name,p in kit.items():
                if name.startswith('Sensor'+label):
                    lo,hi = limits(p)
                    self.assertFalse(lo <= pos[2] <= hi,name)
            for box in solids.values():
                self.assertFalse(all(lo<=v<=hi for lo,v,hi in zip(box[:3],pos,box[3:], strict=True)))

    def test_integrated_cargo_and_space_limits(self):
        spec = self.build(integrated_sensors=True,loaded=True,load_height=500,load_width=700)
        model = load_model(spec)
        self.assertAlmostEqual(model.envelope_height,1.112)
        self.assertAlmostEqual(model.envelope[3]-model.envelope[1],.700)
        with self.assertRaisesRegex(ValueError,'光学层'):
            load_model(dict(model='differential',overrides=dict(height=.46),
                            design=dict(integrated_sensors=True,roof_lidar=True)))

    def test_navigation_requires_pair_not_roof_and_preserves_legacy_snapshot(self):
        for key in ('integrated_sensors','mounted_navigation'):
            with self.assertRaises(ValueError):
                load_model(dict(model='differential',design={key:1}))
        for low in ({},{'low_front':True},{'low_rear':True}):
            with self.assertRaisesRegex(ValueError,'低位'):
                self.build(mounted_navigation=True,**low)
        spec = self.build(roof_lidar=False,front_camera=False,low_front=True,low_rear=True,
                          mounted_navigation=True)
        model = load_model(spec)
        self.assertTrue(model.snapshot()['design']['mounted_navigation'])
        self.assertIsNone(layout(model)['lidar'])
        del spec['design']['mounted_navigation']
        old = load_model(spec).snapshot()
        self.assertNotIn('mounted_navigation',old['design'])
        self.assertNotIn('integrated_sensors',old['design'])
        self.assertEqual(recorded_model(dict(vehicle=spec,vehicle_model=old)),load_model(spec))

    def test_independent_rays_preserve_blind_and_no_return(self):
        m=load_model(self.build(loaded=True,scan_record=True,scan_delay_ms=20,scan_bias_mm=10))
        result=sample(m,Pose(0,0,0),lambda x,y,yaw,z:(1.,None),[],100)
        self.assertEqual(result['available_ns'],20000100)
        ranges=result['scanners'][0]['ranges_m']
        self.assertEqual(ranges[0],-1)
        self.assertEqual(ranges[180],1.01)
        self.assertIsNone(sample(m,Pose(0,0,0),lambda *args:(None,None),[],101)['scanners'][0]['ranges_m'][180])
        m=load_model(self.build(scan_record=True,scan_loss_pct=100))
        self.assertTrue(sample(m,Pose(0,0,0),None,[],50)['scanners'][0]['dropped'])

    def test_independent_spacers_and_coverage_threshold(self):
        m=load_model(self.build(low_front=True,low_rear=True,front_lift_mm=10,integrated_sensors=True,mounted_navigation=True))
        sensors=layout(m)['scanners']
        self.assertAlmostEqual(sensors[0]['origin'][2]-sensors[1]['origin'][2],.01)
        self.assertAlmostEqual(m.envelope_height,.612)
        tags={p.name:p for p in parts_for(m)}
        spacer=tags['SensorFrontLeftSpacer']
        bracket=tags['SensorFrontLeftBracket']
        self.assertAlmostEqual(spacer.position[2]+.005,bracket.position[2]-.003)
        matrix=coverage(m)['height_matrix']
        self.assertEqual(matrix['230']['前进'],0)
        self.assertEqual(matrix['230']['倒车'],100)
        self.assertEqual(matrix['300'],coverage(m)['directions'])
        with self.assertRaisesRegex(ValueError,'裙边净空'):
            self.build(low_front=True,front_lift_mm=40)
