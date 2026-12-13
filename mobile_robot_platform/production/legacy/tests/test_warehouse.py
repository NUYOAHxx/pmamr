"""Local geometric regression. No ROS, Kit or network calls."""
import importlib.util
import json
import math
import unittest
from dataclasses import replace
from tempfile import TemporaryDirectory
from pathlib import Path
from core.config import ROOT,load_manifest
from warehouse.generate import SEED, START, MARGIN, clear, generate, obstacles, sample
from warehouse.verify import check_route, inspect_scene, verify


class Warehouse(unittest.TestCase):
    def setUp(self):
        self.cfg=load_manifest('config/fixture.json')
        self.pad=max(math.hypot(*p) for p in self.cfg.vehicle.footprint())+MARGIN

    def test_crossings_and_tangencies(self):
        b=dict(block=(0,0,1,1))
        self.assertFalse(clear((-2,0),(2,0),b,0))
        self.assertFalse(clear((.5,.5),(.5,.5),b,0))
        self.assertFalse(clear((.5,-1),(.5,2),b,0))
        self.assertFalse(clear((-1,-.15),(2,-.15),b,.15))
        self.assertTrue(clear((-1,-.151),(2,-.151),b,.15))

    def test_sampling(self):
        boxes=obstacles()
        goals,paths=sample(boxes,self.pad,SEED)
        self.assertEqual((goals,paths),sample(boxes,self.pad,SEED))
        self.assertNotEqual(goals,sample(boxes,self.pad,SEED+1)[0])
        self.assertEqual(len(paths),9)
        self.assertEqual(len({p['yaw_deg'] for p in goals}),9)
        for g in goals:
            route=paths[g['id']]
            self.assertEqual(route[0],START)
            self.assertEqual(route[-1],(g['x_m'],g['y_m']))
            self.assertTrue(all(clear(p,q,boxes,self.pad) for p,q in zip(route,route[1:])))

    def test_sweep_rejects_thin_obstacle_and_final_turn(self):
        cfg=self.cfg
        goal=replace(cfg.mission.goals[0],center_pose=type(cfg.mission.start.center_pose)(2,0,math.pi/2))
        line=[[0,0],[2,0]]
        for ob in [(.99,-.1,1.01,.1),(1.95,.49,2.05,.51)]:
            with self.assertRaisesRegex(ValueError,'clearance'):
                check_route(cfg,goal,line,{'ob':ob},MARGIN)

    @unittest.skipUnless(importlib.util.find_spec('pxr') and importlib.util.find_spec('numpy'),
                         'needs OpenUSD and NumPy')
    def test_reopen_and_map_mismatch(self):
        (ROOT/'runs').mkdir(exist_ok=True)
        with TemporaryDirectory(dir=ROOT/'runs') as tmp:
            out=Path(tmp).relative_to(ROOT)/'test'
            generate(out)
            with self.assertRaises(FileExistsError):
                generate(out)
            verify(out)
            r=json.loads((ROOT/out/'verified.json').read_text())
            self.assertEqual(r['scene']['checked_pixels'],112000)
            self.assertEqual(len(r['results']),9)
            self.assertTrue(all(a['clearance_lower_m']>MARGIN for a in r['results']))
            scene=load_manifest(out/'manifest.json').scene
            pgm=scene.map_pgm.read_bytes()
            scene.map_pgm.write_bytes(pgm[:-1]+bytes([254]))
            with self.assertRaisesRegex(ValueError,'PGM mismatch'):
                inspect_scene(scene)
