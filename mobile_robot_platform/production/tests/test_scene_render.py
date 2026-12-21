"""Exercise real USD change notices with simulator imports stubbed out."""
import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

try:
    from pxr import Gf, Sdf, Usd, UsdPhysics, UsdRender
except ImportError:
    raise unittest.SkipTest('requires OpenUSD (usd-core)')


def load_scene():
    source = Path(__file__).resolve().parents[1] / 'isaac_runtime' / 'scene.py'
    spec = importlib.util.spec_from_file_location('scene_under_test', source)
    module = importlib.util.module_from_spec(spec)
    stubs = {name: SimpleNamespace() for name in ('carb', 'omni', 'omni.usd', 'omni.physx')}
    stubs['isaacsim.core.utils.stage'] = SimpleNamespace(is_stage_loading=None)
    with patch.dict(sys.modules, stubs):
        spec.loader.exec_module(module)
    return module.Scene


Scene = load_scene()
PRODUCT = '/Render/OmniverseKit/HydraTextures/ViewportTexture_0'


class RenderChanges(unittest.TestCase):
    def setUp(self):
        self.stage = Usd.Stage.CreateInMemory()
        self.scene = Scene.__new__(Scene)
        self.scene.stage = self.stage
        self.scene.vehicles = {'robot': SimpleNamespace(robot_path='/MRP_robot')}
        self.scene.render_paths = []
        self.scene.changed_environment = None

    def watch(self):
        self.scene._watch_stage()
        self.addCleanup(self.scene.stage_notice.Revoke)

    def test_stream_and_sensor_lifecycle(self):
        self.watch()
        product = UsdRender.Product.Define(self.stage, PRODUCT)
        product.CreateResolutionAttr(Gf.Vec2i(640, 480))
        product.CreateCameraRel().SetTargets(['/MRP_robot/Camera'])
        self.scene.creating_products = True
        sensor = UsdRender.Product.Define(self.stage, '/Render/Products/Sensor')
        var = UsdRender.Var.Define(self.stage, '/Render/Vars/LdrColor')
        sensor.CreateOrderedVarsRel().AddTarget(var.GetPath())
        self.scene.render_paths.append(str(sensor.GetPath()))
        self.scene.creating_products = False
        UsdRender.Settings.Define(self.stage, '/Render/Settings').CreateProductsRel().AddTarget(sensor.GetPath())
        product.GetResolutionAttr().Set(Gf.Vec2i(1280, 720))
        self.stage.RemovePrim(PRODUCT)
        self.stage.RemovePrim('/Render')
        self.assertIsNone(self.scene.changed_environment)

    def test_unknown_and_geometry_even_during_creation(self):
        UsdRender.Product.Define(self.stage, PRODUCT)
        self.scene.render_paths.append(PRODUCT)
        self.scene.creating_products = True
        self.watch()
        for path, kind in [('/Render/Unknown', ''), ('/Render/Extra', 'Scope'),
                           (PRODUCT + '/Body', 'Mesh'), ('/Render/Physics', 'PhysicsScene'),
                           ('/RenderOther', 'RenderProduct')]:
            with self.subTest(path=path):
                self.stage.DefinePrim(path, kind)
                self.assertEqual(self.scene.changed_environment, path)

    def test_physics_and_unknown_property_on_product(self):
        prim = UsdRender.Product.Define(self.stage, PRODUCT).GetPrim()
        self.watch()
        for key in ('mystery', 'physics:mass', 'physxRigidBody:enabled'):
            prim.CreateAttribute(key, Sdf.ValueTypeNames.Float).Set(1.0)
            self.assertEqual(self.scene.changed_environment, PRODUCT + '.' + key)

    def test_collision_api_on_registered_product(self):
        prim = UsdRender.Product.Define(self.stage, PRODUCT).GetPrim()
        self.scene.render_paths.append(PRODUCT)
        self.watch()
        UsdPhysics.CollisionAPI.Apply(prim)
        self.assertEqual(self.scene.changed_environment, PRODUCT)

    def test_coalesced_creation_includes_nested_geometry(self):
        self.watch()
        layer = self.stage.GetRootLayer()
        with Sdf.ChangeBlock():
            Sdf.CreatePrimInLayer(layer, PRODUCT).typeName = 'RenderProduct'
            Sdf.CreatePrimInLayer(layer, PRODUCT + '/Body').typeName = 'Mesh'
        self.assertEqual(self.scene.changed_environment, '/Render')

    def test_parent_deletion_includes_existing_geometry(self):
        UsdRender.Product.Define(self.stage, PRODUCT)
        self.stage.DefinePrim(PRODUCT + '/Body', 'Cube')
        self.watch()
        self.stage.RemovePrim('/Render')
        self.assertEqual(self.scene.changed_environment, '/Render')

    def test_vehicle_and_environment(self):
        self.watch()
        self.stage.DefinePrim('/MRP_robot/Camera', 'Camera')
        self.assertIsNone(self.scene.changed_environment)
        self.stage.DefinePrim('/World', 'Xform')
        UsdRender.Product.Define(self.stage, PRODUCT)
        self.assertEqual(self.scene.changed_environment, '/World')
