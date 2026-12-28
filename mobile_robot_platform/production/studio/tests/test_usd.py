import io
import json
import struct
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import httpx
import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdUtils

from studio.projects import FAB
from studio.server import create_app
from studio.usd_stage import convert, triangles
from vehicle_core.course import digest


def unpack(data):
    size = struct.unpack("<I", data[-4:])[0]
    return json.loads(data[-4 - size : -4])


class UsdScenes(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory(dir="/tmp")
        self.addCleanup(directory.cleanup)
        self.base = Path(directory.name)
        self.file = self.base / "cell.usdc"
        layer = Usd.Stage.CreateNew(str(self.file))
        asset = UsdGeom.Xform.Define(layer, "/Asset")
        layer.SetDefaultPrim(asset.GetPrim())
        mesh = UsdGeom.Mesh.Define(layer, "/Asset/Panel")
        mesh.CreatePointsAttr([(0, 0, 0), (1, 0, 0), (1, 1, 0), (0.5, 0.5, 0), (0, 1, 0)])
        mesh.CreateFaceVertexCountsAttr([5])
        mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3, 4])
        layer.GetRootLayer().Save()

    def test_composed_references_native_instances_payload_and_anchors(self):
        path = self.base / "factory.usda"
        stage = Usd.Stage.CreateNew(str(path))
        UsdGeom.SetStageMetersPerUnit(stage, 0.01)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
        for i in range(3):
            cell = UsdGeom.Xform.Define(stage, f"/Cell{i}")
            cell.AddTranslateOp().Set(Gf.Vec3d(20 * i, 0, 30))
            prim = cell.GetPrim()
            if i == 2:
                prim.GetPayloads().AddPayload("cell.usdc")
            else:
                prim.GetReferences().AddReference("cell.usdc")
                prim.SetInstanceable(True)
        UsdGeom.Sphere.Define(stage, "/Hidden").MakeInvisible()
        stage.GetRootLayer().Save()
        before = (digest(path), digest(self.file))
        stream = io.BytesIO()
        convert(path, stream, ["/Cell1"])
        data = stream.getvalue()
        info = unpack(data)
        self.assertEqual(info["issues"], 0, info["warnings"])
        self.assertEqual(info["count"], 3)
        self.assertEqual(info["hidden"], 1)
        self.assertEqual(info["layers"], 2)
        self.assertEqual(info["anchors"]["/Cell1"], [0.2, -0.3])
        self.assertEqual(info["up"], "Y")
        one, two, three = info["objects"]
        self.assertEqual(one["geometry"], two["geometry"])
        self.assertEqual(three["path"], "/Cell2/Panel")
        self.assertEqual(info["geometries"][one["geometry"]]["indices"][1], 9)
        offset, _ = two["matrices"]
        self.assertEqual(struct.unpack_from("<16f", data, offset)[12:15], (20.0, 0.0, 30.0))
        self.assertEqual(before, (digest(path), digest(self.file)))

    def test_region_units_rotation_and_boundary(self):
        path = self.base / 'region.usda'
        stage = Usd.Stage.CreateNew(str(path))
        UsdGeom.SetStageMetersPerUnit(stage, 0.01)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
        for i, z in enumerate((-1400, 1400)):
            obj = UsdGeom.Cube.Define(stage, f'/Cube{i}')
            obj.AddTranslateOp().Set((0, 0, z))
            obj.AddRotateYOp().Set(90)
            obj.AddScaleOp().Set((200, 10, 10))
        stage.GetRootLayer().Save()
        info = convert(path, io.BytesIO(), detail='local', region=[0, 10, 5])
        self.assertEqual([o['path'] for o in info['objects']], ['/Cube0'])
        with self.assertRaisesRegex(ValueError, '分区没有'):
            convert(path, io.BytesIO(), detail='local', region=[0, 0, 5])

    def test_region_payloads_and_lod(self):
        path = self.base / 'region.usda'
        stage = Usd.Stage.CreateNew(str(path))
        UsdGeom.SetStageMetersPerUnit(stage, 1)
        for i in range(3):
            obj = UsdGeom.Xform.Define(stage, f'/Cell{i}')
            obj.AddTranslateOp().Set((i * 100, 0, 0))
            obj.GetPrim().GetPayloads().AddPayload(str(self.file))
            if i != 1:
                obj.GetPrim().CreateAttribute('extentsHint', UsdGeom.Mesh.Get(stage, '/Cell0/Panel').GetPointsAttr().GetTypeName()).Set([(0, 0, 0), (1, 1, 1)])
        stage.GetRootLayer().Save()
        for mode in ('local', 'standard'):
            with patch('studio.usd_stage.triangles', wraps=triangles) as calls:
                result = convert(path, io.BytesIO(), detail=mode, region=[100, 0, 5])
            self.assertEqual(calls.call_count, int(mode == 'local'))
            self.assertEqual(result['prims'], 2)
            self.assertEqual(result['objects'][0]['path'], '/Cell1/Panel')
            self.assertEqual(result['overview'], mode == 'standard')

    def test_region_large_mesh_remaps_indices(self):
        stage = Usd.Stage.Open(str(self.file))
        UsdGeom.SetStageMetersPerUnit(stage, 1)
        mesh = UsdGeom.Mesh.Get(stage, '/Asset/Panel')
        mesh.GetPointsAttr().Set([(100, 0, 0), (100, 1, 0), (101, 0, 0), (-5, 0, 0), (5, 0, 0), (0, 1, 0)])
        mesh.GetFaceVertexCountsAttr().Set([3] * 5001)
        mesh.GetFaceVertexIndicesAttr().Set([0, 1, 2] * 5000 + [3, 4, 5])
        stage.GetRootLayer().Save()
        stream = io.BytesIO()
        result = convert(self.file, stream, detail='local', region=[0, 0, 5], machines=['/Asset'])
        shape = result['geometries'][0]
        self.assertNotIn('bounds', shape)
        self.assertEqual(shape['points'][1], 9)
        self.assertEqual(shape['indices'][1], 3)
        self.assertEqual(np.frombuffer(stream.getvalue(), '<u2', 3, shape['indices'][0]).tolist(), [0, 1, 2])

    def test_point_instances_mask_and_transform(self):
        path = self.base / "rack.usd"
        stage = Usd.Stage.CreateNew(str(path))
        inst = UsdGeom.PointInstancer.Define(stage, "/Rack")
        UsdGeom.SetStageMetersPerUnit(stage, 1)
        inst.AddTranslateOp().Set((10, 0, 0))
        cube = UsdGeom.Cube.Define(stage, "/Rack/Proto")
        cube.AddTranslateOp().Set((0, 1, 0))
        inst.CreatePrototypesRel().SetTargets(["/Rack/Proto"])
        inst.CreateProtoIndicesAttr([0, 0, 0])
        inst.CreatePositionsAttr([(1, 0, 0), (2, 0, 0), (3, 0, 0)])
        inst.CreateInvisibleIdsAttr([1])
        stage.GetRootLayer().Save()
        stream = io.BytesIO()
        info = convert(path, stream)
        self.assertEqual(info["issues"], 0, info["warnings"])
        self.assertEqual(info["count"], 2)
        offset, n = info["objects"][0]["matrices"]
        values = np.frombuffer(stream.getvalue(), dtype="<f4", count=n, offset=offset).reshape(-1, 16)
        self.assertEqual(values[:, 12:15].tolist(), [[11, 1, 0], [13, 1, 0]])

        self.assertEqual(convert(path, io.BytesIO(), detail='local', region=[8, 0, 5])['count'], 1)

    def test_nested_point_instances_in_sublayer(self):
        layer = self.base / "factory.usdc"
        stage = Usd.Stage.CreateNew(str(layer))
        for name, proto, positions in [
            ("/Rows", "/Rows/Rack", [(1, 0, 0), (2, 0, 0)]),
            ("/Rows/Rack/Slots", "/Rows/Rack/Slots/Shelf", [(0, 1, 0), (0, 2, 0)]),
        ]:
            inst = UsdGeom.PointInstancer.Define(stage, name)
            inst.CreatePrototypesRel().SetTargets([proto])
            inst.CreateProtoIndicesAttr([0, 0])
            inst.CreatePositionsAttr(positions)
        UsdGeom.Xform.Define(stage, "/Rows/Rack").AddTranslateOp().Set((0, 0, 5))
        UsdGeom.Cube.Define(stage, "/Rows/Rack/Slots/Shelf")
        stage.GetRootLayer().Save()
        root = self.base / "main.usda"
        root.write_text("#usda 1.0\n( subLayers = [@factory.usdc@] )\n")
        stream = io.BytesIO()
        info = convert(root, stream)
        self.assertEqual(info["issues"], 0)
        self.assertEqual(info["count"], 4)
        offset, n = info["objects"][0]["matrices"]
        values = np.frombuffer(stream.getvalue(), dtype="<f4", count=n, offset=offset).reshape(-1, 16)
        self.assertEqual(sorted(values[:, 12:15].tolist()), [[1, 1, 5], [1, 2, 5], [2, 1, 5], [2, 2, 5]])

    def test_package_and_missing_reference_are_not_silent(self):
        package = self.base / "cell.usdz"
        self.assertTrue(UsdUtils.CreateNewUsdzPackage(str(self.file), str(package)))
        self.assertEqual(convert(package, io.BytesIO())["count"], 1)
        root = self.base / "broken.usda"
        root.write_text('#usda 1.0\ndef Cube "A" {}\ndef Xform "B" ( references = @missing.usdc@ ) {}\n')
        info = convert(root, io.BytesIO())
        self.assertGreater(info["issues"], 0)

    def test_overview_uses_authored_extents_without_mesh_buffers(self):
        stage = Usd.Stage.Open(str(self.file))
        mesh = UsdGeom.Mesh.Get(stage, "/Asset/Panel")
        mesh.CreateExtentAttr([(1,2,3), (3,6,9)])
        mesh.AddTranslateOp().Set((5,0,0))
        UsdGeom.Cube.Define(stage, "/Extra")
        stage.GetRootLayer().Save()
        buf = io.BytesIO()
        with patch("studio.usd_stage.OVERVIEW_BYTES", 1), patch("studio.usd_stage.triangles") as triangulate:
            result = convert(self.file,buf,["/Asset"],detail="auto")
        triangulate.assert_not_called()
        self.assertTrue(result["overview"])
        self.assertEqual(result["anchors"],{})
        self.assertEqual(result["count"],2)
        self.assertEqual(result["geometries"],[dict(kind="Cube",size=1)])
        matrix=np.frombuffer(buf.getvalue(),dtype="<f4",count=16).reshape(4,4)
        np.testing.assert_allclose(np.diag(matrix),[2,4,6,1])
        np.testing.assert_allclose(matrix[3,:3],[7,4,6])
        with patch("studio.usd_stage.OVERVIEW_LIMIT",1):
            limited=convert(self.file,io.BytesIO(),detail="overview")
        self.assertEqual(limited["count"],1)
        self.assertGreater(limited["issues"],0)

    def test_missing_extents_are_not_silently_presented_as_exact(self):
        with self.assertRaisesRegex(ValueError,"预计算边界"):
            convert(self.file,io.BytesIO(),detail="overview")
        full=convert(self.file,io.BytesIO(),detail="full")
        self.assertEqual(full["geometries"][0]["kind"],"Mesh")
        stage=Usd.Stage.Open(str(self.file))
        UsdGeom.Cube.Define(stage,"/Other")
        stage.GetRootLayer().Save()
        overview=convert(self.file,io.BytesIO(),detail="overview")
        self.assertEqual(overview["issues"],1)
        self.assertEqual(overview["count"],1)

    def test_overview_never_opens_deferred_payload(self):
        root=self.base/"payload.usda"
        stage=Usd.Stage.CreateNew(str(root))
        cell=UsdGeom.Xform.Define(stage,"/Unit").GetPrim()
        cell.GetPayloads().AddPayload("cell.usdc")
        UsdGeom.ModelAPI.Apply(cell).SetExtentsHint([(0,0,0),(1,1,1)])
        stage.GetRootLayer().Save()
        info=convert(root,io.BytesIO(),detail="auto")
        self.assertTrue(info["overview"])
        self.assertEqual(info["objects"][0]["path"],"/Unit")
        self.assertEqual(info["layers"],1)  # Root layer only, excluding the session layer.

    def test_compact_mesh_encoding_and_sizes_are_reported(self):
        stage = Usd.Stage.Open(str(self.file))
        mesh = UsdGeom.Mesh.Get(stage, "/Asset/Panel")
        mesh.CreateExtentAttr([(0, 0, 0), (1, 1, 1)])
        stage.GetRootLayer().Save()
        stream = io.BytesIO()
        info = convert(self.file, stream, detail="full")
        data = stream.getvalue()
        shape = info["geometries"][0]
        self.assertTrue(shape["index16"])
        [offset, count] = shape["indices"]
        indices = np.frombuffer(data, dtype="<u2", count=count, offset=offset)
        self.assertEqual(len(indices), 9)
        self.assertLess(indices.max(), 5)
        cx, cy, cz, sx, sy, sz = shape["bounds"]
        [offset, count] = shape["points"]
        q = np.frombuffer(data, dtype="<i2", count=count, offset=offset).reshape(-1, 3)
        points = q / 32767 * np.array([sx, sy, sz]) + np.array([cx, cy, cz])
        np.testing.assert_allclose(
            points, [(0, 0, 0), (1, 0, 0), (1, 1, 0), (0.5, 0.5, 0), (0, 1, 0)], atol=1e-4
        )
        self.assertGreater(info["bytes"], 0)
        with patch("studio.usd_stage.OVERVIEW_BYTES", 1):
            overview = convert(self.file, io.BytesIO(), detail="auto")
        self.assertTrue(overview["overview"])
        self.assertEqual(overview["bytes"], info["bytes"])

    def test_aligned_slices_and_restart_index(self):
        stage = Usd.Stage.Open(str(self.file))
        for name, last in (("Panel", 3), ("Small", 65534), ("Wide", 65535)):
            mesh = UsdGeom.Mesh.Define(stage, "/Asset/" + name)
            mesh.CreatePointsAttr([(0,0,0), (1,0,0)] + [(0,1,0)] * (last - 1))
            mesh.CreateFaceVertexCountsAttr([3])
            mesh.CreateFaceVertexIndicesAttr([0,1,last])
        stage.GetRootLayer().Save()
        stream = io.BytesIO()
        info = convert(self.file, stream)
        self.assertEqual(info['format'], 2)
        for obj in info['objects']:
            shape = info['geometries'][obj['geometry']]
            for offset, _ in (shape['points'], shape['indices'], obj['matrices']):
                self.assertEqual(offset % 4, 0)
            self.assertEqual(shape['index16'], not obj['path'].endswith('/Wide'))
            if not shape['index16']:
                self.assertEqual(struct.unpack_from('<3I', stream.getvalue(), shape['indices'][0]), (0,1,65535))

    def test_scaled_instances_share_only_compatible_precision(self):
        path = self.base / 'scales.usda'
        stage = Usd.Stage.CreateNew(str(path))
        UsdGeom.SetStageMetersPerUnit(stage, 1)
        for i, scale in enumerate((1, 500, 1)):
            cell = UsdGeom.Xform.Define(stage, f'/Cell{i}')
            cell.AddScaleOp().Set((scale, 1, 1))
            cell.GetPrim().GetReferences().AddReference('cell.usdc')
            cell.GetPrim().SetInstanceable(True)
        stage.GetRootLayer().Save()
        info = convert(path, io.BytesIO())
        self.assertEqual(['bounds' in info['geometries'][o['geometry']] for o in info['objects']],
                         [True, False, True])

    def test_machine_pick_preserves_original_mesh_even_for_shared_prototypes(self):
        path = self.base / 'machines.usda'
        stage = Usd.Stage.CreateNew(str(path))
        for name in ('Decor', 'Station', 'Station2'):
            cell = UsdGeom.Xform.Define(stage, '/' + name)
            cell.GetPrim().GetReferences().AddReference('cell.usdc')
            cell.GetPrim().SetInstanceable(True)
        stage.GetRootLayer().Save()
        info = convert(path, io.BytesIO(), machines=['/Station'])
        compact = {o['path']: 'bounds' in info['geometries'][o['geometry']] for o in info['objects']}
        self.assertEqual(compact, {'/Decor/Panel': True, '/Station/Panel': False, '/Station2/Panel': True})

    def test_holes_and_quad_triangulation(self):
        stage = Usd.Stage.Open(str(self.file))
        mesh = UsdGeom.Mesh.Get(stage, "/Asset/Panel")
        mesh.GetFaceVertexCountsAttr().Set([4, 3])
        mesh.GetFaceVertexIndicesAttr().Set([0, 1, 2, 4, 0, 1, 3])
        mesh.CreateHoleIndicesAttr([1])
        stage.GetRootLayer().Save()
        info = convert(self.file, io.BytesIO())
        self.assertEqual(info["geometries"][0]["indices"][1], 6)


class UsdApi(unittest.IsolatedAsyncioTestCase):
    async def test_only_approved_sources_and_native_selection(self):
        with tempfile.TemporaryDirectory(dir="/tmp") as folder:
            home = Path(folder)
            root = FAB.parent / "FAB.usda"
            app = create_app(home, home / "runs", [FAB], usd_files=[root])
            async with httpx.AsyncClient(
                transport=httpx.ASGITransport(app=app),
                base_url="http://localhost",
                headers={"X-MRP-Studio": "1"},
            ) as client:
                file = (await client.get("/api/usd")).json()[0]
                self.assertEqual((await client.get("/api/usd/other.usdc")).status_code, 422)
                with patch("studio.usd_library.pick_file", return_value=root) as picker:
                    self.assertEqual(
                        (
                            await client.post(
                                "/api/usd/pick", headers={"origin": "http://untrusted.example"}
                            )
                        ).status_code,
                        403,
                    )
                    picker.assert_not_called()
                    self.assertEqual((await client.post("/api/usd/pick")).json(), file)
                result = (await client.get("/api/usd/" + file["key"])).raise_for_status()
                self.assertEqual(unpack(result.content)["count"], 26)
                source = (await client.get("/api/start")).json()["templates"][0]["draft"]["source"]
                info = unpack((await client.get("/api/usd/" + source)).raise_for_status().content)
                self.assertEqual(info["anchors"]["/FAB/A"], [0.5, 0.5])
                url = '/api/usd/' + source + '?detail=local'
                for query in ('', '&x=nan&y=0&width=5', '&x=0&y=1&width=3'):
                    self.assertEqual((await client.get(url + query)).status_code, 422)
                local = unpack((await client.get(url + '&x=0&y=0&width=5')).raise_for_status().content)
                self.assertEqual(local['region'], [0, 0, 5])
                self.assertLess(local['count'], info['count'])
