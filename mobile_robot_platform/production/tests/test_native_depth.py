from contextlib import ExitStack
from pathlib import Path
import tempfile
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

from evaluation.verify import check_native_sensors
from isaac_runtime.sensors import Recorder, validate, validate_image
from vehicle_core.course import digest, load_case, read_json, write_json
from vehicle_core.mechanics import selection


class NativeDepth(unittest.TestCase):
    def case(self, resolution=(32,18), depth=True):
        path = Path(__file__).resolve().parents[1] / 'scenes/FAB/course.json'
        settings = read_json(path)
        settings['vehicle'] = selection('differential',[840,510,612],1.2,
            dict(front_camera=True, record_rgb=True, record_depth=depth))
        settings['native_sensors'] = dict(resolution=list(resolution), period_s=.2)
        return load_case(path, settings)

    def test_activation(self):
        self.assertEqual(self.case().settings['native_sensors'],
                         dict(rgb=True,depth=True,resolution=[32,18],period_s=.2))
        self.assertNotIn('depth', self.case(depth=False).settings['native_sensors'])
        with self.assertRaisesRegex(ValueError, '16:9'):
            self.case((32,32))
        for spec in (dict(depth=True), dict(rgb=True,depth=1), dict(depth=True,lidar='profile')):
            with self.subTest(spec=spec), self.assertRaises(ValueError):
                validate(spec)

    def test_invalid_depth(self):
        for image in (np.ones((18,32),np.uint8), np.ones((32,18),np.float32),
                      np.zeros((18,32),np.float32), np.full((18,32),np.inf,np.float32),
                      np.full((18,32),-1.,np.float32), np.full((18,32),np.nan,np.float32)):
            with self.assertRaises(ValueError):
                validate_image('depth', image, (32,18))

    def test_shared_camera_capture_and_verification(self):
        case = self.case()
        spec = case.settings['native_sensors']
        omni = MagicMock()
        rep = omni.replicator.core
        modules = {'omni':omni,'omni.kit':omni.kit,'omni.kit.commands':omni.kit.commands,
                   'omni.replicator':omni.replicator,'omni.replicator.core':rep,'pxr':MagicMock()}
        rgb, depth = MagicMock(), MagicMock()
        rep.AnnotatorRegistry.get_annotator.side_effect = {'rgb':rgb,'distance_to_image_plane':depth}.__getitem__
        rgb.get_data.return_value = np.ones((18,32,4),np.uint8)
        metres = np.full((18,32,1),2.5,np.float32)
        metres[0,0] = np.inf
        with tempfile.TemporaryDirectory() as directory, ExitStack() as stack:
            root = Path(directory)
            with patch.dict('sys.modules',modules):
                recorder = Recorder(MagicMock(),'/Robot',case.model,spec,root,stack)
            rep.create.render_product.assert_called_once_with('/Robot/MRP_RGB',(32,18))
            self.assertEqual(rgb.attach.call_args,depth.attach.call_args)
            depth.get_data.return_value = None
            recorder.capture(0.)
            self.assertIsNone(recorder.pending)
            depth.get_data.return_value = {'data':metres}
            for stamp in (.1,.4):
                recorder.capture(stamp)
                recorder.pending.result()
            recorder.finish()
            check_native_sensors(root,case.settings,case.model)
            path = root/'native/000000.npz'
            with np.load(path) as data:
                np.testing.assert_array_equal(data['depth'],metres[...,0])
            with self.assertRaisesRegex(ValueError,'frozen vehicle'):
                check_native_sensors(root,{},case.model)
            recorder.frames[0]['depth_unit'] = 'mm'
            write_json(root/'native/frames.json',recorder.frames)
            with self.assertRaisesRegex(ValueError,'unit'):
                check_native_sensors(root,case.settings,case.model)
            recorder.frames[0]['depth_unit'] = 'm'
            np.savez(path,rgb=rgb.get_data.return_value)
            recorder.frames[0]['sha256'] = digest(path)
            write_json(root/'native/frames.json',recorder.frames)
            with self.assertRaisesRegex(ValueError,'channels'):
                check_native_sensors(root,case.settings,case.model)
