"""Kit main-thread RGB render products, leased by read-only preview requests."""
from contextlib import ExitStack
import logging
from time import monotonic
from uuid import uuid4


class NativeViews:
    def __init__(self):
        self.stage = None
        self.paths = {}
        self.live = {}

    def expire(self, stage=None):
        if self.stage != stage:
            self.paths.clear()
            self.stage = stage
        for key, (stack, _, at) in list(self.live.items()):
            if key not in self.paths or monotonic() - at > 4:
                del self.live[key]
                try:
                    stack.close()
                except Exception:
                    logging.exception('Camera cleanup failed')

    def catalog(self, stage, preferred):
        self.expire(stage)
        previous = {path: key for key, path in self.paths.items()}
        cameras = {}
        def add(prim):
            if prim and prim.GetTypeName() == 'Camera':
                path = str(prim.GetPath())
                cameras[previous.get(path) or uuid4().hex] = path
        for path in preferred[:32]:
            add(stage.GetPrimAtPath(path))
        # Never walk a large factory on the Kit update thread when on-board views exist.
        if not cameras:
            for prim in stage.Traverse():
                add(prim)
                if len(cameras) >= 32:
                    break
        self.paths = cameras
        self.expire(stage)
        return [{'id': key, 'path': path[-320:]} for key, path in cameras.items()]

    def frame(self, stage, key, folder):
        import numpy as np
        self.expire(stage)
        path = self.paths.get(key)
        prim = stage.GetPrimAtPath(path) if path else None
        if not prim or prim.GetTypeName() != 'Camera':
            raise ValueError('相机已变化，请刷新相机列表')
        if key not in self.live:
            if len(self.live) >= 4:
                raise ValueError('已有四路相机，请关闭其他画面并等待 4 秒')
            import omni.replicator.core as rep
            with ExitStack() as stack:
                product = rep.create.render_product(path, (640, 360), force_new=True)
                stack.callback(product.destroy)
                rgb = rep.AnnotatorRegistry.get_annotator('rgb')
                rgb.attach([product.path])
                stack.callback(rgb.detach, [product.path])
                self.live[key] = stack.pop_all(), rgb, monotonic()
            return {'ready': False}
        stack, rgb, _ = self.live[key]
        self.live[key] = stack, rgb, monotonic()
        data = rgb.get_data()
        if isinstance(data, dict):
            data = data.get('data')
        if data is None or not np.asarray(data).size:
            return {'ready': False}
        pixels = np.asarray(data)
        if pixels.dtype != np.uint8 or pixels.shape not in ((360, 640, 3), (360, 640, 4)):
            raise ValueError('原生相机像素格式不兼容')
        with (folder / 'rgb').open('xb') as stream:
            stream.write(pixels[:, :, :3].tobytes())
        return {'ready': True}
