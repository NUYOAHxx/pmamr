"""Opt-in Kit render products. Never substitute virtual rays for missing RTX data."""
from math import isfinite
from vehicle_core.course import require, write_json, digest


def validate(spec):
    require(isinstance(spec,dict) and set(spec)<={'rgb','depth','lidar','period_s','resolution','annotator'}
            and (spec.get('rgb') or spec.get('lidar')), 'select native rgb and/or lidar')
    for key in ('rgb','depth'):
        require(type(spec.get(key,False)) is bool, f'{key} must be boolean')
    require(not spec.get('depth') or spec.get('rgb'), 'native depth requires RGB')
    period = spec.get('period_s',.5)
    require(type(period) in (int,float) and isfinite(period) and period>=.05,'invalid sensor period')
    size = spec.get('resolution',[640,360])
    require(isinstance(size,list) and len(size)==2 and all(type(x) is int and 16<=x<=4096 for x in size),
            'invalid camera size')
    if 'lidar' in spec:
        profile = spec['lidar']
        require(isinstance(profile,str) and profile and '/' not in profile and ':' not in profile
                and '..' not in profile,'use installed local RTX profile name')
        require(spec.get('annotator','IsaacComputeRTXLidarPointCloud') in
                ('IsaacComputeRTXLidarPointCloud','IsaacCreateRTXLidarScanBuffer'),'unsupported lidar annotator')


DEPTH_ANNOTATOR = 'distance_to_image_plane'


def validate_image(name, image, size):
    import numpy as np
    shape = tuple(size[::-1])
    if name == 'rgb':
        require(image.ndim == 3 and image.shape[:2] == shape and image.shape[2] in (3,4)
                and image.dtype == np.uint8, 'invalid native RGB image')
    else:
        # Optical-axis metres. Preserve no-hit pixels (zero or positive infinity).
        require(image.shape == shape and image.dtype == np.float32 and (image >= 0).all()
                and ((image > 0) & np.isfinite(image)).any(), 'invalid native depth image')


def install_camera(stage,parent,model,size=(640,360)):
    """The live viewport and RGB recorder share a single optical frame."""
    from pxr import Gf,UsdGeom
    from vehicle_core.sensor_mount import layout
    path = parent+'/MRP_RGB'
    kit = layout(model)
    z = model.bottom_z+model.envelope_height
    camera = UsdGeom.Camera.Define(stage,path)
    eye = kit['camera'] if kit and kit['camera'] else (model.center_x,model.center_y,z+.04)
    camera.AddTranslateOp().Set(Gf.Vec3d(*eye))
    if kit and kit['camera']:
        from math import radians, tan
        aperture = 20.
        camera.CreateHorizontalApertureAttr(aperture)
        camera.CreateVerticalApertureAttr(aperture*size[1]/size[0])
        camera.CreateFocalLengthAttr(aperture/(2*tan(radians(kit['horizontal_deg'])/2)))
    # USD camera looks down -Z, with +Y up. Vehicle forward is +X.
    orientation = Gf.Quatf(.5,.5,-.5,-.5)
    if kit and kit['camera']:
        tilt = Gf.Rotation(Gf.Vec3d(0,1,0),kit['pitch_deg']).GetQuat()
        orientation = Gf.Quatf(tilt) * orientation
    camera.AddOrientOp().Set(orientation)
    camera.CreateClippingRangeAttr(Gf.Vec2f(.02,200.))
    return camera


class Recorder:
    def __init__(self,stage,parent,model,spec,folder,stack):
        validate(spec)
        import omni.kit.commands
        import omni.replicator.core as rep
        from pxr import Gf,UsdGeom
        from concurrent.futures import ThreadPoolExecutor
        self.worker = ThreadPoolExecutor(max_workers=1)
        stack.callback(self.worker.shutdown)
        self.pending = None
        self.folder = folder/'native'
        self.folder.mkdir()
        self.outputs,self.frames = {},[]
        self.period,self.next_time = spec.get('period_s',.5),0.
        self.size = tuple(spec.get('resolution',[640,360]))
        self.paths = []
        def render_product(path,size):
            product = rep.create.render_product(path,size)
            stack.callback(product.destroy)
            self.paths.append(str(product.path))
            return product
        def bind(key,product,kind):
            annotator = rep.AnnotatorRegistry.get_annotator(kind)
            annotator.attach([product.path])
            stack.callback(annotator.detach,[product.path])
            self.outputs[key]=annotator
        from vehicle_core.sensor_mount import layout
        kit = layout(model)
        z = model.bottom_z+model.envelope_height
        if kit:
            write_json(self.folder/'mount.json',kit)
        if spec.get('rgb'):
            path = parent+'/MRP_RGB'
            if not (kit and kit['camera'] and stage.GetPrimAtPath(path)):
                install_camera(stage,parent,model,self.size)
            camera = render_product(path,self.size)
            bind('rgb',camera,'rgb')
            if spec.get('depth'):
                bind('depth',camera,DEPTH_ANNOTATOR)
        if spec.get('lidar'):
            origin = kit['lidar'] if kit and kit['lidar'] else (model.center_x,model.center_y,z+.12)
            ok,sensor = omni.kit.commands.execute('IsaacSensorCreateRtxLidar',path='/MRP_Lidar',
                parent=parent,config=spec['lidar'],translation=Gf.Vec3d(*origin),
                orientation=Gf.Quatd(1.,0.,0.,0.))
            require(ok and sensor and str(sensor.GetPath()).startswith(parent+'/'),'RTX sensor creation failed')
            bind('lidar',render_product(str(sensor.GetPath()),(1,1)),spec.get('annotator','IsaacComputeRTXLidarPointCloud'))
        write_json(self.folder/'spec.json',spec)

    def capture(self,seconds):
        if seconds < self.next_time:
            return
        if self.pending is not None:
            if not self.pending.done():
                return
            self.pending.result()
        import numpy as np
        arrays = {}
        for name,anno in self.outputs.items():
            raw = anno.get_data()
            value = raw.get('data') if isinstance(raw,dict) else raw
            if value is None or not np.asarray(value).size:
                return
            a = np.asarray(value)
            if name in ('rgb','depth'):
                if name == 'depth' and a.shape == self.size[::-1] + (1,):
                    a = a[...,0]
                validate_image(name,a,self.size)
            else:
                require(a.ndim==2 and a.shape[1]==3 and np.isfinite(a).all(),'expected finite RTX XYZ points')
                a = a.astype(np.float32,copy=False)
            arrays[name] = a.copy()
        self.next_time = seconds+self.period
        self.pending = self.worker.submit(self._save,seconds,arrays)

    def _save(self,seconds,arrays):
        import numpy as np
        if 'rgb' in arrays:
            from vehicle_core.monitor import publish_preview
            publish_preview(self.folder,round(seconds*1e9),arrays['rgb'])
        path = self.folder/f'{len(self.frames):06d}.npz'
        np.savez(path,**arrays)
        frame = dict(file=path.name,sha256=digest(path),read_sim_s=seconds,
                     shapes={k:list(v.shape) for k,v in arrays.items()})
        if 'depth' in arrays:
            frame.update(depth_source=DEPTH_ANNOTATOR, depth_unit='m')
        self.frames.append(frame)


    def finish(self):
        if self.pending is not None:
            self.pending.result()
        write_json(self.folder/'frames.json',self.frames)
        require(len(self.frames)>=2 and self.frames[-1]['read_sim_s']>self.frames[0]['read_sim_s'],
                'missing native frames, verify RTX, annotators and rendering')
