"""Opt-in Kit render products. Never substitute virtual rays for missing RTX data."""
from math import isfinite
from vehicle_core.course import require, write_json, digest


def validate(spec):
    require(isinstance(spec,dict) and set(spec)<={'rgb','lidar','period_s','resolution','annotator'}
            and (spec.get('rgb') or spec.get('lidar')), 'select native rgb and/or lidar')
    require(type(spec.get('rgb',False)) is bool,'rgb must be boolean')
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
        def bind(key,path,size,kind):
            product = rep.create.render_product(path,size)
            stack.callback(product.destroy)
            self.paths.append(str(product.path))
            annotator = rep.AnnotatorRegistry.get_annotator(kind)
            annotator.attach([product.path])
            stack.callback(annotator.detach,[product.path])
            self.outputs[key]=annotator
        z = model.bottom_z+model.envelope_height
        if spec.get('rgb'):
            path = parent+'/MRP_RGB'
            camera = UsdGeom.Camera.Define(stage,path)
            camera.AddTranslateOp().Set(Gf.Vec3d(model.center_x,model.center_y,z+.04))
            # USD camera looks down -Z, with +Y up. Vehicle forward is +X.
            camera.AddOrientOp().Set(Gf.Quatf(.5,.5,-.5,-.5))
            camera.CreateClippingRangeAttr(Gf.Vec2f(.02,200.))
            bind('rgb',path,self.size,'rgb')
        if spec.get('lidar'):
            ok,sensor = omni.kit.commands.execute('IsaacSensorCreateRtxLidar',path='/MRP_Lidar',
                parent=parent,config=spec['lidar'],translation=Gf.Vec3d(model.center_x,model.center_y,z+.12),
                orientation=Gf.Quatd(1.,0.,0.,0.))
            require(ok and sensor and str(sensor.GetPath()).startswith(parent+'/'),'RTX sensor creation failed')
            bind('lidar',str(sensor.GetPath()),(1,1),spec.get('annotator','IsaacComputeRTXLidarPointCloud'))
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
            if name=='rgb':
                require(a.ndim==3 and a.shape[:2]==self.size[::-1] and a.shape[2] in (3,4)
                        and a.dtype==np.uint8,'invalid native RGB image')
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
        self.frames.append(dict(file=path.name,sha256=digest(path),read_sim_s=seconds,
                                shapes={k:list(v.shape) for k,v in arrays.items()}))


    def finish(self):
        if self.pending is not None:
            self.pending.result()
        write_json(self.folder/'frames.json',self.frames)
        require(len(self.frames)>=2 and self.frames[-1]['read_sim_s']>self.frames[0]['read_sim_s'],
                'missing native frames, verify RTX, annotators and rendering')
