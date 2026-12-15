"""MRP entry point for the USD already open in the Full Kit application."""
import os
from pathlib import Path
import sys
import threading
from contextlib import ExitStack
from math import radians

import carb
import omni.ext
import omni.kit.app
import omni.physx
import omni.timeline
import omni.ui as ui
import omni.usd
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.core.utils.stage import is_stage_loading
from isaacsim.core.version import get_version
from pxr import Sdf, Usd, Gf, UsdGeom


class KitHost:
    def __init__(self,view=None):
        self.view = view
        self.camera = None

    def check_stage(self, usd):
        self.owner = threading.get_ident()
        self.version = '.'.join(map(str, get_version()[2:5]))
        if self.version != '5.1.0':
            raise ValueError(f'Expected Isaac Sim 5.1.0, got {self.version}')
        self.timeline = omni.timeline.get_timeline_interface()
        self.context = omni.usd.get_context()
        previous = getattr(self, 'stage', None)
        self.stage = self.context.get_stage()
        if self.stage is None or is_stage_loading() or (previous is None and not self.timeline.is_stopped()):
            raise ValueError('Open the complete USD, wait for loading, and stop the timeline first')
        if previous is not None and (self.stage != previous or not self.playing()):
            raise ValueError('Batch requires the original running stage')
        root = self.stage.GetRootLayer()
        if usd is not None and (not root.realPath or Path(root.realPath).resolve(strict=True) != usd):
            raise ValueError(f'Open USD differs from prepared scene: {root.identifier} vs {usd}')
        dirty = sorted(layer.realPath for layer in self.stage.GetUsedLayers() if layer.realPath and layer.dirty)
        if dirty:
            raise ValueError('Unsaved layers: '+', '.join(dirty)+'. Revert unintended changes or save, then Revalidate + Attach.')
        self.session = self.stage.GetSessionLayer()

    def attach(self, stack):
        self.layer = Sdf.Layer.CreateAnonymous('mrp-course.usda')
        self.session.subLayerPaths.insert(0, self.layer.identifier)
        stack.callback(self.detach)

    def set_view(self,phase=None):
        if not self.camera:
            return
        viewport,old,paths = self.camera
        index = self.view()
        if index==3:
            if phase and str(viewport.camera_path) not in paths:
                return  # User selected another camera in Kit.
            index = int(phase in ('fine','insert','settle','exit','turn','depart','done'))
        elif phase:
            return
        target = paths[index] if index<len(paths) else old
        if str(viewport.camera_path)!=str(target):
            viewport.camera_path = target

    def install_views(self,scene):
        if not self.view:
            return
        try:
            from omni.kit.viewport.utility import get_active_viewport
            from vehicle_core.workbench import camera_views
            viewport = get_active_viewport()
            if viewport is None:
                return
            paths = []
            for key,eye,target,up in camera_views(scene.model):
                path = scene.robot_path+'/MRP_'+key
                camera = UsdGeom.Camera.Define(self.stage,path)
                camera.CreateFocalLengthAttr(18.)
                camera.CreateClippingRangeAttr(Gf.Vec2f(.02,1000.))
                matrix = Gf.Matrix4d(1.).SetLookAt(Gf.Vec3d(*eye),Gf.Vec3d(*target),Gf.Vec3d(*up))
                camera.AddTransformOp().Set(matrix.GetInverse())
                paths.append(path)
            self.camera = viewport,viewport.camera_path,paths
            self.set_view()
        except Exception as exc:
            carb.log_warn('MRP viewport unavailable: '+str(exc))

    def detach(self):
        if self.camera:
            viewport,old,paths = self.camera
            try:
                if str(viewport.camera_path) in paths:
                    viewport.camera_path = old
            except Exception as exc:
                carb.log_warn('MRP viewport restore: '+str(exc))
            self.camera = None
        if self.layer.identifier in self.session.subLayerPaths:
            self.session.subLayerPaths.remove(self.layer.identifier)

    def edit(self):
        return Usd.EditContext(self.stage, Usd.EditTarget(self.layer))

    def create_scene(self, first, others):
        from isaac_runtime.scene import Scene
        scene = Scene(None, first, others, existing_stage=self.stage)
        self.install_views(scene)
        return scene

    def subscribe(self, stack, callback):
        subscription = omni.physx.get_physx_interface().subscribe_physics_step_events(callback)
        stack.callback(subscription.unsubscribe)

    def check_active(self):
        if threading.get_ident() != self.owner:
            raise RuntimeError('Use synchronous PhysX callbacks on the Kit main thread')
        if self.context.get_stage() != self.stage or self.layer.identifier not in self.session.subLayerPaths:
            raise RuntimeError('Stage changed or trial layer removed')

    def playing(self):
        return self.timeline.is_playing()

    def sim_seconds(self):
        return SimulationManager.get_simulation_time()


class Extension(omni.ext.IExt):
    def on_startup(self, ext_id):
        # Resolve the shared production modules relative to this extension, not Kit's cwd.
        root = Path(__file__).resolve().parents[3]
        self._path = str(root) if str(root) not in sys.path else None
        if self._path:
            sys.path.insert(0, self._path)
        from concurrent.futures import ThreadPoolExecutor
        self._tasks = ThreadPoolExecutor(max_workers=1,thread_name_prefix='mrp-screen')
        self._preparing = None
        self._run = self._request_root = self._requested = None
        self._preview = None
        self._window = ui.Window('MRP Full Kit', width=440, height=670,
                                 dockPreference=ui.DockPreference.RIGHT_TOP)
        self._monitor = ui.Window('MRP Monitor',width=330,height=565,
                                  dockPreference=ui.DockPreference.LEFT_TOP)
        self._dock_tries = 30
        self._progress_at = 0.
        self._rtf_sample = None
        with self._monitor.frame, ui.ScrollingFrame():
            with ui.VStack(spacing=5):
                with ui.HStack():
                    ui.Button('Pause after target',clicked_fn=lambda:self._pause(True))
                    ui.Button('Resume',clicked_fn=lambda:self._pause(False))
                ui.Label('Viewport camera')
                self._view = ui.ComboBox(3,'Follow','Top','Original','Auto')
                ui.Button('Apply view',clicked_fn=self._apply_view)
                self._progress = ui.Label('Idle',word_wrap=True,height=100)
                self._queue = ui.Label('',word_wrap=True,height=180)
                self._status = ui.Label('Stop the timeline before Attach.',word_wrap=True,height=150)
        with self._window.frame, ui.ScrollingFrame():
            with ui.VStack(spacing=5):
                ui.Label('Vehicle preview | timeline stopped | stage coordinates')
                self._models = ('differential', 'mecanum', 'orthogonal_omni', 'dual_steer')
                self._model = ui.ComboBox(0, *self._models)
                self._size = self._numbers('Length / width / height (mm)', (810,510,650))
                self._cargo = self._numbers('Load L / W / H (mm, all 0 = empty)', (0,0,0))
                self._offset = self._numbers('Load offset X / Y (mm)', (0,0))
                self._position = self._numbers('World X / Y / floor Z (m)', (0,0,0))
                self._yaw = self._numbers('Yaw (degrees)', (0,))[0]
                with ui.HStack():
                    ui.Label('Scale wheel mounts and offsets')
                    self._linked = ui.CheckBox().model
                    self._linked.set_value(True)
                with ui.HStack():
                    ui.Button('Preview / update', clicked_fn=self._show_preview)
                    ui.Button('Remove preview', clicked_fn=self._clear_preview)
                ui.Label('Comparison JSON path and new batch directory below')
                self._config = ui.StringField().model
                self._history = ui.IntField().model
                self._history.set_value(1)
                with ui.HStack():
                    ui.Button('Browse JSON',clicked_fn=lambda:self._browse(self._config))
                    ui.Button('Load project',clicked_fn=lambda:self._manage('load'))
                    ui.Button('Recent #',clicked_fn=lambda:self._manage('recent'))
                with ui.CollapsableFrame('Scan ranges · min / max / step (mm)',collapsed=True):
                    with ui.VStack():
                        self._axes = {k:self._numbers(k,vals) for k,vals in (
                            ('length_mm',(810,950,35)),('width_mm',(510,670,40)),('height_mm',(650,650,1)))}
                        self._include = {}
                        for name in self._models:
                            with ui.HStack():
                                self._include[name] = ui.CheckBox().model
                                ui.Label(name)
                        ui.Button('Save scan ranges',clicked_fn=lambda:self._manage('ranges'))
                ui.Label('New JSON path for copy / height project')
                self._copy = ui.StringField().model
                ui.Button('New from course + preview size',clicked_fn=lambda:self._manage('create'))
                with ui.HStack():
                    for label,action in [('Save copy','copy'),('Map editor','editor'),('Capture 3D','height')]:
                        ui.Button(label,clicked_fn=lambda a=action:self._manage(a))
                ui.Label('Repeats / algorithm override (Keep preserves project)')
                self._algorithms = ['Keep','Default']+[p+'/'+c for p in ('navfn','smac') for c in ('dwb','mppi','rpp')]
                with ui.HStack():
                    self._repeats = ui.IntField().model
                    self._repeats.set_value(1)
                    self._algo = ui.ComboBox(0,*self._algorithms)
                    ui.Button('Save settings',clicked_fn=lambda:self._manage('settings'))
                with ui.HStack():
                    ui.Button('Append preview size', clicked_fn=self._append)
                    ui.Button('Add map target', clicked_fn=self._add_target)
                with ui.HStack():
                    ui.Button('Screen map', clicked_fn=self._screen)
                    ui.Button('Prepare batch', clicked_fn=self._prepare)
                with ui.HStack():
                    ui.Button('Load finer scan',clicked_fn=self._refine)
                    ui.Button('Use finalists from screen',clicked_fn=self._finalists)
                ui.Label('Target ID and map X / Y (m) / yaw (degrees)')
                with ui.HStack():
                    self._target = ui.StringField().model
                    self._goal = [ui.FloatField().model for _ in range(3)]
                with ui.HStack():
                    for action in ('read','update','earlier','later','remove'):
                        ui.Button(action.title(),clicked_fn=lambda a=action:self._manage(a))
                ui.Label('RUN, fleet or batch root directory')
                self._folder = ui.StringField().model
                self._folder.set_value(os.environ.get('MRP_RUN', ''))
                with ui.HStack():
                    ui.Button('Browse RUN',clicked_fn=lambda:self._browse(self._folder,True))
                    ui.Button('Diagnose',clicked_fn=lambda:self._manage('diagnose'))
                    ui.Button('Report',clicked_fn=lambda:self._manage('report'))
                ui.Button('Preview fleet aisles (fleet / mission JSON)',clicked_fn=lambda:self._manage('traffic'))
                ui.Label('Retry failed runs (IDs separated by spaces, blank = all)')
                self._retry_ids = ui.StringField().model
                ui.Label('New directory for retry')
                self._retry_root = ui.StringField().model
                with ui.HStack():
                    ui.Button('Prepare failed runs',clicked_fn=self._retry_failed)
                    ui.Button('Recover unfinished',clicked_fn=lambda:self._retry_failed(False))
                with ui.HStack():
                    ui.Button('Attach to current USD', clicked_fn=self._attach)
                    ui.Button('Abort and detach', clicked_fn=self._abort)
                with ui.HStack():
                    ui.Button('Revalidate + Attach (new run)',clicked_fn=self._revalidate)
                    self._auto_ros = ui.CheckBox().model
                    self._auto_ros.set_value(True)
                    ui.Label('Auto ROS + RViz')
        self._updates = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
            self._update, name='mrp.fullkit.update')

    def _pause(self,value):
        from isaac_runtime.hosted import HostedBatch
        if type(self._run) is HostedBatch:
            self._run.pause_requested = value
            self._status.text = 'Pause requested at next handoff' if value else 'Continuing batch'

    def _hide_picker(self,*args):
        if getattr(self,'_picker',None):
            self._picker.hide()
            self._picker = None

    def _browse(self,field,directory=False):
        try:
            from omni.kit.window.filepicker import FilePickerDialog
            self._hide_picker()
            def chosen(filename,folder):
                field.set_value(str(Path(folder)/filename))
                self._hide_picker()
            self._picker = FilePickerDialog('Select local folder' if directory else 'Select comparison JSON',
                    apply_button_label='Select',click_apply_handler=chosen,
                    click_cancel_handler=self._hide_picker)
            self._picker.show()
        except Exception as exc:
            self._status.text = f'{exc}. Paste a local absolute path instead.'

    def _manage(self,action):
        if self._run or self._preparing:
            return
        try:
            from vehicle_core import workspace as ws
            import webbrowser
            from math import degrees
            config = Path(self._config.as_string.strip()).expanduser()
            root = Path(self._folder.as_string.strip()).expanduser()
            out = Path(self._copy.as_string.strip()).expanduser()
            if action=='traffic':
                from vehicle_core.aisles import preview
                from queue import SimpleQueue
                if not config.is_absolute() or not root.is_absolute():
                    raise ValueError('Enter fleet JSON and a new absolute output folder')
                self._preparing = (self._tasks.submit(preview,config,root),action,root,SimpleQueue())
                self._status.text = 'Scanning site map for fleet aisles'
                return
            if action=='report':
                report = root/'recommendation.html'
                if not root.is_absolute() or not report.is_file():
                    raise ValueError('Select a completed screen or batch')
                webbrowser.open(report.as_uri())
                self._status.text = str(report)
                return
            if action=='recent':
                i = self._history.as_int
                if i<1:
                    raise ValueError('History index starts at 1')
                config,root = map(Path,ws.read_json(ws.HISTORY)[i-1])
                self._folder.set_value(str(root))
            elif action=='create':
                ws.create(config,out,self._variant())
                config = out
            elif action=='copy':
                ws.duplicate(config,out)
                config = out
            elif action=='height':
                self._clear_preview()
                ws.export_height(config,out,KitHost())
                config = out
            elif action=='editor':
                page = ws.editor(config)
                webbrowser.open(page.as_uri())
                self._status.text = str(page)
                return
            elif action=='diagnose':
                self._clear_preview()
                self._status.text = ws.diagnose(config,root,KitHost())
                return
            elif action=='ranges':
                ws.ranges(config,[k for k,v in self._include.items() if v.as_bool],
                          {k:[v.as_float for v in values] for k,values in self._axes.items()})
            elif action=='settings':
                alg = self._algorithms[self._algo.model.get_item_value_model().get_value_as_int()]
                ws.change(config,action,repeats=self._repeats.as_int,algorithm=alg)
            elif action=='read':
                t = next((t for t in ws.project(config).get('targets',[]) if t['id']==self._target.as_string.strip()),None)
                if not t or 'goal_center_map' not in t:
                    raise ValueError('Choose a centre target ID')
                x,y,a = t['goal_center_map']
                for field,value in zip(self._goal,(x,y,degrees(a))):
                    field.set_value(float(value))
            elif action!='load':
                x,y,a = [v.as_float for v in self._goal]
                ws.change(config,action,self._target.as_string.strip(),[x,y,radians(a)])
            data = ws.project(config)
            self._config.set_value(str(config))
            if 'scan' in data:
                for key,fields in self._axes.items():
                    for field,value in zip(fields,data['scan'][key]):
                        field.set_value(float(value))
                for key,choice in self._include.items():
                    choice.set_value(key in data['scan']['models'])
            self._repeats.set_value(data.get('repeats',1))
            self._algo.model.get_item_value_model().set_value(0)
            if action!='recent':
                ws.remember(config,root)
            self._queue.text = data.get('targets_file') or ' > '.join(t['id'] for t in data['targets'])
            self._status.text = f"{config.name} | {data.get('algorithms','project defaults')}"
        except Exception as exc:
            self._status.text = str(exc)

    def _dock(self):
        if self._dock_tries <= 0:
            return
        self._dock_tries -= 1
        try:
            viewport = ui.Workspace.get_window('Viewport')
            if viewport:
                self._window.dock_in(viewport,ui.DockPosition.RIGHT,.27)
                self._monitor.dock_in(viewport,ui.DockPosition.LEFT,.23)
                self._dock_tries = 0
        except Exception as exc:
            self._dock_tries = 0
            carb.log_warn('Dock MRP panels manually: '+str(exc))

    def _camera_index(self):
        return self._view.model.get_item_value_model().get_value_as_int()

    def _apply_view(self):
        if self._run and hasattr(self._run,'host'):
            try:
                self._run.host.set_view()
            except Exception as exc:
                self._status.text = str(exc)

    def _revalidate(self):
        if self._run or self._preparing:
            return
        try:
            from vehicle_core.station import fresh_run
            self._clear_preview()
            root = Path(self._folder.as_string.strip()).expanduser()
            if not root.is_absolute():
                raise ValueError('Select the previous RUN or batch first')
            KitHost().check_stage(None)
            updated = fresh_run(root,Path(self._config.as_string.strip()).expanduser())
            self._folder.set_value(str(updated))
            self._attach()
        except Exception as exc:
            self._status.text = str(exc)

    def _numbers(self, label, values):
        fields = []
        with ui.HStack():
            ui.Label(label, width=230)
            for value in values:
                field = ui.FloatField().model
                field.set_value(float(value))
                fields.append(field)
        return fields

    def _variant(self):
        index = self._model.model.get_item_value_model().get_value_as_int()
        vehicle = dict(model=self._models[index])
        cargo = [v.as_float for v in self._cargo]
        if any(cargo):
            vehicle['load'] = dict(size_mm=cargo,offset_mm=[v.as_float for v in self._offset])
        return dict(vehicle=vehicle, dimensions_mm=[v.as_float for v in self._size],
                    linked=self._linked.as_bool)

    def _clear_preview(self):
        if self._preview:
            self._preview.close()
            self._preview = None

    def _show_preview(self):
        if self._run:
            return
        try:
            from vehicle_core.workbench import dimensions, sized_vehicle
            from vehicle_core.model import Pose, load_model
            from isaac_runtime.scene import preview
            variant = self._variant()
            model = load_model(sized_vehicle(variant['vehicle'], variant['dimensions_mm'], variant['linked']))
            x,y,z = [v.as_float for v in self._position]
            self._clear_preview()
            host = KitHost()
            host.check_stage(None)
            self._preview = ExitStack()
            host.attach(self._preview)
            with host.edit():
                preview(host.stage, model, Pose(x,y,radians(self._yaw.as_float)), z)
            self._status.text = 'Envelope {envelope_length_mm:.1f} x {envelope_width_mm:.1f} mm | Spin diameter {spin_diameter_mm:.1f} mm'.format(**dimensions(model))
        except Exception as exc:
            self._clear_preview()
            self._status.text = str(exc)

    def _configure(self, action):
        if self._run or self._preparing:
            return
        try:
            from vehicle_core.batch import append_entry, prepare_batch
            config = Path(self._config.as_string.strip()).expanduser()
            if not config.is_absolute():
                raise ValueError('Enter an absolute comparison JSON path')
            if action in ('prepare','screen'):
                root = Path(self._folder.as_string.strip()).expanduser()
                if not root.is_absolute():
                    raise ValueError('Enter an absolute batch directory')
                from vehicle_core.workspace import remember
                remember(config,root)
                from queue import SimpleQueue
                updates = SimpleQueue()
                def notify(n,total,name):
                    updates.put(f'{n}/{total}  {name}')
                self._preparing = (self._tasks.submit(prepare_batch,config,root,screen=action=='screen',
                                                       progress=notify),action,root,updates)
                self._status.text = 'Working offline. Wait for completion before Attach.'
            elif action == 'variants':
                self._status.text = append_entry(config, action, self._variant())
            else:
                x,y,yaw = [v.as_float for v in self._goal]
                self._status.text = append_entry(config, action, dict(id=self._target.as_string.strip(),
                                                   goal_center_map=[x,y,radians(yaw)]))
        except Exception as exc:
            self._status.text = str(exc)

    def _append(self):
        self._configure('variants')

    def _add_target(self):
        self._configure('targets')

    def _prepare(self):
        self._configure('prepare')

    def _retry_failed(self,failed=True):
        if self._run is not None or self._preparing:
            return
        try:
            from vehicle_core.batch import retry
            root = Path(self._folder.as_string.strip()).expanduser()
            dest = Path(self._retry_root.as_string.strip()).expanduser()
            if not root.is_absolute() or not dest.is_absolute():
                raise ValueError('Enter absolute source and destination directories')
            selected = self._retry_ids.as_string.split() or None
            rows = retry(root,dest,failed_only=failed,selected=selected if failed else None)
            self._folder.set_value(str(dest))
            self._status.text = f'{len(rows)} retries ready. Attach the new batch.'
        except Exception as exc:
            self._status.text = str(exc)

    def _refine(self):
        if self._run or self._preparing:
            return
        root = Path(self._folder.as_string.strip()).expanduser()
        if not root.is_absolute() or not (root/'refine.json').is_file():
            self._status.text = 'Select a completed scan with refine.json.'
            return
        self._config.set_value(str(root/'refine.json'))
        self._folder.set_value(str(root.with_name(root.name+'-fine')))
        self._status.text = 'Check output directory and click Screen map.'

    def _finalists(self):
        if self._run or self._preparing:
            return
        root = Path(self._folder.as_string.strip()).expanduser()
        if not root.is_absolute() or not (root/'finalists.json').is_file():
            self._status.text = 'Choose a completed screen directory with finalists.json.'
            return
        self._config.set_value(str(root/'finalists.json'))
        self._folder.set_value(str(root.with_name(root.name+'-trials')))
        self._status.text = 'Check output directory and click Prepare batch.'

    def _screen(self):
        self._configure('screen')

    def _attach(self):
        if self._run is not None or self._preparing:
            return
        try:
            from isaac_runtime.hosted import HostedRun, HostedBatch, HostedMission
            self._clear_preview()
            folder = self._folder.get_value_as_string().strip()
            if not folder or not Path(folder).expanduser().is_absolute():
                raise ValueError('Provide the absolute prepared RUN directory')
            root = Path(folder).expanduser().resolve(strict=True)
            self._request_root = self._requested = None
            self._rtf_sample = None
            self._queue.text = ''
            host = KitHost(self._camera_index)
            if (root/'dynamics.json').is_file():
                from isaac_runtime.dynamics import Bench
                self._run = Bench(KitHost(),root)
                self._run.arm()
                self._status.text = 'PhysX experiment attached. Press Play. No ROS required.'
                return
            elif (root/'mission.json').is_file():
                if (root/'halt.json').exists() or (root/'complete.json').exists():
                    raise ValueError('Mission already closed')
                (root/'kit.lock').touch(exist_ok=False)
                self._run = HostedMission(host,root)
                self._run.start_next()
            elif (root/'batch.json').is_file():
                if (root/'halt.json').exists() or (root/'kit.lock').exists():
                    raise ValueError('Batch already used. Prepare a new root.')
                session = HostedBatch(host, root)
                if not any('rejected' not in row for row in session.rows):
                    raise ValueError('No eligible combinations. See results.html')
                from vehicle_core.course import verify_run
                from vehicle_core.batch import next_trial
                first = next_trial(root,session.rows)
                if first is None:
                    raise ValueError('No remaining targets')
                KitHost().check_stage(verify_run(first).assets['usd'])
                (root/'kit.lock').touch(exist_ok=False)
                self._run = session
                session.start_next()
                self._request_root = root if self._auto_ros.as_bool else None
            else:
                self._run = HostedRun(host)
                self._run.arm(folder)
                if self._auto_ros.as_bool and not (root/'fleet.json').exists():
                    self._request_root = root
            if self._request_root:
                from vehicle_core.station import request
                request(self._request_root)
                self._requested = self._request_root
            self._status.text = 'Attached. Press Play in Kit.'+(' Waiting for station.' if self._requested else '')
        except Exception as exc:
            self._finish(f'{type(exc).__name__}: {exc}')

    def _display(self):
        import time
        from vehicle_core.visual import goal_errors
        from vehicle_core.course import read_json
        now = time.monotonic()
        if now<self._progress_at:
            return
        self._progress_at = now+.5
        run = self._run
        channel = next(iter(run.channels.values()))
        if not getattr(channel,'sample',None):
            return
        run.host.set_view(channel.control.phase)
        case = channel.scene.case
        from vehicle_core.slot import reference
        mm,deg = goal_errors(channel.model,case.map_from_world.compose(channel.pose),
                             reference(case,channel.control.phase))
        stamp = channel.sample['stamp_ns']/1e9
        rtf = ''
        if self._rtf_sample:
            wall,sim = self._rtf_sample
            if now>wall and stamp>=sim:
                rtf = f'  RTF {(stamp-sim)/(now-wall):.1%}'
        self._rtf_sample = now,stamp
        self._progress.text = (f'{case.robot} | {channel.model.name} | {channel.control.phase}\n'
                               f'{mm:.2f} mm   {deg:.3f} deg   {channel.actual.twist.speed:.3f} m/s{rtf}')
        if hasattr(run,'rows') and run.folder:
            index = next(i for i,r in enumerate(run.rows) if r['run']==run.folder.name)
            labels = []
            for row in run.rows[max(0,index-4):index+6]:
                result = run.root/row['run']/'evaluated.json'
                status = ('rejected' if 'rejected' in row else read_json(result)['status'] if result.exists()
                          else 'active' if row['run']==run.folder.name else 'pending')
                labels.append(f"{row['target']}  {status}")
            self._queue.text = f'{index+1}/{len(run.rows)}  '+run.rows[index]['variant']+'\n'+'\n'.join(labels)

    def _update(self, event):
        self._dock()
        if self._preparing:
            job, action, root, updates = self._preparing
            while not updates.empty():
                self._progress.text = updates.get()
            if not job.done():
                return
            self._preparing = None
            try:
                rows = job.result()
                if action=='traffic':
                    import webbrowser
                    self._status.text = f"{len(rows['zones'])} zones. Review traffic.json before fleet preparation."
                    webbrowser.open((root/'traffic.svg').as_uri())
                    return
                eligible = sum('rejected' not in r for r in rows)
                self._folder.set_value(str(root))
                detail = ('Use finalists from screen.' if (root/'finalists.json').exists()
                          else 'Check results.html.' if not eligible or action=='screen' else 'Ready to attach.')
                self._status.text = f'{eligible}/{len(rows)} eligible. '+detail
            except Exception as exc:
                self._status.text = str(exc)
        if self._run is None:
            return
        try:
            if self._requested and (self._requested/'halt.json').is_file():
                from vehicle_core.course import read_json
                raise RuntimeError(read_json(self._requested/'halt.json').get('reason','station stopped'))
            self._run.update()
            if self._run.closed:
                self._finish(self._run.fault)
            elif getattr(self._run,'pause_requested',False) and (self._run.root/'paused').exists():
                self._progress.text = 'Paused between targets. Keep timeline playing.'
                self._status.text = 'Resume to start next target.'
            elif self._run.channels:
                try:
                    self._display()
                except Exception as exc:
                    self._progress.text = str(exc)
                message = ('Running' if all(c.control.connected for c in self._run.channels.values())
                           else 'Waiting for station. Check --runs and container log.' if self._requested
                           else 'Ready. Start ROS in the container.')
                if self._status.text != message:
                    self._status.text = message
            elif getattr(self._run, 'current', False) is None:
                self._status.text = 'Waiting for container evaluation before next run.'
        except Exception as exc:
            self._finish(f'{type(exc).__name__}: {exc}')

    def _finish(self, reason):
        run, self._run = self._run, None
        if run:
            try:
                run.close(reason)
                reason = run.fault or reason
            except Exception as exc:
                reason = f'{reason or "Exit"}: {exc}'
        if reason and self._requested and not (self._requested/'halt.json').exists():
            from vehicle_core.course import write_json
            write_json(self._requested/'halt.json',dict(reason=reason))
        if self._requested and (self._requested/'ros.request').is_file():
            (self._requested/'ros.request').unlink(missing_ok=True)
        self._requested = None
        if reason:
            carb.log_error('[MRP] ' + reason)
        self._progress.text = 'Stopped' if reason else 'Finished | idle'
        if not reason and hasattr(run,'rows'):
            from vehicle_core.course import read_json
            self._queue.text = '\n'.join(
                row['target']+'  '+('rejected' if 'rejected' in row else
                read_json(run.root/row['run']/'evaluated.json')['status']) for row in run.rows[-9:])
        self._status.text = reason or 'Finished. Stop timeline, choose the next run or Revalidate + Attach.'

    def _abort(self):
        if self._run:
            self._finish('MRP trial aborted')

    def on_shutdown(self):
        self._hide_picker()
        self._updates = None
        self._tasks.shutdown(wait=False,cancel_futures=True)
        self._clear_preview()
        self._abort()
        self._monitor.destroy()
        self._window.destroy()
        self._window = None
        if self._path and self._path in sys.path:
            sys.path.remove(self._path)
