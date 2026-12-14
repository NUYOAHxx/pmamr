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
from pxr import Sdf, Usd


class KitHost:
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
        if any(layer.dirty for layer in self.stage.GetUsedLayers() if layer.realPath):
            raise ValueError('Unsaved file-backed layers: resolve scene changes before running')
        self.session = self.stage.GetSessionLayer()

    def attach(self, stack):
        self.layer = Sdf.Layer.CreateAnonymous('mrp-course.usda')
        self.session.subLayerPaths.insert(0, self.layer.identifier)
        stack.callback(self.detach)

    def detach(self):
        if self.layer.identifier in self.session.subLayerPaths:
            self.session.subLayerPaths.remove(self.layer.identifier)

    def edit(self):
        return Usd.EditContext(self.stage, Usd.EditTarget(self.layer))

    def create_scene(self, first, others):
        from isaac_runtime.scene import Scene
        return Scene(None, first, others, existing_stage=self.stage)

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
        self._run = None
        self._preview = None
        self._window = ui.Window('MRP Full Kit', width=620, height=570)
        with self._window.frame:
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
                with ui.HStack():
                    ui.Button('Append preview size', clicked_fn=self._append)
                    ui.Button('Add map target', clicked_fn=self._add_target)
                    ui.Button('Screen map', clicked_fn=self._screen)
                    ui.Button('Prepare batch', clicked_fn=self._prepare)
                ui.Label('Target ID and map X / Y (m) / yaw (degrees)')
                with ui.HStack():
                    self._target = ui.StringField().model
                    self._goal = [ui.FloatField().model for _ in range(3)]
                ui.Label('RUN, fleet or batch root directory')
                self._folder = ui.StringField().model
                self._folder.set_value(os.environ.get('MRP_RUN', ''))
                with ui.HStack():
                    ui.Button('Attach to current USD', clicked_fn=self._attach)
                    ui.Button('Abort and detach', clicked_fn=self._abort)
                self._status = ui.Label('Open USD and stop the timeline before attaching.', word_wrap=True, height=60)
        self._updates = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
            self._update, name='mrp.fullkit.update')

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
        if self._run:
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
                rows = prepare_batch(config, root, screen=action=='screen')
                self._status.text = (f'{len(rows)} combinations. Check results.html. ' +
                                     ('Screen only. Prepare in a new folder.' if action=='screen' else 'Ready to attach.'))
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

    def _screen(self):
        self._configure('screen')

    def _attach(self):
        if self._run is not None:
            return
        try:
            from isaac_runtime.hosted import HostedRun, HostedBatch, HostedMission
            self._clear_preview()
            folder = self._folder.get_value_as_string().strip()
            if not folder or not Path(folder).expanduser().is_absolute():
                raise ValueError('Provide the absolute prepared RUN directory')
            root = Path(folder).expanduser().resolve(strict=True)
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
                self._run = HostedMission(KitHost(),root)
                self._run.start_next()
            elif (root/'batch.json').is_file():
                if (root/'halt.json').exists() or (root/'kit.lock').exists():
                    raise ValueError('Batch already used. Prepare a new root.')
                session = HostedBatch(KitHost(), root)
                if not any('rejected' not in row for row in session.rows):
                    raise ValueError('No eligible combinations. See results.html')
                (root/'kit.lock').touch(exist_ok=False)
                self._run = session
                session.start_next()
            else:
                self._run = HostedRun(KitHost())
                self._run.arm(folder)
            self._status.text = 'Attached. Press Play in Kit. Wait for ROS ready prompt.'
        except Exception as exc:
            self._finish(f'{type(exc).__name__}: {exc}')

    def _update(self, event):
        if self._run is None:
            return
        try:
            self._run.update()
            if self._run.closed:
                self._finish(self._run.fault)
            elif self._run.channels:
                message = ('Running' if all(c.control.connected for c in self._run.channels.values())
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
        if reason:
            carb.log_error('[MRP] ' + reason)
        self._status.text = reason or 'Detached. Check ROS and run evaluation.'

    def _abort(self):
        if self._run:
            self._finish('MRP trial aborted')

    def on_shutdown(self):
        self._updates = None
        self._clear_preview()
        self._abort()
        self._window.destroy()
        self._window = None
        if self._path and self._path in sys.path:
            sys.path.remove(self._path)
