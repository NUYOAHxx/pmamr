"""Full Kit presentation and deferred startup. No timeline ownership."""
import os
from pathlib import Path
from queue import SimpleQueue
from time import monotonic

import omni.timeline
import omni.ui as ui
import omni.usd
from isaacsim.core.utils.stage import is_stage_loading


def row(*actions):
    with ui.HStack(height=28,spacing=4):
        for label,callback in actions:
            ui.Button(label,clicked_fn=callback)


def hint(text):
    ui.Label(text,word_wrap=True,height=44)


def startup_only(stage, offenders=None):
    """匿名层里全是 Kit 启动模板预置内容即视为干净舞台。实机取证（2026-12-23
    Script Editor）：除根层裸 /World 外，session 层还有 Kit 预置的
    OmniverseKit_* 相机与 Render/OmniverseKit——都算启动内容，不拦。
    offenders：可选列表，收集未通过 prim 的 路径/类型/信息键/属性，
    供拒绝信息点名元凶（2026-12-25 视口预览误报逐轮实锤）。"""
    def children_of(p):
        # Kit 的 pxr 里 PrimSpec 没有 .children（实锤 2026-12-23），新版叫
        # nameChildren、旧版叫 nameChildrens。
        children = getattr(p, 'nameChildren', None)
        if children is None:
            children = p.nameChildrens
        return children
    camera_names = {
        'OmniverseKit_' + view + suffix
        for view in ('Persp', 'Top', 'Front', 'Right', 'Left', 'Back', 'Bottom')
        for suffix in ('', '_Camera', ' Camera', 'Camera')}

    def viewport_schemas(p):
        # Kit 绑定视口时会添加 OmniRtx*，不能顺带放行物理等用户 schema。
        if not hasattr(p, 'GetInfo'):
            return True  # 仅暴露元数据键的旧接口
        schemas = p.GetInfo('apiSchemas').GetAppliedItems()
        return bool(schemas) and all(str(name).startswith('OmniRtx') for name in schemas)

    def startup_prim(p, parent=''):
        try:
            kids = children_of(p)
            keys = set(p.ListInfoKeys()) if hasattr(p, 'ListInfoKeys') else set()
            extra = keys - {'typeName', 'specifier', 'kind'}
            kit = extra - {'hide_in_stage_window', 'no_delete'}
            container = p.typeName in ('', 'Scope', 'Xform')
            if not parent and p.name == 'World':
                ok = p.typeName == 'Xform' and not extra and not kids and not p.properties
            elif not parent and p.name == 'Render':
                ok = container and not kit and not p.properties and all(
                    startup_prim(c, 'Render') for c in kids)
            elif parent in ('', 'Render') and p.name in camera_names:
                ok = (not kids and p.typeName in ('Camera', 'Xform')
                      and not (kit - {'customData'}))
            elif ((parent == 'Render' and p.name in ('OmniverseKit', 'Vars')) or
                  (parent == 'OmniverseKit' and p.name == 'HydraTextures')):
                ok = container and not kit and not p.properties and all(
                    startup_prim(c, p.name) for c in kids)
            elif parent == 'Render' and p.name == 'OmniverseGlobalRenderSettings':
                ok = not kit and not kids and (p.typeName == 'RenderSettings' or
                                               (container and not p.properties))
            elif parent == 'HydraTextures' and p.name.startswith('omni_kit_widget_viewport_'):
                ok = not kids and ((p.typeName == 'RenderProduct' and not (kit - {'apiSchemas'})
                                    and ('apiSchemas' not in kit or viewport_schemas(p)))
                                   or (p.typeName in ('', 'Scope') and not kit and not p.properties))
            else:
                ok = parent == 'Vars' and p.typeName == 'RenderVar' and not kids and not kit
            if ok and any(getattr(prop, 'custom', False) for prop in p.properties):
                ok = False
        except (AttributeError, TypeError, RuntimeError):
            ok = False
        if not ok and offenders is not None:
            path = str(getattr(p, 'path', getattr(p, 'name', '?')))
            if not offenders or offenders[-1][0] != path:
                offenders.append((path, getattr(p, 'typeName', '?'),
                                  sorted(getattr(p, 'ListInfoKeys', lambda: [])()),
                                  sorted(str(k) for k in getattr(p, 'properties', {}))))
        return ok
    return all(startup_prim(p) for layer in stage.GetUsedLayers() if not layer.realPath
               for p in layer.rootPrims)


def field(value=''):
    model = ui.StringField(height=24).model
    model.set_value(value)
    return model


class Panels:
    def _panels(self):
        from vehicle_core.launcher import preferences
        prefs = preferences()
        self._window = ui.Window('MRP Full Kit',width=490,height=770)
        self._monitor = ui.Window('MRP Monitor',width=340,height=625)
        self._progress_at = 0.
        self._rtf_sample = None
        self._models = ('differential','mecanum','orthogonal_omni','dual_steer')
        self._pages = []
        self._scene_pending = None
        self._scene_wait = None
        self._loaded_at = None
        self._loading = True
        self._redock()
        with self._monitor.frame, ui.ScrollingFrame(), ui.VStack(spacing=5):
            hint('1 Stop 停时间线 → 2 Prepare + Attach 准备并挂载 → 3 Play 开始')
            self._status = ui.Label('Idle / 等待任务',word_wrap=True,height=118)
            self._progress = ui.Label('',word_wrap=True,height=70)
            row(('Pause after target 点后暂停',lambda:self._pause(True)),('Resume 继续',lambda:self._pause(False)))
            self._queue = ui.Label('',word_wrap=True,height=184)
            self._view = ui.ComboBox(3,'Follow 跟车','Top 俯视','Original 原视角','Auto 自动')
            row(('Apply view 切换',self._apply_view),('Reset layout 重排',self._redock))
            row(('Abort 中止并卸载',self._abort))
        with self._window.frame, ui.ScrollingFrame(), ui.VStack(spacing=5):
            ui.Label('Project / course JSON 任务配置（只需选一次）',height=22)
            self._config = field(os.environ.get('MRP_PROJECT') or prefs.get('config',''))
            row(('Browse 选文件',lambda:self._browse(self._config)),('Open USD 打开场景',self._open_project),
                ('Layout 重排',self._redock))
            ui.Label('Runs parent 共享父目录 = station --runs',height=22)
            parent = os.environ.get('MRP_RUNS') or prefs.get('parent','/work/mrp/runs')
            self._parent = field(parent)
            with ui.HStack(height=27):
                ui.Button('Choose folder 选父目录',clicked_fn=lambda:self._browse(self._parent,True))
                self._auto_ros = ui.CheckBox().model
                self._auto_ros.set_value(True)
                ui.Label('Auto ROS (station)')
            ui.Label('Current RUN 当前记录（新测试自动分配）',height=22)
            self._folder = field(os.environ.get('MRP_RUN') or prefs.get('run',''))
            row(('Browse RUN 历史',lambda:self._browse(self._folder,True)),('Attach 已准备',self._attach),
                ('Report 结果图',lambda:self._manage('report')))
            row(('Repeat RUN 原条件重测',lambda:self._launch('repeat')),('Abort 中止',self._abort))
            tabs = ['Single 单点','Series 连续','Batch 批测','Search 选型','Fleet 多车','Vehicle 车型','Retry 恢复','PhysX 回放']
            for start in (0,4):
                row(*[(tabs[i],lambda n=i:self._page(n)) for i in range(start,start+4)])
            self._title = ui.Label('',height=25)
            self._tabs = tabs
            with self._page_body():
                hint('course.json: one robot, one goal. 使用配置内的车型、起点与终点，不使用预览车。')
                row(('Prepare + Attach 单车单点',lambda:self._launch('single')))
                hint('New goal? 新目标可在连续页从场景新建项目，只添加一个目标。')
            with self._page_body():
                hint('One variant, multiple targets. 每点从相同起点复位；接续上个终点请用多车页 Mission。')
                row(('Prepare + Attach 连续测试',lambda:self._launch('series')))
                self._project_controls()
            with self._page_body():
                hint('Comparison JSON. 多车型逐趟对比，不同时发车。先在车型页添加方案，在连续页编辑目标。')
                row(('Prepare + Attach 批测',lambda:self._launch('batch')),('Prepare only 仅准备',self._prepare))
                self._settings_controls()
            with self._page_body():
                hint('Scan JSON → Screen 地图预筛 → Finer 细筛（可选）→ Finalists 入围 → Batch 批测。')
                row(('Load 读取范围',lambda:self._manage('load')),('Screen 预筛',self._screen))
                row(('Finer 载入细筛',self._refine),('Finalists 载入入围',self._finalists))
                hint('Min / max / step 最小、最大、步长 (mm)。先读取再修改，保存写回原项目。')
                self._axes = {k:self._numbers(k,v) for k,v in (
                    ('length_mm',(840,980,35)),('width_mm',(510,670,40)),('height_mm',(612,612,1)))}
                self._include = {}
                for name in self._models:
                    with ui.HStack(height=24):
                        self._include[name] = ui.CheckBox().model
                        ui.Label(name)
                row(('Save ranges 保存范围',lambda:self._manage('ranges')),('Capture 3D 高度副本',lambda:self._manage('height')))
                hint('Capture 3D uses the new JSON path on Series. 高度项目输出路径在连续页填写。')
            with self._page_body():
                hint('Fleet JSON: 2–9 robots, one task each. 多车同时发车或共享起点排队。')
                row(('Aisles 通道预览',lambda:self._launch('traffic',False)),('Fleet 准备并挂载',lambda:self._launch('fleet')))
                hint('Mission JSON: chained tasks. 任务依赖、跨轮接续，用上轮实测终点继续。')
                row(('Mission 多轮任务准备并挂载',lambda:self._launch('mission')))
            with self._page_body():
                self._vehicle_controls()
            with self._page_body():
                hint('Batch only. 从当前 RUN 复制失败点或中断后未完成的点，不覆盖原记录。')
                ui.Label('Failed IDs 失败编号，如 r00003 r00005，留空全部',height=24)
                self._retry_ids = field()
                ui.Label('Optional destination 可留空，自动生成',height=24)
                self._retry_root = field()
                row(('Retry failed 失败重测',lambda:self._retry_failed(True)),('Recover 未完成',lambda:self._retry_failed(False)))
                hint('Changed scene? 场景修改后重新校验，批次须指定原项目 JSON。')
                row(('Revalidate + Attach 重新校验并挂载',self._revalidate))
            with self._page_body():
                hint('dynamics.json + passed single run. 已通过的单趟做物理跟踪误差实验，不启动 ROS，不算导航通过。')
                row(('Prepare + Attach 物理回放',lambda:self._launch('physics')))
            self._page(0)
        self._startup_scene(prefs)

    def _vehicle_controls(self):
        hint('Preview only. Stop 时间线后预览，追加到批测项目才参与比较。')
        self._model = ui.ComboBox(0,*self._models)
        self._size = self._numbers('Length / width / height 长宽高 (mm)',(840,510,612))
        self._cargo = self._numbers('Load 货物长宽高 (mm, 0 = empty)',(0,0,0))
        self._offset = self._numbers('Load offset 货物偏置 X / Y (mm)',(0,0))
        self._position = self._numbers('World 世界 X / Y / floor Z (m)',(0,0,0))
        self._yaw = self._numbers('Yaw 航向 (deg)',(0,))[0]
        with ui.HStack(height=24):
            ui.Label('Scale mounts 联动轮位')
            self._linked = ui.CheckBox().model
            self._linked.set_value(True)
        row(('Preview 预览',self._show_preview),('Remove 移除',self._clear_preview),('Append 追加车型',self._append))

    def _project_controls(self):
        row(('Load 读取',lambda:self._manage('load')),('Map 地图编辑',lambda:self._manage('editor')))
        with ui.HStack(height=26):
            self._history = ui.IntField().model
            self._history.set_value(1)
            ui.Button('Recent # 最近项目',clicked_fn=lambda:self._manage('recent'))
        hint('Optional new JSON 新建或另存路径。新建：上方选 course，下方填新路径，用车型页参数。')
        self._copy = field()
        row(('Create 新建',lambda:self._manage('create')),('Copy 另存',lambda:self._manage('copy')))
        hint('Target ID / Map X (m) / Y (m) / yaw (deg) 目标编号、位置、朝向。增删改直接写回项目。')
        with ui.HStack(height=26):
            self._target = field()
            self._goal = [ui.FloatField().model for _ in range(3)]
        row(('Add 添加',self._add_target),('Read 读点',lambda:self._manage('read')),('Update 修改',lambda:self._manage('update')))
        row(('Earlier 上移',lambda:self._manage('earlier')),('Later 下移',lambda:self._manage('later')),('Remove 删除',lambda:self._manage('remove')))

    def _settings_controls(self):
        hint('Repeats + algorithm 重复次数和算法。Keep 保持；Default 删除覆盖。先读取再保存。')
        self._algorithms = ['Keep','Default']+[p+'/'+c for p in ('navfn','smac') for c in ('dwb','mppi','rpp')]
        with ui.HStack(height=26):
            self._repeats = ui.IntField().model
            self._repeats.set_value(1)
            self._algo = ui.ComboBox(0,*self._algorithms)
        row(('Load 读取',lambda:self._manage('load')),('Save 保存',lambda:self._manage('settings')),
            ('Diagnose 诊断',lambda:self._manage('diagnose')))

    def _page_body(self):
        body = ui.VStack(spacing=5,visible=False)
        self._pages.append(body)
        return body

    def _page(self,index):
        for i,body in enumerate(self._pages):
            body.visible = i==index
        self._title.text = self._tabs[index]

    def _launch(self,mode,attach=True):
        if self._run or self._preparing:
            return
        try:
            from vehicle_core import launcher as jobs
            if attach:
                self._clear_preview()
                if not omni.timeline.get_timeline_interface().is_stopped() or is_stage_loading() or self._scene_pending or self._scene_wait:
                    raise ValueError('Wait for USD and Stop timeline / 请等场景加载完成并停止时间线')
            parent = jobs.absolute(self._parent.as_string)
            root = jobs.destination(parent)
            updates = SimpleQueue()
            def notify(n,total,name):
                updates.put(f'{n}/{total}  {name}')
            if mode=='repeat':
                previous = jobs.absolute(self._folder.as_string)
                fn,args = jobs.rerun,(previous,root,notify)
                attach = not (previous/'screen.json').exists()
            else:
                config = jobs.absolute(self._config.as_string)
                if mode=='traffic':
                    from vehicle_core.aisles import preview
                    fn,args = preview,(config,root)
                else:
                    fn,args = jobs.build,(mode,config,root,notify)
                jobs.remember(config=config)
            jobs.remember(parent=parent)
            action = mode if mode=='traffic' else 'attach' if attach else 'prepare'
            self._preparing = (self._tasks.submit(fn,*args),action,root,updates)
            self._status.text = 'Preparing / 正在准备：'+str(root)
        except Exception as exc:
            self._status.text = str(exc)

    def _startup_scene(self,prefs):
        try:
            from vehicle_core.launcher import absolute,scene,prepared_scene
            override = os.environ.get('MRP_USD')
            if override:
                self._scene_pending = absolute(override)
            elif os.environ.get('MRP_RUN') and not os.environ.get('MRP_PROJECT'):
                self._scene_pending = prepared_scene(absolute(os.environ['MRP_RUN']))
            elif self._config.as_string.strip():
                self._scene_pending = scene(absolute(self._config.as_string))
            elif prefs.get('usd'):
                self._scene_pending = absolute(prefs['usd'])
        except Exception as exc:
            self._status.text = 'Select project or set MRP_USD: '+str(exc)

    def _open_project(self):
        if self._run or self._preparing or self._scene_wait:
            return
        try:
            from vehicle_core.launcher import absolute,scene,remember
            config = absolute(self._config.as_string)
            path = scene(config)
            self._clear_preview()
            remember(config=config)
            self._scene_pending = path
            self._loaded_at = None
        except Exception as exc:
            self._status.text = str(exc)

    def _redock(self):
        self._dock_at = monotonic()
        self._dock_until = self._dock_at+180
        self._docked = self._confirm = False

    def _dock(self):
        now = monotonic()
        try:
            if is_stage_loading():
                self._loading = True
                return
            if self._loading:
                self._loading = False
                self._loaded_at = now
                self._redock()
            if self._scene_pending or self._scene_wait:
                if self._loaded_at is None:
                    self._loaded_at = now
                if now-self._loaded_at<1:
                    return
                self._open_if_ready(now)
                if self._scene_wait:
                    return
            if self._docked or now<self._dock_at or now>self._dock_until:
                return
            self._dock_at = now+1
            viewport = ui.Workspace.get_window('Viewport') or ui.Workspace.get_window('Viewport 1')
            if viewport:
                right_panel = self._window if hasattr(self._window,'dock_in') else ui.Workspace.get_window('MRP Full Kit')
                left_panel = self._monitor if hasattr(self._monitor,'dock_in') else ui.Workspace.get_window('MRP Monitor')
                if not right_panel or not left_panel:
                    return
                right = right_panel.dock_in(viewport,ui.DockPosition.RIGHT,.29)
                left = left_panel.dock_in(viewport,ui.DockPosition.LEFT,.23)
                if right is not False and left is not False:
                    # Kit restores its saved layout after creating the viewport. Reapply once.
                    self._docked = self._confirm
                    self._confirm = not self._docked
                    self._dock_at = now+4
        except Exception as exc:
            self._scene_pending = self._scene_wait = None
            self._status.text = 'Scene / layout: '+str(exc)

    def _open_if_ready(self,now):
        from vehicle_core.launcher import remember
        ctx = omni.usd.get_context()
        stage = ctx.get_stage()
        root = stage.GetRootLayer() if stage is not None else None
        target = self._scene_pending or self._scene_wait[0]
        if root and root.realPath and Path(root.realPath).resolve()==target:
            self._scene_pending = self._scene_wait = None
            if not getattr(self,'_web',False):
                remember(usd=target)
                self._redock()
            self._status.text = 'Scene ready / 场景已加载：'+target.name
            return
        if self._scene_wait:
            if now>self._scene_wait[1]:
                raise ValueError('USD not opened. Check Kit log / 请检查场景路径')
            return
        if not target.is_file() or target.suffix.lower() not in ('.usd','.usda','.usdc'):
            raise ValueError('Invalid local USD: '+str(target))
        if self._run or self._preparing or not omni.timeline.get_timeline_interface().is_stopped():
            raise ValueError('Stop before opening USD')
        # Kit can dirty an empty startup layer; an untitled scene with authored
        # prim specs is not an empty startup layer. 启动模板预置的 /World 空壳
        # 不算已创作内容，否则全新 Kit 空舞台也会被拦（bundle 版实测误拦）。
        if stage is not None and (not root.anonymous or any(
                layer.dirty and layer.realPath for layer in stage.GetUsedLayers())):
            raise ValueError('Existing stage protected. Save/close it first / 已有场景，先保存并关闭')
        offenders = []
        if stage is not None and not startup_only(stage, offenders):
            detail = '; '.join(f'{path} type={t} info={ks} props={ps}'
                               for path, t, ks, ps in offenders[:3])
            raise ValueError('Existing stage protected. Save/close it first / 已有场景，先保存并关闭'
                             f' —— 未通过启动白名单的 prim：{detail}')
        from studio.bridge import scene_timeout
        self._scene_pending = None
        self._scene_wait = (target,now+scene_timeout())
        self._status.text = 'Loading / 加载中：'+target.name
        if getattr(self, '_web', False) and hasattr(ctx, 'open_stage_with_callback'):
            # Keep Kit updates (including progress probes) flowing during a large open.
            # Store results on this request only, so late callbacks cannot modify a later run.
            result = []
            self._scene_wait = (*self._scene_wait, result)
            accepted = ctx.open_stage_with_callback(str(target), lambda ok, msg: result.append((ok, msg)))
        else:
            accepted = ctx.open_stage(str(target))
        if accepted is False:
            raise ValueError('Kit rejected '+str(target))
