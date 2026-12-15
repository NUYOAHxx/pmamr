"""Local-only editable workbench projects. Frozen runs are never edited."""
import json
from pathlib import Path
import socket
import tempfile
import time

from vehicle_core.course import read_json, write_json, require, map_assets, load_grid

HISTORY = Path.home()/'.mrp'/'recent.json'


def project(path):
    data = read_json(path)
    require(path.is_absolute() and path.suffix=='.json' and 'course' in data and
            ('variants' in data or 'scan' in data) and ('targets' in data or 'targets_file' in data)
            and not set(data).intersection(('only','site_signature','parent_site','refined_sizes'))
            and not (path.parent/'manifest.json').exists(), 'choose an original editable comparison JSON')
    return data


def remember(path,root):
    HISTORY.parent.mkdir(mode=0o700,parents=True,exist_ok=True)
    recent = read_json(HISTORY) if HISTORY.exists() else []
    write_json(HISTORY,([[str(path),str(root)]]+[p for p in recent if p[0]!=str(path)])[:12])


def save_new(path,data):
    require(path.is_absolute() and path.suffix=='.json' and not (path.parent/'manifest.json').exists(),
            'select a new absolute JSON path outside frozen runs')
    text = json.dumps(data,ensure_ascii=False,allow_nan=False,indent=2)
    with path.open('x',encoding='utf8') as stream:
        stream.write(text+'\n')


def create(course,out,variant):
    from vehicle_core.workbench import sized_vehicle
    settings = read_json(course)
    require(course.is_absolute() and settings.get('mode')=='production'
            and not {'comparison','fleet','vehicle_model'}.intersection(settings)
            and 'coverage' in settings and 'usd' in settings,
            'select an editable production course')
    sized_vehicle(variant['vehicle'],variant['dimensions_mm'],variant['linked'])
    save_new(out,dict(course=str(course),variants=[dict(variant,id='v1')],targets=[],repeats=1))


def duplicate(path,out):
    data = project(path)
    for key in ('course','targets_file'):
        if key in data:
            data[key] = str((path.parent/data[key]).resolve(strict=True))
    save_new(out,data)


def change(path,action,name='',pose=None,repeats=1,algorithm=None):
    from vehicle_core.batch import entries
    from vehicle_core.experiments import choices
    from vehicle_core.workbench import target_center
    data = project(path)
    if action=='settings':
        require(type(repeats) is int and repeats>0,'positive repeats required')
        data['repeats'] = repeats
        if algorithm=='Keep':
            pass
        elif algorithm and algorithm!='Default':
            planner,controller = algorithm.split('/')
            data['algorithms'] = dict(planners=[planner],controllers=[controller])
        else:
            data.pop('algorithms',None)
        choices(data,entries)
    else:
        require('targets' in data,'edit the external targets file separately')
        targets = data['targets']
        i = next((i for i,t in enumerate(targets) if t['id']==name),None)
        require(i is not None,'unknown target ID')
        if action=='update':
            require('goal_center_map' in targets[i],'preserve surveyed station coordinates')
            targets[i]['goal_center_map'] = pose
            target_center(None,targets[i])
        elif action=='remove':
            targets.pop(i)
        else:
            j = i+{'earlier':-1,'later':1}[action]
            require(0<=j<len(targets),'already at boundary')
            targets[i],targets[j] = targets[j],targets[i]
        entries(targets)
    write_json(path,data)


def ranges(path,models,dimensions):
    from vehicle_core.experiments import axis
    from vehicle_core.model import MODELS
    data = project(path)
    require('scan' in data and models and set(models)<=set(MODELS),'choose scan models')
    if 'site_search' in data:
        require(set(models)<=data['site_search']['base_vehicles'].keys(),'missing site vehicle')
    scan = dict(models=models)
    for k in ('length_mm','width_mm','height_mm'):
        raw = dimensions[k]
        require(all(int(v)==v for v in raw),'need whole millimetres')
        scan[k] = [int(v) for v in raw]
        axis(scan[k])
    data['scan'] = scan
    write_json(path,data)


def inputs(path):
    data = project(path)
    source = (path.parent/data['course']).resolve(strict=True)
    settings = read_json(source)
    files = map_assets(settings,source.parent)
    grid = load_grid(files['map_yaml'],files.get('map_image',files.get('map_pgm')))
    return source,settings,grid


def diagnose(path,root,host):
    from vehicle_core.nav_config import PLANNER_PACKAGES,CONTROLLER_PACKAGES
    source,settings,grid = inputs(path)
    host.check_stage((source.parent/settings['usd']).resolve(strict=True))
    require(root.is_absolute() and root.parent.is_dir(),'choose a shared batch directory')
    with tempfile.TemporaryDirectory(dir=root.parent) as folder, socket.socket(socket.AF_UNIX) as sock:
        sock.bind(str(Path(folder)/'io.sock'))
    info = read_json(root.parent/'.mrp-station.json')
    require(abs(time.time()-info['time'])<6 and info['parent']==str(root.parent.resolve())
            and info['ros']=='jazzy','station unavailable or incorrect shared path')
    data = project(path)
    selected = set(['mrp_bringup','nav2_bringup','nav2_collision_monitor'])
    alg = data.get('algorithms')
    navs = [v.get('navigation',settings.get('navigation',{})) for v in data.get('variants',[])]
    if 'scan' in data:
        navs.append(settings.get('navigation',{}))
    selected.update(PLANNER_PACKAGES[p] for p in (alg['planners'] if alg else [n.get('planner','navfn') for n in navs]))
    selected.update(CONTROLLER_PACKAGES[c] for c in (alg['controllers'] if alg else [n.get('controller','dwb') for n in navs]))
    if info['rviz']:
        selected.add('rviz2')
        require(info['display'],'no container display for RViz')
    missing = selected-set(info['packages'])
    require(not missing,'missing packages: '+str(sorted(missing)))
    return f"Kit + map {grid.width}×{grid.height} + socket + Jazzy station OK. RViz: {info['rviz']}. Run Prepare next."


def export_height(path,out,host):
    from vehicle_core.heights import capture
    source,settings,_ = inputs(path)
    usd = (source.parent/settings['usd']).resolve(strict=True)
    host.check_stage(usd)
    profile = capture(host.stage,usd,settings)
    course = out.with_suffix('.course.json')
    bounds = out.with_suffix('.height.json')
    require(out.suffix=='.json' and out.parent==source.parent and not any(p.exists() for p in (course,bounds,out)),
            'choose a new JSON beside the source course')
    data = project(path)
    data['course'] = course.name
    if 'targets_file' in data:
        data['targets_file'] = str((path.parent/data['targets_file']).resolve(strict=True))
    save_new(bounds,profile)
    save_new(course,dict(settings,height_profile=bounds.name))
    save_new(out,data)


def editor(path):
    from base64 import b64encode
    source,settings,grid = inputs(path)
    data = project(path)
    require('targets' in data and not data.get('adaptive_entry') and 'entry_distance_m' not in data,
            'only centre targets can be drawn. Survey machine faces separately.')
    data['course'] = str(source)
    # Blank template slots are filled by ID, never exported as null coordinates.
    data['targets'] = [t for t in data['targets'] if t.get('goal_center_map') != [None,None,None]]
    from vehicle_core.workbench import target_center
    for target in data['targets']:
        target_center(None,target)
    payload = json.dumps([grid.width,grid.height,grid.resolution,grid.origin,
                          b64encode(grid.data).decode(),data],allow_nan=False).replace('<',r'\u003c')
    out = path.with_suffix('.editor.html')
    i = 1
    while out.exists():
        i += 1
        out = path.with_suffix(f'.editor-{i}.html')
    with out.open('x',encoding='utf8') as stream:
        stream.write(MAP.replace('PAYLOAD',payload))
    return out


MAP = """<!doctype html><meta charset=utf-8><title>MRP · 目标编辑</title>
<style>body{background:#132435;color:white;font:16px system-ui}canvas{display:block;max-width:98vw;max-height:80vh;cursor:crosshair}</style>
从中心拖向车头，单位 m。目标 ID <input id="labelId"><button id="undo">撤销新增</button>
<button id="save">下载任务副本</button> <span id="statusText"></span><canvas id="view"></canvas>
<script>
const [w,h,res,o,raw,job]=PAYLOAD, ctx=view.getContext('2d'),n=job.targets.length;
view.width=w;view.height=h;
const img=ctx.createImageData(w,h),d=atob(raw);
for(let i=0;i<w*h;i++){let g=[90,227][d.charCodeAt(i)]??25;
img.data.set([g,g,g,255],4*((h-1-Math.floor(i/w))*w+i%w))}
function redraw(){ctx.putImageData(img,0,0);ctx.strokeStyle='#ce3520';ctx.lineWidth=2;
for(let t of job.targets){if(!t.goal_center_map)continue;
let [a,b,r]=t.goal_center_map,x=(a-o[0])/res,y=h-(b-o[1])/res;
ctx.beginPath();ctx.moveTo(x,y);ctx.lineTo(x+20*Math.cos(r),y-20*Math.sin(r));ctx.stroke();ctx.fillText(t.id,x,y)}}
function point(e){let b=view.getBoundingClientRect();return [(e.clientX-b.left)*w/b.width,(e.clientY-b.top)*h/b.height]}
let start;view.onpointerdown=e=>{start=point(e);view.setPointerCapture(e.pointerId)};
view.onpointerup=e=>{if(!start)return;let [x,y]=start,[u,v]=point(e),id=labelId.value.trim();start=null;
if(!/^[A-Za-z0-9_][A-Za-z0-9_-]*$/.test(id)||job.targets.some(t=>t.id===id)||Math.hypot(v-y,u-x)<2||
d.charCodeAt((h-1-Math.floor(y))*w+Math.floor(x))!==1)return alert('检查 ID、空闲格和拖动距离');
let p=[o[0]+res*x,o[1]+res*(h-y),Math.atan2(y-v,u-x)];job.targets.push({id,goal_center_map:p});
statusText.textContent=p.map(v=>v.toFixed(4)).join(', ');labelId.value='';redraw()};
undo.onclick=()=>{if(job.targets.length>n)job.targets.pop();redraw()};
save.onclick=()=>{if(!job.targets.length)return alert('请先添加目标');let a=document.createElement('a');a.href=URL.createObjectURL(new Blob([JSON.stringify(job,null,2)]));
a.download='targets-project.json';a.click()};redraw()</script>"""
