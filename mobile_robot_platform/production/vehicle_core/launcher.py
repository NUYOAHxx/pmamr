"""Kit-independent launch recipes. Never reuse an output directory or edit a frozen case."""
from pathlib import Path
from uuid import uuid4

from vehicle_core.course import digest, prepare, read_json, require, write_json

PREFS = Path.home()/'.mrp'/'workbench.json'


def preferences():
    try:
        data = read_json(PREFS)
        return {k:v for k,v in data.items() if isinstance(v,str)}
    except (OSError, ValueError, AttributeError):
        return {}


def remember(**values):
    PREFS.parent.mkdir(mode=0o700,parents=True,exist_ok=True)
    write_json(PREFS,dict(preferences(),**{k:str(v) for k,v in values.items()}))


def absolute(text):
    path = Path(text.strip()).expanduser()
    require(path.is_absolute(), 'Select an absolute path / 请选择绝对路径')
    return path.resolve()


def destination(parent):
    require(parent.is_absolute() and parent.is_dir(), 'Choose shared runs folder / 选择 station 的共享父目录')
    # Unix socket paths have a strict byte budget; creation itself is exclusive.
    return parent/('r-'+uuid4().hex[:10])


def scene(config):
    data = read_json(config)
    if 'physics' in data:
        config = config.parent/data['run']/'case.json'
        data = read_json(config)
    elif 'course' in data:
        config = config.parent/data['course']
        data = read_json(config)
    require(data.get('usd'), 'Fill in the course USD / 请先填写场景路径')
    return (config.parent/data['usd']).resolve(strict=True)


def prepared_scene(root):
    if (root/'mission.json').is_file():
        leg = read_json(root/'mission.json')['rounds'][0]['run']
        require(leg=='leg0001','Unexpected first mission leg')
        root = root/leg
    if (root/'fleet.json').is_file():
        from vehicle_core.fleet import members
        root = root/next(iter(members(root)))
    elif (root/'batch.json').is_file():
        from vehicle_core.batch import roster
        row = next((r for r in roster(root) if 'rejected' not in r),None)
        require(row,'No eligible trials')
        root = root/row['run']
    return scene(root/('dynamics.json' if (root/'dynamics.json').is_file() else 'case.json'))


def build(mode,config,root,progress=None):
    from vehicle_core.batch import entries, prepare_batch
    from vehicle_core.experiments import choices
    require(config.is_absolute() and config.is_file() and config.suffix=='.json', 'Choose project JSON')
    require(root.is_absolute() and not root.exists(), 'Choose a new output folder')
    signature = digest(config)
    data = read_json(config)
    rows = None
    if mode=='single':
        require('vehicle' in data and 'goal_center_map' in data and not {'comparison','vehicle_model','fleet'} & data.keys(),
                'Single: use a course JSON with start, goal and vehicle / 请选择单点场景配置')
        prepare(config,root)
    elif mode in ('batch','series','screen'):
        require('variants' in data or 'scan' in data, 'Choose comparison JSON / 选择批测项目')
        if mode=='series':
            require('variants' in data and len(choices(data,entries))==1,
                    'Series requires one vehicle/load/algorithm. Use Batch for combinations.')
        rows = prepare_batch(config,root,screen=mode=='screen',progress=progress)
    elif mode=='fleet':
        from vehicle_core.fleet import prepare_fleet
        require(len(data['robots'])==len(data['tasks']) and not any(t.get('after') for t in data['tasks']),
                'Use Mission for task dependencies or multiple rounds')
        prepare_fleet(config,root)
    elif mode=='mission':
        from vehicle_core.mission import prepare_mission
        prepare_mission(config,root)
    elif mode=='physics':
        from isaac_runtime.dynamics import prepare as bench
        bench(config,root)
    else:
        raise ValueError('Unknown test mode')
    require(signature==digest(config),'Project changed during preparation; discard this RUN')
    write_json(root/'workbench.json',dict(mode=mode,source=str(config),sha256=signature))
    return rows


def rerun(previous,root,progress=None):
    from vehicle_core.batch import retry
    from vehicle_core.course import verify_run
    require(previous.is_absolute() and previous.is_dir() and root.is_absolute() and not root.exists(),
            'Choose previous RUN and a new destination')
    if (previous/'batch.json').is_file():
        # Also works for old batches, shortlists and failed-only subsets without a project file.
        return retry(previous,root,repeat_all=True)
    if (previous/'manifest.json').is_file():
        verify_run(previous)
        source = previous/'case.json'
        data = read_json(source)
        require(not {'comparison','fleet'} & data.keys(), 'Choose the parent batch/fleet, not one member')
        prepare(source,root,data)
        return None
    require((previous/'workbench.json').is_file(), 'Legacy fleet/mission: prepare from original JSON once')
    recipe = read_json(previous/'workbench.json')
    config = absolute(recipe['source'])
    require(recipe['mode'] in ('fleet','mission','screen','physics') and digest(config)==recipe['sha256'],
            'Source changed. Review it and prepare a new test / 原配置已变更，请重新准备')
    return build(recipe['mode'],config,root,progress)
