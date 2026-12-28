"""Read-only replay for a registered standard trial. Never execute a run from here."""
from copy import deepcopy
from json import dumps, loads
from vehicle_core import batch, mission
from vehicle_core.course import digest, read_json, require
from evaluation.verify import evaluate


def snapshot(root):
    """Bind immutable input rosters, including the original mutable mission recipe."""
    for name in ('batch.json','fleet.json'):
        if (root/name).is_file():
            return {name:digest(root/name)}
    return {'mission':read_json(root/'mission.json'),'first':digest(root/'leg0001/manifest.json')}


def clean(folder):
    require(folder.is_dir() and not folder.is_symlink() and not any(p.is_symlink() for p in folder.iterdir()),
            f'{folder.name} 缺少目录或含符号链接')
    require(not (folder/'halt.json').exists(),f'{folder.name} 已中止')


def replay(folder):
    clean(folder)
    saved=read_json(folder/'evaluation.json')
    require(saved.get('status')=='passed',f'{folder.name} 未通过验收')
    result=evaluate(folder)
    require(result.get('status')=='passed',f"{folder.name} 复核失败 · {result.get('reason') or '检查原始轨迹'}")
    require(saved==loads(dumps(result,allow_nan=False)),f'{folder.name} 验收记录与原始证据不一致')
    return saved


def patrol(root, original):
    """Replay the ordered single-robot legs without advancing or mutating mission state."""
    state=read_json(root/'mission.json')
    base=deepcopy(original['mission'])
    tasks=[t['id'] for t in base['tasks']]
    require(state['assets']==base['assets'] and state['course']==base['course'],'巡回场景版本不匹配')
    require(len(tasks)==6 and state['done']==tasks==read_json(root/'complete.json')['done']
            and len(state['rounds'])==6 and state['tasks']==base['tasks'],'巡回六段未全部完成或顺序不符')
    robot,=base['robots']
    base.update(done=[],rounds=[])
    for i,(leg,task) in enumerate(zip(state['rounds'],tasks, strict=True),1):
        folder=root/f'leg{i:04d}'
        clean(folder)
        if i==1:
            require(digest(folder/'manifest.json')==original['first'],'巡回首段输入已改变')
        require(leg['jobs']=={robot:task} and digest(folder/'evaluation.json')==leg['evaluation_sha256'],
                f'第 {i} 段任务或证据不匹配')
        base['rounds'].append({k:leg[k] for k in ('run','jobs','starts')})
        mission.verify_leg(root,base)
        case=read_json(folder/'case.json')
        require(case['vehicle']==base['robots'][robot]['vehicle'] and
                case['navigation']==base['robots'][robot]['navigation'],'巡回车辆或导航策略已改变')
        proof=replay(folder)
        base['done'].append(task)
        base['robots'][robot]['start_center_map']=proof['final_center_map']
    require(state['robots']==base['robots'],'巡回结束位姿与验收记录不一致')
    return 6


def verify(root, scenario, original):
    clean(root)
    if scenario=='patrol':
        return patrol(root,original)
    require(snapshot(root)==original,'试验清单已改变，请重新准备')
    if scenario in ('chassis','physical','docking'):
        count=12 if scenario=='docking' else 4
        for i in range(1,count+1):
            clean(root/f'r{i:05d}')
        rows=batch.roster(root)
        require(len(rows)==count and all('rejected' not in row for row in rows),'批次缺少标准试验')
        import csv
        with (root/'results.csv').open(encoding='utf-8-sig', newline='') as stream:
            exported=list(csv.DictReader(stream))
        require(len(exported)==len(rows),'批次结果表缺少记录')
        for row,entry in zip(rows,exported, strict=True):
            require(entry['status']=='passed' and all(entry[k]==row[k] for k in ('run','model','target','variant')),
                    f"{row['run']} 批次明细与原始清单不符")
            folder=root/row['run']
            require(batch.completed(folder,row),f"{row['run']} 缺少完成回执")
            replay(folder)
        return count
    for name in ('robot01','robot02'):
        clean(root/name)
    proof=replay(root)
    robots=proof['robots']
    require(set(robots)=={'robot01','robot02'},'车队成员不符')
    visits=0
    for name,result in robots.items():
        expect=read_json(root/name/'case.json')['fleet']['patrol']
        require([(v['target'],v['cycle']) for v in result['visits'] if v['status']=='passed']==
                [(v['comparison']['target']['id'],v['comparison']['repeat']) for v in expect],
                f'{name} 实测到站与计划不符')
        visits+=len(expect)
    return visits
