"""Acceptance rounds persist separately from editable projects and simulator evidence."""
from contextlib import closing
from datetime import datetime, timezone
import json
import sqlite3
from threading import Lock
from typing import Literal
from uuid import uuid4

from pydantic import BaseModel, Field

from evaluation.acceptance import snapshot, verify
from evaluation.standard_motion import run as motion
from vehicle_core.course import require
from .history import read_run
from .preflight import inspect_run
from .validation import prepare, validation_map
from .projects import FAB, SITE

SCENARIOS = ('chassis','physical','docking','patrol','async','shared','traffic')
CHECKS = (
    ('启动与挂载','断开导航服务时禁止挂载。恢复连接后挂载，确认时间线保持停止，手动启动后才运动。'),
    ('四底盘导航','核对四种底盘的轮数、转向、轮速和实测停车位置。'),
    ('全向行驶','在直道、弯道和绕障段对照策略请求与实测运动，确认直路恢复车头朝前。'),
    ('双舵轮对舵','检查对舵期间驱动速度、对正后起步和末端纠偏。'),
    ('连续巡回','核对六段巡回相邻段的实测终点和起点，确认未复位。'),
    ('异步调度','一车结束或换站时，确认另一车可以独立行驶。'),
    ('共享工位与退让','检查预约释放、临时停车和恢复原目标。未触发退让时另做阻塞试验。'),
    ('安全净距','核对最小净距及碰撞证据，另用空间不足的目标验证预检拒绝。'),
    ('重复精停','逐趟检查 12 次切入、停稳、位置误差、航向误差与退出结果。'),
    ('场景配准','使用场景副本核对锚点与地图，准备后修改副本，确认旧输入无法挂载。'),
    ('厂商实车模型','选择已登记原车文件，核对关节映射、车头、实测位姿、轮速和停轮保护。'),
    ('长时间运行','记录批次耗时和实时率，检查目标间暂停、继续、失败重测和原记录保留。'),
    ('断线与中止','在挂载和运行中分别断开再恢复连接，确认不重复启动，记录一次人工中止。'),
    ('结果一致性','核对轨迹、各车验收与页面数量。缺少关键证据时不得显示验收通过。'),
    ('资源释放','多轮启动、结束与中止后检查进程、显存、内存、句柄、通信与场景层。'),
)


class Note(BaseModel):
    index: int = Field(ge=0,lt=len(CHECKS))
    status: Literal['passed','failed','pending']
    evidence: str = Field(max_length=600)


def now():
    return datetime.now(timezone.utc).isoformat(timespec='seconds')


def mount(app, store):
    preparing=Lock()
    def connect():
        return sqlite3.connect(store.db,timeout=10)

    with closing(connect()) as db,db:
        db.execute('CREATE TABLE IF NOT EXISTS acceptance_rounds (id TEXT PRIMARY KEY, created TEXT, checks TEXT)')
        db.execute('CREATE TABLE IF NOT EXISTS acceptance_runs (id TEXT PRIMARY KEY, group_id TEXT, scenario TEXT, inputs TEXT, packages TEXT)')
        db.execute('CREATE TABLE IF NOT EXISTS acceptance_notes (group_id TEXT, item INTEGER, status TEXT, evidence TEXT, modified TEXT, PRIMARY KEY(group_id,item))')

    @app.post('/api/acceptance')
    def create():
        key=uuid4().hex
        with closing(connect()) as db,db:
            scene = 'fab_map_true' if validation_map(store) == SITE else 'synthetic'
            db.execute('INSERT INTO acceptance_rounds VALUES (?,?,?)',(key,now(),json.dumps(dict(motion(), scene=scene))))
        return {'id':key}

    @app.get('/api/acceptance')
    def rounds():
        with closing(connect()) as db:
            return [dict(id=k,created=t) for k,t in db.execute('SELECT id,created FROM acceptance_rounds ORDER BY rowid DESC')]

    def check(db,key):
        row=db.execute('SELECT created,checks FROM acceptance_rounds WHERE id=?',(key,)).fetchone()
        require(row,'找不到验收轮次')
        return row

    @app.post('/api/acceptance/{key}/note')
    def record(key:str,note:Note):
        require(note.status=='pending' or note.evidence.strip(),'请填写试验编号和观察依据')
        with closing(connect()) as db,db:
            check(db,key)
            db.execute('INSERT OR REPLACE INTO acceptance_notes VALUES (?,?,?,?,?)',
                       (key,note.index,note.status,note.evidence.strip(),now()))
        return {'saved':True}

    @app.post('/api/acceptance/{key}/prepare/{scenario}')
    def generate(key:str,scenario:str):
        require(scenario in (*SCENARIOS,'all'),'未知标准试验')
        with preparing, closing(connect()) as db:
            _, saved = check(db,key)
            # Rounds predating this field are always synthetic.
            scene = SITE if json.loads(saved).get('scene') == 'fab_map_true' else FAB
            for kind in SCENARIOS if scenario=='all' else [scenario]:
                if scenario=='all' and db.execute('SELECT 1 FROM acceptance_runs WHERE group_id=? AND scenario=?',
                                                 (key,kind)).fetchone():
                    continue
                name=prepare(store,kind,scene=scene)
                root=store.runs/name
                inputs=snapshot(root)
                with db:
                    db.execute('INSERT INTO acceptance_runs VALUES (?,?,?,?,?)',
                               (name,key,kind,json.dumps(inputs),json.dumps(inspect_run(store.runs,name)['packages'])))
        return {'id':key}

    def latest(db, key):
        return list(db.execute("""
            SELECT id,scenario,inputs,packages FROM acceptance_runs
            WHERE rowid IN (SELECT MAX(rowid) FROM acceptance_runs WHERE group_id=? GROUP BY scenario)
            ORDER BY rowid DESC
        """, (key,)))

    @app.get('/api/acceptance/{key}')
    def detail(key:str, audit:bool=False):
        with closing(connect()) as db:
            db.execute('BEGIN')
            created,checks=check(db,key)
            notes={i:dict(status=s,evidence=e,modified=t) for i,s,e,t in db.execute(
                'SELECT item,status,evidence,modified FROM acceptance_notes WHERE group_id=?',(key,))}
            runs=latest(db,key)
            current_ids={r[0] for r in runs}
            history=[dict(name=name,scenario=kind) for name,kind in db.execute(
                'SELECT id,scenario FROM acceptance_runs WHERE group_id=? ORDER BY rowid DESC',(key,))
                if name not in current_ids]
        manual=[dict(title=title,step=step,**notes.get(i,dict(status='pending',evidence='')))
                for i,(title,step) in enumerate(CHECKS)]
        current={}
        for name,kind,inputs,packages in runs:
            row=current[kind]=dict(name=name,scenario=kind,packages=json.loads(packages),status='invalid')
            try:
                root=store.runs/name
                require(root.parent==store.runs and not root.is_symlink(),'无效试验目录')
                record=read_run(root)
                status=record['status']
                row['state']=status
                if status=='prepared':
                    if audit:
                        require(snapshot(root)==json.loads(inputs),'输入清单已改变')
                        inspect_run(store.runs,name)
                    row['status']='prepared'
                elif status in ('passed','recorded'):
                    if audit:
                        row['count']=verify(root,kind,json.loads(inputs))
                    row['status']='passed' if audit else 'unchecked'
                else:
                    row['status']=status
                    row['reason']=record['metrics'].get('中止原因') or next(
                        (v['reason'] for v in record['rows'] if v['reason']), '')
            except (ValueError,TypeError,ArithmeticError,OSError,AttributeError,KeyError,IndexError,RecursionError) as exc:
                row['reason']=str(exc)[:360] or '证据复核失败'
        if audit:
            with closing(connect()) as db:
                db.execute('BEGIN')
                require(runs==latest(db,key),
                        '复核期间试验已更新，请重新复核')
                fresh={i:dict(status=s,evidence=e,modified=t) for i,s,e,t in db.execute(
                    'SELECT item,status,evidence,modified FROM acceptance_notes WHERE group_id=?',(key,))}
                require(notes==fresh,'人工记录已更新，请重新复核')
        control=json.loads(checks)
        passed=bool(audit and control['passed'] and all(current.get(k,{}).get('status')=='passed' for k in SCENARIOS)
                    and all(n['status']=='passed' for n in manual))
        return dict(id=key,created=created,control=control,manual=manual,runs=current,history=history,
                    audited=now() if audit else None,passed=passed)
