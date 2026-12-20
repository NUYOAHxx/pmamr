"""Persist related RUN identifiers. All trials use the ordinary fleet execution path."""
from contextlib import closing
import json
import sqlite3
from uuid import uuid4

from pydantic import BaseModel, ConfigDict, Field
from vehicle_core import course, launcher
from vehicle_core.experiments import capacity_cases
from evaluation.capacity import compare, measure
from .advanced import Fleet
from .projects import Draft
from .history import read_run


class Study(BaseModel):
    model_config = ConfigDict(extra='forbid', allow_inf_nan=False)
    draft: Draft
    minimum: int = Field(ge=2,le=8)
    maximum: int = Field(ge=3,le=9)
    cycles: int = Field(ge=1,le=10)
    repeats: int = Field(ge=1,le=3)
    demand: float = Field(ge=0,le=100000)

    def plans(self):
        d = self.draft
        p = d.fleet_plan
        course.require(d.mode=='fleet' and p and not p.supply,'请选择普通车队，不支持补料流程')
        for row in capacity_cases([s.id for s in d.stops],len(p.jobs),self.minimum,self.maximum,self.cycles):
            n=row['count']
            fleet=p.model_dump()
            fleet.update(jobs=p.jobs[:n],profiles=p.profiles[:n] if p.profiles else None,
                         routes=row['routes'],dispatch='async',standby=None)
            jobs=[dict(start=j[:3],goal=j[3:6],priority=j[6]) for j in p.jobs[:n]]
            yield row,Fleet(draft={**d.model_dump(),'fleet_plan':fleet},jobs=jobs,zones=p.zones,auto=p.auto)


def mount(app,store):
    with closing(sqlite3.connect(store.db)) as db,db:
        db.execute('CREATE TABLE IF NOT EXISTS studies (id TEXT PRIMARY KEY, data TEXT)')
        db.execute('CREATE TABLE IF NOT EXISTS study_runs (run TEXT PRIMARY KEY, study TEXT)')

    @app.post('/api/capacity')
    def prepare(spec: Study, preview: bool=True):
        plans=list(spec.plans())
        for row,plan in plans:
            try:
                plan.check(store)
            except (ValueError,OSError) as exc:
                raise ValueError(f"{row['count']} 辆方案：{exc}") from exc
        if preview:
            return [r for r,_ in plans]
        study=dict(id=uuid4().hex, name=spec.draft.name, cycles=spec.cycles,
                   repeats=spec.repeats,demand=spec.demand,workload=spec.cycles*len(spec.draft.stops),trials=[])
        for row,plan in plans:
            for i in range(spec.repeats):
                root=launcher.destination(store.runs)
                plan.prepare(store,root)
                study['trials'].append(dict(row,repeat=i+1,run=root.name,manifest=course.digest(root/'fleet.json')))
        with closing(sqlite3.connect(store.db)) as db,db:
            db.execute('INSERT INTO studies VALUES (?,?)',(study['id'],json.dumps(study)))
            db.executemany('INSERT INTO study_runs VALUES (?,?)',[(r['run'],study['id']) for r in study['trials']])
        return study['trials'][0]['run']

    @app.get('/api/capacity/{name}')
    def review(name:str):
        with closing(sqlite3.connect(store.db)) as db:
            item=db.execute('SELECT data FROM studies JOIN study_runs ON studies.id=study_runs.study WHERE run=?',(name,)).fetchone()
        if not item:
            return None
        study=json.loads(item[0])
        for row in study['trials']:
            root=store.runs/row['run']
            try:
                course.require(root.parent==store.runs and not root.is_symlink(),'无效试验路径')
                row['status']=read_run(root)['status']
                if row['status']=='passed':
                    row.update(measure(root,row,study['cycles']))
            except (TypeError,ValueError,KeyError,OSError,IndexError,ArithmeticError,AttributeError) as exc:
                row.update(status='invalid',reason=str(exc)[:240])
        return dict(study,**compare(study['trials'],study['workload'],study['repeats'],study['demand']))
