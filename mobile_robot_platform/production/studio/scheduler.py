"""Durable trial order and a one-shot, acknowledged play -> setup handoff."""
from contextlib import closing
import json
from pathlib import Path
import sqlite3
from time import time

from fastapi import HTTPException

from .history import read_run


class Scheduler:
    def __init__(self, store):
        self.store = store
        self.key = str(store.runs)
        with closing(sqlite3.connect(store.db)) as db, db:
            db.execute('CREATE TABLE IF NOT EXISTS trial_queue (root TEXT PRIMARY KEY, rev INTEGER, body TEXT)')
            db.execute('INSERT OR IGNORE INTO trial_queue VALUES (?,0,?)',
                       (self.key, json.dumps(dict(ids=[], phase='idle', note='', chain=False))))

    def get(self):
        with closing(sqlite3.connect(self.store.db)) as db:
            rev, body = db.execute('SELECT rev,body FROM trial_queue WHERE root=?', (self.key,)).fetchone()
        return dict(json.loads(body), revision=rev)

    def save(self, state, **changes):
        body = dict(state, **changes, updated=time())
        rev = body.pop('revision')
        with closing(sqlite3.connect(self.store.db)) as db, db:
            if not db.execute('UPDATE trial_queue SET rev=rev+1, body=? WHERE root=? AND rev=?',
                              (json.dumps(body), self.key, rev)).rowcount:
                raise HTTPException(409, '队列已更新，请核对后重试')
        return dict(body, revision=rev + 1)

    def record(self, name):
        if not name or name.startswith('.') or Path(name).name != name:
            raise ValueError('无效试验编号')
        return read_run(self.store.runs / name)

    def edit(self, rev, ids):
        state = self.get()
        if state['revision'] != rev:
            raise HTTPException(409, '队列已更新，请核对后重试')
        if ids is None:
            return self.pause(state, '已停止后台接续，已发出的指令仍可能完成')
        if state['phase'] in ('watching', 'evaluating', 'mounting'):
            raise HTTPException(409, '请先停止后台接续再调整队列')
        if len(set(ids)) != len(ids):
            raise ValueError('队列存在重复试验')
        for name in set(ids) - set(state['ids']):
            row = self.record(name)
            if row['status'] != 'prepared' or row['kind'] not in ('single','batch','fleet','mission','physics','supplier'):
                raise ValueError('仅可加入已准备的本地试验')
        return self.save(state, ids=ids, phase='idle', note='', chain=False)

    def pause(self, state, note):
        return self.save(state, phase='paused', chain=False, note=note)

    def acknowledge(self, state, command, result):
        if state['ids'][:1] != [command.run]:
            return
        if command.action == 'abort':
            self.pause(state, '试验已中止，接续暂停')
        elif command.action == 'play' and result.get('controlled') and result.get('started') and result.get('run') == command.run:
            self.save(state, phase='watching', chain=command.chain, session=result.get('session'),
                      note='后台跟踪中 · 通过后挂载下一项' if command.chain else '后台跟踪中 · 通过后移出首项')

    def tick(self, status, submit):
        state = self.get()
        phase, ids = state['phase'], state['ids']
        if phase not in ('watching', 'evaluating', 'mounting') or not ids:
            return
        try:
            kit = status()
            if kit.get('operation') and phase == 'mounting' and kit['operation']['run'] == ids[0]:
                return
            if not kit.get('online') or state.get('session') != kit.get('session'):
                return self.pause(state, '引擎离线或会话变化，请人工核对')
            if kit.get('diagnosis') or kit.get('load_error'):
                return self.pause(state, kit.get('load_error') or '引擎报告异常')
            if phase == 'mounting':
                if kit.get('pending') == ids[0] and time() - state['updated'] < 86400:
                    return
                if kit.get('controlled') and kit.get('run') == ids[0] and not kit.get('started'):
                    return self.save(state, phase='ready', note='已挂载下一项，请确认启动')
                return self.pause(state, '未确认挂载结果，请检查引擎，后台不会重发')
            if kit.get('run') != ids[0] or kit.get('pending') or kit.get('loading'):
                return self.pause(state, '当前引擎任务发生变化')
            if kit.get('controlled') and kit.get('started'):
                return
            if kit.get('busy') or kit.get('controlled') or kit.get('timeline') != 'stopped':
                return self.pause(state, '引擎尚未释放，请核对任务')
            outcome = self.record(ids[0])['status']
            if outcome in ('pending', 'running', 'incomplete'):
                if phase != 'evaluating':
                    return self.save(state, phase='evaluating', note='等待最终验收记录')
                if time() - state['updated'] < 600:
                    return
            if outcome != 'passed':
                return self.pause(state, '首项未取得通过结论，请核对记录')
            if not state['chain'] or len(ids) == 1:
                return self.save(state, ids=ids[1:], phase='idle', chain=False,
                                 note='队列完成' if len(ids) == 1 else '首项通过，请手动挂载下一项')
            if not kit.get('auto_ros') or self.record(ids[1])['status'] != 'prepared':
                return self.pause(state, '下一项不可挂载，请核对记录和引擎')
            # Commit the handoff BEFORE submitting it. A crash here must never replay setup.
            state = self.save(state, ids=ids[1:], phase='mounting', chain=False, note='后台正在挂载下一项')
            submit(ids[1], kit['token'])
        except Exception as exc:
            self.pause(state, str(getattr(exc, 'detail', exc))[:240] or '后台调度暂停')
