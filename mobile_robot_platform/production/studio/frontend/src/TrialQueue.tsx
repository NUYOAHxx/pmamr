import { useEffect, useState, useRef } from 'react'
import { ArrowDown, ArrowUp, Plus, X } from 'lucide-react'
import { api, labels, message, type Run } from './api'
import './trialQueue.css'

export const runnable = (r: Run) =>
  r.source === 0 && ['single', 'batch', 'fleet', 'mission', 'physics', 'supplier'].includes(r.kind)
type Snapshot = { ids: string[]; revision: number; phase: string; note: string; chain: boolean }
export function useTrialQueue() {
  const [state, update] = useState<Snapshot>({ ids: [], revision: -1, phase: 'idle', note: '', chain: false })
  const [offline, connection] = useState('')
  const [problem, warn] = useState('')
  const [saving, wait] = useState(false)
  const writing = useRef(false)
  function receive(next: Snapshot) {
    update((old) => (next.revision >= old.revision ? next : old))
  }
  async function sync(signal?: AbortSignal) {
    try {
      const next = await api<Snapshot>('trial-queue', undefined, signal)
      if (!signal?.aborted) {
        receive(next)
        connection('')
      }
    } catch (e) {
      if (!signal?.aborted) connection(message(e))
    }
  }
  useEffect(() => {
    const c = new AbortController()
    void sync(c.signal)
    const id = setInterval(() => void sync(c.signal), 2500)
    return () => {
      clearInterval(id)
      c.abort()
    }
  }, [])
  async function setIds(ids: string[] | null) {
    if (writing.current) return
    writing.current = true
    wait(true)
    warn('')
    try {
      receive(await api<Snapshot>('trial-queue', { ids, revision: state.revision }))
    } catch (e) {
      warn(message(e))
      await sync()
    } finally {
      writing.current = false
      wait(false)
    }
  }
  const running = ['watching', 'evaluating', 'mounting'].includes(state.phase)
  return {
    ...state,
    setIds,
    sync,
    problem: offline || problem,
    saving,
    running,
    locked: !!offline || running || saving || state.revision < 0,
  }
}
export type Queue = ReturnType<typeof useTrialQueue>

export default function TrialQueue({
  queue: { ids, setIds, problem, running, locked, saving, note, phase },
  run,
  history,
}: {
  queue: Queue
  run: (id: string) => void
  history: (id: string) => void
}) {
  const [items, setItems] = useState<Run[]>([])
  const [error, warn] = useState('')
  const [version, refresh] = useState(0)
  const [loading, wait] = useState(true)
  const [query, search] = useState('')
  useEffect(() => {
    const ctrl = new AbortController()
    wait(true)
    warn('')
    api<Run[]>('runs', undefined, ctrl.signal)
      .then((rows) => {
        if (!ctrl.signal.aborted) setItems(rows.filter(runnable))
      })
      .catch((e) => {
        if (!ctrl.signal.aborted) warn(message(e))
      })
      .finally(() => {
        if (!ctrl.signal.aborted) wait(false)
      })
    return () => ctrl.abort()
  }, [version, phase])
  const records = new Map(items.map((r) => [r.id, r]))
  const ready = items.filter(
    (r) =>
      r.status === 'prepared' &&
      !ids.includes(r.id) &&
      `${r.id} ${labels[r.kind] || r.kind}`.toLowerCase().includes(query.trim().toLowerCase()),
  )
  function move(i: number, d: number) {
    const next = [...ids]
    next.splice(i + d, 0, ...next.splice(i, 1))
    setIds(next)
  }
  return (
    <section className="trialQueue">
      <div className="card padded">
        <div className="bar">
          <h3>可加入的试验 · {ready.length}</h3>
          <button disabled={loading} onClick={() => refresh((v) => v + 1)}>
            刷新
          </button>
        </div>
        <input
          type="search"
          aria-label="搜索待运行试验"
          placeholder="按编号或试验类型搜索"
          value={query}
          onChange={(e) => search(e.target.value)}
        />
        {error && (
          <p role="alert" className="alert">
            {error}
          </p>
        )}
        {loading ? (
          <p>正在读取试验…</p>
        ) : (
          !ready.length &&
          !error && (
            <p>{query ? '没有匹配的待运行试验。' : '暂无其他已准备的试验。可从「试验与选型」准备新试验。'}</p>
          )
        )}
        <ul>
          {ready.map((r) => (
            <li key={r.id}>
              <div>
                <strong>{r.id}</strong>
                <small>
                  {labels[r.kind]} · {new Date(r.mtime * 1000).toLocaleString()}
                </small>
              </div>
              <button disabled={locked || loading || !!error} onClick={() => setIds([...ids, r.id])}>
                <Plus />
                加入
              </button>
            </li>
          ))}
        </ul>
      </div>
      <div className="card padded">
        <div className="bar">
          <h3>执行顺序 · {ids.length}</h3>
          <button
            className="primary"
            disabled={loading || !!error || records.get(ids[0])?.status !== 'prepared'}
            onClick={() => run(ids[0])}
          >
            前往仿真运行
          </button>
        </div>
        {problem && (
          <p className="alert" role="alert">
            {problem}
          </p>
        )}
        {note && <p role="status">{note}</p>}
        {running && (
          <button disabled={saving} onClick={() => setIds(null)}>
            停止后台接续
          </button>
        )}
        <p>按顺序选择试验，首项需手动挂载。可在仿真运行页开启通过后自动挂载下一项，每次启动仍需确认。</p>
        {ids.length > 0 && !loading && !error && records.get(ids[0])?.status !== 'prepared' && (
          <p className="alert">首项已使用或不可用，请先检查并移出队列。</p>
        )}
        <ol>
          {ids.map((id, i) => {
            const r = records.get(id)
            return (
              <li key={id}>
                <b>{i + 1}</b>
                <div>
                  <strong>{id}</strong>
                  <small>
                    {r
                      ? `${labels[r.kind]} · ${labels[r.status] || r.status}`
                      : loading || error
                        ? '待核对'
                        : '记录不可用'}
                  </small>
                </div>
                <div className="actions">
                  {r && r.status !== 'prepared' && <button onClick={() => history(id)}>记录</button>}
                  <button aria-label={`上移 ${id}`} disabled={locked || !i} onClick={() => move(i, -1)}>
                    <ArrowUp />
                  </button>
                  <button
                    aria-label={`下移 ${id}`}
                    disabled={locked || i === ids.length - 1}
                    onClick={() => move(i, 1)}
                  >
                    <ArrowDown />
                  </button>
                  <button
                    disabled={locked}
                    aria-label={`移出 ${id}`}
                    onClick={() => setIds(ids.filter((v) => v !== id))}
                  >
                    <X />
                  </button>
                </div>
              </li>
            )
          })}
        </ol>
        <p>队列由 Studio 后台保存，关闭页面后继续跟踪。停止接续不会中止已发出的指令或删除记录。</p>
      </div>
    </section>
  )
}
