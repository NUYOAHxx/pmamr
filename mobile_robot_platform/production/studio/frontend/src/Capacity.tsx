import { useState, useEffect } from 'react'
import { api, labels, message, download, type Draft } from './api'
import { ChartNoAxesCombined } from 'lucide-react'
import './selection.css'

type Plan = { count: number; routes: { ids: string[] }[] }
type Trial = Plan & { repeat: number; run: string; status: string; reason?: string }
type Study = {
  id: string
  demand: number
  workload: number
  repeats: number
  trials: Trial[]
  groups: {
    count: number
    seconds: number
    clearance: number
    throughput: number
    per_vehicle: number
    waiting: number
    meets: boolean
  }[]
  winner: number | null
  done: boolean
}
type Open = (id: string) => void
export function CapacityResults({ name, run, select }: { name: string; run: Open; select?: Open }) {
  const [data, show] = useState<Study | null>(),
    [err, warn] = useState(''),
    [reload, refresh] = useState(0)
  useEffect(() => {
    const c = new AbortController()
    show(undefined)
    warn('')
    api<Study | null>('capacity/' + encodeURIComponent(name), undefined, c.signal)
      .then((v) => {
        if (!c.signal.aborted) show(v)
      })
      .catch((e) => {
        if (!c.signal.aborted) warn(message(e))
      })
    return () => c.abort()
  }, [name, reload])
  if (err) return <p className="alert">{err}</p>
  if (data === null)
    return (
      <div className="study">
        <p className="studyHint">尚无规模试验结果。准备并运行规模试验后，这里会列出逐站通过与限制。</p>
      </div>
    )
  if (!data) return <p>正在核对关联试验与原始记录…</p>
  return (
    <div className="study">
      <div className="bar">
        <h3>
          <ChartNoAxesCombined />
          车队规模对比
        </h3>
        <button onClick={() => refresh(reload + 1)}>刷新并复核</button>
      </div>
      <p>
        每次 {data.workload} 次工位访问 · 每组 {data.repeats} 次 ·{' '}
        {data.demand ? '目标 ' + data.demand + ' 次/小时' : '比较最高访问效率'}
      </p>
      <div className="studyVerdict">
        {!data.done
          ? '还有试验未完成，暂不推荐'
          : data.trials.some((t) => t.status === 'invalid')
            ? '有试验未通过证据复核，暂不推荐'
            : data.winner
              ? '推荐 ' +
                data.winner +
                ' 辆 · ' +
                (data.demand ? '达到目标的最小合格规模' : '最慢一次的访问效率最高')
              : '没有达到要求的合格方案'}
      </div>
      {data.groups.length > 0 && (
        <div className="studyScroll">
          <table>
            <thead>
              <tr>
                {['车辆', '访问/小时', '每车/小时', '耗时 s', '净距下界 mm', '让行合计 s'].map((k) => (
                  <th key={k}>{k}</th>
                ))}
              </tr>
            </thead>
            <tbody>
              {data.groups.map((v) => (
                <tr key={v.count}>
                  <th>{v.count} 辆</th>
                  <td>
                    {v.throughput.toFixed(1)} {v.meets ? '' : '未达标'}
                  </td>
                  <td>{v.per_vehicle.toFixed(1)}</td>
                  <td>{v.seconds.toFixed(1)}</td>
                  <td>{v.clearance.toFixed(1)}</td>
                  <td>{v.waiting.toFixed(1)}</td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>
      )}
      <small>
        仅汇总全部重复均验收通过的组。按最慢一次折算访问效率，耗时与让行时间取中位数。计时包含回程，回起点不计入访问次数。
      </small>
      {data.trials.map((t) => (
        <div key={t.run} className="trialLine">
          <b>
            {t.count} 辆 · 第 {t.repeat} 次
          </b>
          <span>{t.run}</span>
          <span>{labels[t.status] || t.status}</span>
          {t.status === 'prepared' ? (
            <button onClick={() => run(t.run)}>前往运行</button>
          ) : select && t.run !== name ? (
            <button onClick={() => select(t.run)}>查看记录</button>
          ) : null}
          {t.reason && <small>{t.reason}</small>}
        </div>
      ))}
      <button
        onClick={() => download(new Blob([JSON.stringify(data, null, 2)]), 'fleet-' + data.id + '.json')}
      >
        导出规模对比数据
      </button>
    </div>
  )
}
export function Capacity({ draft, run }: { draft: Draft; run: Open }) {
  const limit = Math.min(draft.fleet_plan?.jobs.length ?? 0, draft.stops?.length ?? 0)
  const [minimum, low] = useState(2),
    [maximum, high] = useState(limit),
    [cycles, loop] = useState(1),
    [repeats, times] = useState(1),
    [demand, target] = useState(0)
  const [preview, plans] = useState<Plan[]>(),
    [name, created] = useState(''),
    [err, warn] = useState(''),
    [busy, wait] = useState(false)
  const opts = [
    ['最少车辆', minimum, low, 2, limit - 1],
    ['最多车辆', maximum, high, 3, limit],
    ['工位循环', cycles, loop, 1, 10],
    ['每组重复', repeats, times, 1, 3],
    ['目标访问次数 / 小时', demand, target, 0, 100000],
  ] as const
  const invalid =
    minimum >= maximum || opts.some(([, n, , min, max]) => n < min || n > max || !Number.isInteger(n))
  async function generate(check: boolean) {
    wait(true)
    warn('')
    const body = { draft, minimum, maximum, cycles, repeats, demand }
    try {
      if (check) plans(await api<Plan[]>('capacity', body))
      else created(await api<string>('capacity?preview=false', body))
    } catch (e) {
      warn(message(e))
    } finally {
      wait(false)
    }
  }
  return (
    <details className="flowExtra">
      <summary>车队规模试验 · 比较不同车辆数量</summary>
      {limit < 3 ? (
        <p>请在场景中布置至少 3 辆车和 3 个工位，才能比较 2 辆与 3 辆以上的方案。</p>
      ) : (
        <>
          <p>
            每组选前 N
            辆车，保留各自车型、起点和导航策略。按工位列表轮流分配，每圈返回起点。沿用交通区和退让位，原任务路线保持不变。
          </p>
          <fieldset disabled={busy} className="studyOptions">
            {opts.map(([label, n, set, min, max]) => (
              <label key={label}>
                {label}
                <input
                  type="number"
                  value={n}
                  min={min}
                  max={max}
                  onChange={(e) => {
                    set(+e.target.value)
                    plans(undefined)
                    created('')
                    warn('')
                  }}
                />
              </label>
            ))}
          </fieldset>
          <p>
            {invalid
              ? '请核对范围，最少车辆须小于最多车辆。'
              : '共 ' +
                (maximum - minimum + 1) * repeats +
                ' 场独立试验，每次访问 ' +
                cycles * (draft.stops?.length ?? 0) +
                ' 个工位（含重复）。'}
            目标为 0 时比较效率。
          </p>
          {!name && (
            <button disabled={busy || invalid} onClick={() => generate(true)}>
              预检并查看任务分配
            </button>
          )}
          {preview && !name && (
            <>
              <div className="study">
                {preview.map((p) => (
                  <div key={p.count}>
                    <b>{p.count} 辆方案</b>
                    {p.routes.map((r, i) => (
                      <small key={i}>
                        车 {i + 1}　{r.ids.join(' → ')} → 起点
                      </small>
                    ))}
                  </div>
                ))}
              </div>
              <button disabled={busy || invalid} className="primary" onClick={() => generate(false)}>
                准备全部规模试验
              </button>
            </>
          )}
          {busy && <p>正在逐组检查车辆和路线…</p>}
          {err && <p className="alert">{err}</p>}
          {name && (
            <>
              <p>已生成独立试验。每场分别确认启动，在结果分析中选择任意一场可继续下一场。</p>
              <CapacityResults name={name} run={run} />
            </>
          )}
        </>
      )}
    </details>
  )
}
