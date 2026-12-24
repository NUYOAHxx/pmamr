import Sensitivity from './Sensitivity'
import TrialAudit from './TrialAudit'
import { confirmAction } from './confirmAction'
import { CapacityResults } from './Capacity'
import { Diagnosis, type FocusPoint } from './Diagnosis'
import { Bench } from './Advanced'
import Replay from './Replay'
import RunComparison from './RunComparison'
import { Component, type ReactNode, useMemo, useEffect, useState } from 'react'
import { BarChart3, FolderClock, Loader2, RefreshCw, Trash2 } from 'lucide-react'
import { api, labels, models, message, type Run, type RecordData } from './api'

class ReplayGuard extends Component<{ children: ReactNode }, { failed: boolean }> {
  state = { failed: false }
  static getDerivedStateFromError() {
    return { failed: true }
  }
  render() {
    return this.state.failed ? (
      <p className="alert">回放载入失败，记录仍可查看。请刷新或选择其他记录。</p>
    ) : (
      this.props.children
    )
  }
}
function AnalysisPanel({
  active,
  data,
  focus,
  base,
  pin,
}: {
  focus?: FocusPoint
  active: string
  data: RecordData
  base?: RecordData
  pin: (v?: RecordData) => void
}) {
  const [opened, expand] = useState(!!base || !!focus)
  useEffect(() => {
    if (focus) expand(true)
  }, [focus])
  return (
    <details open={opened} onToggle={(event) => expand(event.currentTarget.open)}>
      <summary>
        {['single', 'batch', 'fleet'].includes(data.kind) && data.status !== 'prepared'
          ? '轨迹回放、对照与报告'
          : '对照与报告'}
      </summary>
      {opened && (
        <ReplayGuard>
          <Replay focus={focus} path={active} data={data} base={base} pin={pin} />
        </ReplayGuard>
      )}
    </details>
  )
}

const columns = {
  model: '底盘',
  planner: '规划器',
  controller: '控制器',
  target: '目标',
  status: '记录状态',
  position_error_mm: '位置 mm',
  shortest_yaw_error_deg: '偏航 °',
  sim_s: '仿真 s',
  reason: '说明',
  run: '记录',
}
const id = (r: Run) => r.source + '/' + encodeURIComponent(r.id)
async function loadRecord(entry: Run, signal: AbortSignal) {
  const v = await api<RecordData>('runs/' + id(entry), undefined, signal)
  if (!v || !Array.isArray(v.rows) || !v.metrics || !v.counts)
    throw Error('记录格式不兼容，请更新服务或选择其他记录')
  if (v.id !== entry.id || (v.source != null && v.source !== entry.source))
    throw Error('记录与所选试验不一致，请刷新列表。')
  return { ...v, source: entry.source }
}
export default function History({
  initial,
  onRemoved,
  run,
  prepare,
  repeat,
}: {
  initial: string
  onRemoved: (name: string) => void
  run: (id: string) => void
  prepare: () => void
  repeat: (id: string, subset: string, limit?: number, policy?: string) => void
}) {
  const [jump, locate] = useState<{ data: RecordData; point: FocusPoint }>()
  const [query, find] = useState('')
  const [state, filterState] = useState('')
  const [loading, load] = useState(true)
  const policies: Record<string, string> = {
    speed: '效率优先',
    precision: '精度优先',
    clearance: '净距优先',
    balanced: '综合平衡',
  }
  const [policy, setPolicy] = useState('speed')
  const [limit, setLimit] = useState(3)
  const [base, pin] = useState<RecordData>()
  const [runs, list] = useState<Run[]>([]),
    [active, select] = useState(initial ? '0/' + encodeURIComponent(initial) : ''),
    [data, show] = useState<RecordData>(),
    [reload, refresh] = useState(0)
  const ranked = data?.preferences?.[policy] ?? data?.ranking
  const presentation = useMemo(
    () => (data?.preferences ? { ...data, ranking: ranked, policy: policies[policy] } : data),
    [data, policy],
  )
  const [filter, search] = useState(''),
    [status, setStatus] = useState(''),
    [requestedPage, to] = useState(0),
    [err, warn] = useState('')
  const [dropping, drop] = useState('')
  const [notice, tell] = useState('')
  const [checked, setChecked] = useState<string[]>([])
  const [comparison, setComparison] = useState<Run[]>()
  const selected = new Set(checked)
  useEffect(() => {
    const ctrl = new AbortController()
    warn('')
    load(true)
    api<Run[]>('runs', undefined, ctrl.signal)
      .then((rows) => {
        if (ctrl.signal.aborted) return
        list(rows)
        const available = new Set(rows.map(id))
        setChecked((keys) => keys.filter((key) => available.has(key)))
        select((prev) => prev || (rows[0] ? id(rows[0]) : ''))
      })
      .catch((e) => {
        if (!ctrl.signal.aborted) warn(message(e))
      })
      .finally(() => {
        if (!ctrl.signal.aborted) load(false)
      })
    return () => ctrl.abort()
  }, [reload])
  useEffect(() => {
    if (!active || loading) return
    const entry = runs.find((r) => id(r) === active)
    if (!entry) {
      warn('找不到指定的试验，请刷新列表或选择其他记录。')
      return
    }
    const ctrl = new AbortController()
    warn('')
    // Keep the current record visible while refreshing; clear only when switching records.
    show((current) => (current && id(current) === active ? current : undefined))
    loadRecord(entry, ctrl.signal)
      .then((v) => {
        if (!ctrl.signal.aborted) show(v)
      })
      .catch((e) => {
        if (!ctrl.signal.aborted) warn(message(e))
      })
    return () => ctrl.abort()
  }, [active, runs, loading])
  useEffect(() => {
    search('')
    setStatus('')
    to(0)
  }, [active])
  async function remove(entry: Run) {
    if (dropping || entry.source !== 0) return
    if (!(await confirmAction('移除试验记录', `将 ${entry.id} 移到 Studio 数据目录的 trash-runs。场景和模型会保留。`, '移入回收目录', true))) return
    warn('')
    drop(entry.id)
    tell('')
    try {
      const result = await api<{ id: string; trash: string }>('runs/delete', { name: entry.id })
      const left = runs.filter((r) => id(r) !== id(entry))
      list(left)
      setChecked((keys) => keys.filter((key) => key !== id(entry)))
      onRemoved(entry.id)
      pin((current) => current && id(current) === id(entry) ? undefined : current)
      if (id(entry) === active) {
        const seat = Math.max(0, runs.findIndex((r) => id(r) === id(entry)))
        const next = left[Math.min(seat, left.length - 1)]
        select(next ? id(next) : '')
        show(undefined)
      }
      tell('已移入回收目录 · ' + result.trash.split('/').slice(-2).join('/'))
    } catch (e) {
      warn(message(e))
    } finally {
      drop('')
    }
  }
  const visible = runs.filter(
    (r) =>
      (!state || state === r.status) &&
      [r.id, labels[r.kind], labels[r.status]].join(' ').toLowerCase().includes(query.trim().toLowerCase()),
  )
  const problem = data?.rows.find(
    (r) => ['failed', 'invalid', 'halted', 'rejected'].includes(String(r.status)) && r.reason,
  )
  const info =
    data?.kind === 'screen'
      ? '这里只检查几何空间。需在「试验与选型」准备正式批次，再运行仿真。'
      : data?.status === 'prepared'
        ? '试验已准备，尚无运行结果。挂载场景并确认启动后才能获取仿真数据。'
        : data?.status === 'recorded'
          ? '已有运行数据。请查看各项明细，记录本身不代表整体验收通过。'
          : data?.status === 'passed'
            ? '本次记录显示验收通过，可查看指标和轨迹，或下载报告。'
            : data && ['pending', 'running', 'incomplete'].includes(data.status)
              ? '尚无完整结论。请核对运行进度，完成后刷新记录。'
              : '请查看异常原因和记录明细，核对输入后再安排试验。'
  const verdict = !data
    ? { tone: 'idle', title: '' }
    : data.status === 'passed'
      ? { tone: 'ok', title: '验收通过' }
      : ['failed', 'invalid', 'halted', 'rejected'].includes(data.status)
        ? { tone: 'bad', title: '未通过' }
        : data.status === 'prepared'
          ? { tone: 'idle', title: '已准备 · 等待运行' }
          : data.kind === 'screen' && data.status === 'screened'
            ? { tone: 'ok', title: '几何预筛完成' }
            : ['running', 'pending'].includes(data.status)
              ? { tone: 'idle', title: '运行中' }
              : data.status === 'incomplete'
                ? { tone: 'warn', title: '结果不完整' }
                : { tone: 'idle', title: '已记录数据' }
  const bars = data ? Object.entries(data.counts).filter(([, n]) => n > 0) : []
  const tiles = data
    ? [
        ...(data.total > 0 ? [{ k: '记录数', v: String(data.total) }] : []),
        ...(data.total > 1 ? bars.map(([k, n]) => ({ k: labels[k] || k, v: String(n) })) : []),
      ]
    : []
  const only = data?.rows.length === 1 ? data.rows[0] : undefined
  const notes: [string, string][] = data
    ? [
        ...Object.entries(data.metrics)
          .filter(([k]) => k !== '记录数（条）' && !(k === '预筛候选（条）' && data.total > 1 && data.counts.screened))
          .map(([k, v]) => [k, String(v)] as [string, string]),
        ...(only
          ? (
              [
                ['model', only.model ? models[only.model] || only.model : ''],
                ['planner', only.planner ? String(only.planner).toUpperCase() : ''],
                ['controller', only.controller ? String(only.controller).toUpperCase() : ''],
                ['target', only.target],
              ] as const
            )
              .map(([k, v]) => [columns[k], String(v ?? '')] as [string, string])
              .filter(([label, v]) => !!v && !(label in data.metrics))
          : []),
      ]
    : []
  const steps =
    !data || data.source !== 0
      ? []
      : data.status === 'prepared'
        ? ['到「仿真运行」打开场景并挂载本次试验', '确认启动，等待仿真跑完', '回到本页查看验收结果和明细']
        : data.kind === 'screen'
          ? ['回「试验与选型」准备正式批次', '运行仿真', '回到本页对比各方案的验收数据']
          : ['failed', 'invalid', 'halted'].includes(data.status)
            ? ['查看下方异常诊断，确认输入或场景问题', '按原配置新建试验后重新运行']
            : []
  const passedRuns = runs.filter((r) => r.status === 'passed').length
  const problemRuns = runs.filter((r) =>
    ['failed', 'invalid', 'halted', 'rejected'].includes(String(r.status)),
  ).length
  const pendingRuns = runs.length - passedRuns - problemRuns
  const rows =
    data?.rows.filter(
      (r) =>
        (!status || r.status === status) &&
        [models[r.model], ...Object.values(r)].join(' ').toLowerCase().includes(filter.trim().toLowerCase()),
    ) ?? []
  const page = Math.min(requestedPage, Math.max(0, Math.ceil(rows.length / 20) - 1))
  useEffect(() => {
    if (data && page !== requestedPage) to(page)
  }, [data, page, requestedPage])
  return (
    <div className="history">
      <div className="card runPane">
        <div className="bar">
          <h3>
            <FolderClock />
            运行记录 · {runs.length}
          </h3>
          <button disabled={!!dropping || loading} onClick={() => { tell(''); refresh(reload + 1) }}>
            <RefreshCw />
            刷新
          </button>
        </div>
        <div className="runSummary" aria-label="记录概览">
          <span><b>{runs.length}</b><small>全部记录</small></span>
          <span data-tone="ok"><b>{passedRuns}</b><small>已通过</small></span>
          <span data-tone="bad"><b>{problemRuns}</b><small>需处理</small></span>
          <span data-tone="idle"><b>{pendingRuns}</b><small>其他</small></span>
        </div>
        <div className="runFilters">
          <input
            type="search"
            aria-label="搜索试验编号或类型"
            placeholder="搜索试验编号或类型"
            value={query}
            onChange={(e) => find(e.target.value)}
          />
          <select aria-label="记录状态" value={state} onChange={(e) => filterState(e.target.value)}>
            <option value="">全部记录 · {runs.length}</option>
            {[...new Set([...runs.map((r) => r.status), ...(state ? [state] : [])])].map((k) => (
              <option key={k} value={k}>
                {labels[k] || k} · {runs.filter((r) => r.status === k).length}
              </option>
            ))}
          </select>
          {(query || state) && (
            <button
              onClick={() => {
                find('')
                filterState('')
              }}
            >
              清除筛选 · 找到 {visible.length} 条
            </button>
          )}
        </div>
        <div className="runCompareActions">
          <button disabled={loading || !!dropping || checked.length < 2}
            onClick={() => setComparison(runs.filter((r) => selected.has(id(r))))}>
            {checked.length < 2 ? `勾选至少 2 条 · ${checked.length}` : `对比 ${checked.length} 条试验`}
          </button>
          <button className="ghost small" disabled={!checked.length} onClick={() => setChecked([])}>清空</button>
        </div>
        {comparison && <RunComparison runs={comparison} load={loadRecord} close={() => setComparison(undefined)} />}
        <div className="runList">
          {visible.map((r) => (
            <div className={'runRow' + (active === id(r) ? ' chosen' : '')} key={id(r)}>
              <label className="runCompareCheck" title="加入或移出对比">
                <input type="checkbox" aria-label={`对比 ${r.id}（来源 ${r.source}）`}
                  disabled={loading || !!dropping} checked={selected.has(id(r))}
                  onChange={() => setChecked((keys) => keys.includes(id(r))
                    ? keys.filter((key) => key !== id(r)) : [...keys, id(r)])} />
              </label>
              <button
                className="runPick"
                disabled={!!dropping || loading}
                onClick={() => {
                  if (active !== id(r)) {
                    show(undefined)
                    tell('')
                    select(id(r))
                  }
                }}
              >
                <b>{r.id}</b>
                <small>
                  {labels[r.kind] || r.kind} ·{' '}
                  {r.kind === 'screen' && r.status === 'screened' ? '已预筛' : labels[r.status] || r.status}
                </small>
                <small>{new Date(r.mtime * 1000).toLocaleString()}</small>
              </button>
              {r.source === 0 && (
                <button
                  className="ghost small danger runDrop"
                  title="删除记录"
                  aria-label={'删除记录 ' + r.id}
                  disabled={!!dropping || loading}
                  onClick={() => remove(r)}
                >
                  {dropping === r.id ? <Loader2 /> : <Trash2 />}
                </button>
              )}
            </div>
          ))}
          {!loading && !!runs.length && !visible.length && <p>没有匹配记录，请调整筛选。</p>}
        </div>
        {notice && <p className="flowNote runNote">{notice}</p>}
      </div>
      <div className="card recordView">
        {err && <p className="alert">{err}</p>}
        {data ? (
          <>
            <header className="recordHead">
              <div className="recordTitle">
                <h3>
                  <BarChart3 />
                  {data.id}
                </h3>
                <small>
                  {labels[data.kind] || data.kind}　·　{new Date(data.mtime * 1000).toLocaleString()}
                  {data.source !== 0 ? '　·　归档记录' : ''}
                </small>
              </div>
              <div className="recordBarActions">
                {data.kind === 'screen' && (
                  <button className="recordBackBtn" onClick={prepare}>
                    返回试验与选型
                  </button>
                )}
                <span className="tag" data-status={data.status}>
                  {data.kind === 'screen' && data.status === 'screened'
                    ? '已预筛'
                    : labels[data.status] || data.status}
                </span>
                {data.source === 0 && (
                  <button
                    className="ghost small danger"
                    disabled={!!dropping || loading}
                    onClick={() => remove({ source: 0, id: data.id, kind: data.kind, status: data.status, mtime: data.mtime })}
                  >
                    <Trash2 />
                    删除记录
                  </button>
                )}
              </div>
            </header>
            <div className="recordVerdict" data-tone={verdict.tone}>
              <strong>{verdict.title}</strong>
              <p>{info}</p>
              {problem && !data.diagnosis?.issues.length && (
                <p className="alert">
                  {problem.target || problem.run}　{problem.reason}
                </p>
              )}
              {data.source === 0 &&
                data.kind !== 'screen' &&
                ['prepared', 'running', 'pending', 'incomplete'].includes(data.status) && (
                  <button className="primary" onClick={() => run(data.id)}>
                    {data.status === 'prepared' ? '前往仿真运行' : '查看运行状态'}
                  </button>
                )}
              {!visible.some((r) => id(r) === active) && (
                <p>当前记录不在筛选范围内。请选择其他记录或清除筛选。</p>
              )}
              {base && (
                <p>
                  固定对照组 · {base.id} <button onClick={() => pin(undefined)}>取消对照</button>
                </p>
              )}
            </div>
            {!!steps.length && (
              <ol className="recordNext">
                {steps.map((s, i) => (
                  <li key={s} data-now={i === 0}>
                    <span>{i + 1}</span>
                    {s}
                  </li>
                ))}
              </ol>
            )}
            {data.kind === 'fleet' && data.source === 0 && (
              <CapacityResults
                key={'capacity/' + active}
                name={data.id}
                run={run}
                select={(v) => select('0/' + encodeURIComponent(v))}
              />
            )}
            {!!data.coverage?.length && (
              <section className="study">
                <h3>通过能力 · 地图预筛</h3>
                {data.coverage.map((v, i) => (
                  <div key={i}>
                    {models[v.model] || v.model} · {v.load === 'empty' ? '空载' : v.load}　可用 {v.screened}/
                    {v.total} 项
                  </div>
                ))}
                <b>全部目标可用的最大底面积组合</b>
                {data.maxima?.length ? (
                  data.maxima.map((v, i) => (
                    <small key={i}>
                      {v.variant} · {models[v.model] || v.model} · {v.load} · {v.dimensions_mm.join(' × ')} mm
                    </small>
                  ))
                ) : (
                  <small>没有覆盖全部目标的合格组合</small>
                )}
                {!!data.corridors?.length && (
                  <details>
                    <summary>逐站通道检查 · {data.corridors.length} 个目标</summary>
                    <p>
                      各站取可用方案中通道宽度上限与所需宽度之差最小的一组。上限来自地图圆盘估算，实际转弯仍需检查。
                    </p>
                    {data.corridors.map((c) => (
                      <small key={c.target}>
                        {c.target} · {c.variant} · 上限 {c.upper.toFixed(1)} mm / 需要 {c.required.toFixed(1)}{' '}
                        mm {c.review ? ' · 复查转弯空间' : ''}
                      </small>
                    ))}
                  </details>
                )}
                <small>只比较扫描过的完整尺寸组合。二维地图不判断顶部净空，仍须仿真验收。</small>
              </section>
            )}
            {(!!tiles.length || !!notes.length) && (
              <section className="resultSummary">
                {!!tiles.length && (
                  <div className="resultTiles">
                    {tiles.map((t) => (
                      <div key={t.k}>
                        <small>{t.k}</small>
                        <strong>{t.v}</strong>
                      </div>
                    ))}
                  </div>
                )}
                {data.total > 1 && (
                  <div className="resultMix">
                    <div className="resultBar" role="img" aria-label="记录状态分布">
                      {bars.map(([k, n]) => (
                        <span
                          key={k}
                          data-status={k}
                          title={(labels[k] || k) + ' · ' + n}
                          style={{ flexGrow: n }}
                        />
                      ))}
                    </div>
                    <div className="resultLegend">
                      {bars.map(([k, n]) => (
                        <span key={k} data-status={k}>
                          {labels[k] || k} <b>{n}</b>
                          <small>{Math.round((n / data.total) * 100)}%</small>
                        </span>
                      ))}
                    </div>
                  </div>
                )}
                {!!notes.length && (
                  <dl className="resultNotes">
                    {notes.map(([k, v]) => (
                      <div key={k + v}>
                        <dt>{k}</dt>
                        <dd>{v}</dd>
                      </div>
                    ))}
                  </dl>
                )}
              </section>
            )}
            {!!data.sensor_layouts?.length && (
              <details className="parameterStudy">
                <summary>传感器布局 · 空载与带载覆盖</summary>
                <p>设计阶段的几何估计，不代表实测成功率。按 300 mm 高目标采样；— 表示未装上层雷达。</p>
                <div className="parameterTable" tabIndex={0} role="region" aria-label="布局覆盖率">
                  <table>
                    <thead><tr><th>布局</th><th>总高 mm</th><th>上层遮挡 °</th>
                      {Object.keys(data.sensor_layouts[0].directions).map(k=><th key={k}>{k} %</th>)}
                    </tr></thead>
                    <tbody>{data.sensor_layouts.map(row=><tr key={row.variant}>
                      <th>{row.variant} · {row.label}</th><td>{row.height_mm}</td>
                      <td>{row.roof_blocked_deg===''?'—':row.roof_blocked_deg}</td>
                      {Object.keys(data.sensor_layouts![0].directions).map(k=><td key={k}>{row.directions[k]??'—'}</td>)}
                    </tr>)}</tbody>
                  </table>
                </div>
              </details>
            )}
            {data.kind === 'batch' && <Sensitivity key={id(data)} path={id(data)} version={`${data.status}:${data.mtime}`} />}
            <Diagnosis key={'diagnosis/' + active} data={data} jump={(point) => locate({ data, point })} />
            <div key={'sections/' + active} className="resultSections">
              {data.total > 0 && (
                <details open={!!problem && data.total <= 40}>
                  <summary>记录明细 · {data.total} 条</summary>
                  {data.total > data.rows.length && (
                    <p>仅在前 {data.rows.length} 条明细中筛选，汇总按完整数据计算。</p>
                  )}
                  <div className="fields">
                    <input
                      placeholder="搜索底盘、目标或原因"
                      value={filter}
                      onChange={(e) => {
                        search(e.target.value)
                        to(0)
                      }}
                    />
                    <select
                      aria-label="筛选状态"
                      value={status}
                      onChange={(e) => {
                        setStatus(e.target.value)
                        to(0)
                      }}
                    >
                      <option value="">全部状态</option>
                      {Object.keys(data.counts).map((k) => (
                        <option value={k} key={k}>
                          {labels[k] || k}
                        </option>
                      ))}
                    </select>
                  </div>
                  {!rows.length && <p>没有匹配的明细。</p>}
                  <div className="table">
                    <table>
                      <thead>
                        <tr>
                          {Object.values(columns).map((c) => (
                            <th key={c}>{c}</th>
                          ))}
                        </tr>
                      </thead>
                      <tbody>
                        {rows.slice(page * 20, page * 20 + 20).map((r, i) => (
                          <tr key={i}>
                            {Object.keys(columns).map((k) => (
                              <td key={k}>
                                {r[k] === '' || r[k] == null
                                  ? '—'
                                  : k === 'model'
                                    ? models[r[k]] || r[k]
                                    : k === 'status'
                                      ? labels[r[k]] || r[k]
                                      : r[k]}
                              </td>
                            ))}
                          </tr>
                        ))}
                      </tbody>
                    </table>
                  </div>
                  <div className="bar">
                    <small>
                      共 {rows.length} 条 · 第 {page + 1} 页
                    </small>
                    <button disabled={!page} onClick={() => to(page - 1)}>
                      上一页
                    </button>
                    <button disabled={(page + 1) * 20 >= rows.length} onClick={() => to(page + 1)}>
                      下一页
                    </button>
                  </div>
                </details>
              )}
              {data.kind === 'batch' && data.status !== 'prepared' && (
                <details className="guideTable">
                  <summary>选型建议 · {ranked?.length ?? 0} 个合格方案</summary>
                  <div className="choiceChips">
                    {Object.entries(policies).map(([k, v]) => (
                      <button key={k} aria-pressed={policy === k} onClick={() => setPolicy(k)}>
                        {v}
                      </button>
                    ))}
                  </div>
                  <p>
                    仅比较同载荷、相同工位和重复次数、全部通过的方案。耗时与绝对误差取
                    P95，净距取全趟最小下界。当前依据结果快照，复测前会核对原始证据。
                  </p>
                  {policy === 'balanced' && (
                    <p>
                      同载荷组内按最小值与最大值归一化。耗时和净距各占 35%，位置误差占 20%，航向误差占
                      10%。相同指标得相同分，分数仅用于组内排序。
                    </p>
                  )}
                  {['balanced', 'clearance'].includes(policy) && <p>净距缺失的记录不参与此项排序。</p>}
                  {data.source === 0 && id(data) === active && !!ranked?.length && (
                    <div className="actions">
                      <label>
                        每种载荷取前{' '}
                        <select value={limit} onChange={(e) => setLimit(+e.target.value)}>
                          {Array.from({ length: 10 }, (_, i) => (
                            <option key={i}>{i + 1}</option>
                          ))}
                        </select>{' '}
                        名
                      </label>
                      <button onClick={() => repeat(data.id, 'finalists', limit, policy)}>
                        复核证据并准备下一轮
                      </button>
                    </div>
                  )}
                  {ranked?.length ? (
                    <table>
                      <thead>
                        <tr>
                          <th>方案</th>
                          <th>车辆与导航</th>
                          <th>趟数</th>
                          <th>耗时 s</th>
                          <th>位置 mm</th>
                          <th>航向 °</th>
                          <th>净距 mm</th>
                          {policy === 'balanced' && <th>综合分</th>}
                        </tr>
                      </thead>
                      <tbody>
                        {ranked.map((r, i) => (
                          <tr key={r.variant}>
                            <th>
                              {ranked?.[i - 1]?.load !== r.load
                                ? ranked?.[i + 1]?.load === r.load
                                  ? '推荐 · '
                                  : '唯一合格 · '
                                : ''}
                              {r.variant}
                            </th>
                            <td>
                              {models[r.model] || r.model} · {r.size.join(' × ')} mm ·{' '}
                              {r.load === 'empty' ? '空载' : '带载 · ' + r.load} · {r.nav}
                            </td>
                            <td>{r.count}</td>
                            <td>{r.seconds.toFixed(2)}</td>
                            <td>{r.error.toFixed(2)}</td>
                            <td>{r.yaw.toFixed(2)}</td>
                            <td>{r.clearance?.toFixed(1) ?? '—'}</td>
                            {policy === 'balanced' && <td>{r.score?.toFixed(1)}</td>}
                          </tr>
                        ))}
                      </tbody>
                    </table>
                  ) : (
                    <p>暂无可推荐方案。请检查批次是否完成、各方案覆盖范围和验收明细。</p>
                  )}
                </details>
              )}
              {!!data.supply?.length && (
                <details>
                  <summary>补料事件记录 · {data.supply.length} 条</summary>
                  {data.supply.map((e) => (
                    <p key={e.label}>
                      {(e.stamp_ns / 1e9).toFixed(2)} s · {e.source === 'operator' ? '人工确认' : '到站测量'}{' '}
                      · {e.label}
                    </p>
                  ))}
                </details>
              )}
              {['single', 'batch', 'fleet'].includes(data.kind) && (
                <TrialAudit key={id(data)} path={id(data)} data={data} />
              )}
              <AnalysisPanel
                focus={jump?.data === data ? jump.point : undefined}
                active={active}
                data={presentation!}
                base={base}
                pin={pin}
              />
              {data.source === 0 && id(data) === active && ['single', 'batch'].includes(data.kind) && (
                <details>
                  <summary>重新试验与续做</summary>
                  <p>生成新的试验，保留原记录。</p>
                  <div className="actions">
                    <button onClick={() => repeat(data.id, 'all')}>按原配置新建试验</button>
                    {data.kind === 'batch' && data.status === 'halted' && (
                      <button onClick={() => repeat(data.id, 'remaining')}>续做未完成项</button>
                    )}
                    {data.kind === 'batch' &&
                      !!data.counts.failed &&
                      !data.counts.pending &&
                      !data.counts.prepared && (
                        <button onClick={() => repeat(data.id, 'failed')}>
                          仅重测失败项 · {data.counts.failed}
                        </button>
                      )}
                  </div>
                </details>
              )}
              {data.source === 0 &&
                data.kind === 'single' &&
                data.status === 'passed' &&
                id(data) === active && (
                  <Bench physics={data.physics} key={'bench/' + active} name={data.id} runPrepared={run} />
                )}
            </div>
            {data.source === 0 && data.path && (
              <footer className="recordFoot">
                <small>记录目录</small>
                <code>{data.path}</code>
              </footer>
            )}
          </>
        ) : (
          !err &&
          (loading || active ? (
            <p className="recordLoading">正在读取记录…</p>
          ) : (
            <section className="padded recordEmpty">
              <span className="recordEmptyIcon"><BarChart3 /></span>
              <h3>{runs.length ? '从左侧选择一条记录' : '还没有试验记录'}</h3>
              <p>
                {runs.length
                  ? '选择记录查看验收结果、指标和轨迹；勾选至少两条可进入横向对比。'
                  : '先准备试验，再到「仿真运行」挂载场景并启动。完成后可在这里查看验收结果。'}
              </p>
              {runs.length ? (
                <button onClick={() => runs[0] && select(id(runs[0]))}>查看最近一条记录</button>
              ) : (
                <button className="primary" onClick={prepare}>
                  去准备试验
                </button>
              )}
            </section>
          ))
        )}
      </div>
    </div>
  )
}
