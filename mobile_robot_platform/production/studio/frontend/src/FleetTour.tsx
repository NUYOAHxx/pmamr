import { useEffect, useState } from 'react'
import { Play, Square } from 'lucide-react'
import { api, message, type Draft } from './api'
import type { Props } from './Workspace'
import './fleetTour.css'

type Visit = { id: string; cycle: number } | null
type Preview = {
  key: string
  simulated: boolean
  legs: { leg: number; vehicles: { visit: Visit }[] }[]
}
type Car = { visit: Visit; precision: { center_error_m: number; yaw_error_rad: number; hold_s: number } | null }
type Job = {
  id: string
  name: string
  key: string
  state: 'running' | 'stopping' | 'cancelled' | 'finished' | 'error'
  simulated: boolean
  planned: number
  leg?: number
  goals?: Visit[]
  rows: { leg: number; cars: Car[] }[]
  confirmations: string[]
  clear?: string
  not_executed?: number[]
  blocked?: number
  retreat?: string
  recheck_clear?: string
  error?: string
}
type Status = { busy: boolean } & (Job | { state: 'idle' })

function visitName(v: Visit) {
  return v ? v.id + (v.cycle > 1 ? ' · 第 ' + v.cycle + ' 圈' : '') : '驻车'
}

function Results({ job }: { job: Job }) {
  const total = job.planned + Number(!!job.retreat)
  const title = { running: '运行中', stopping: '取消中', cancelled: '已取消', finished: '巡回复核通过', error: '巡回未通过' }[job.state]
  return <section className="tourResult" data-state={job.state}>
    <strong role="status">{title} · 已复核 {job.rows.length} / {total} 段</strong>
    <small>批次 {job.id.slice(0, 8)} · {job.simulated ? '模拟补料' : '分轮巡回'}</small>
    <progress aria-label="已复核段数" value={job.rows.length} max={total} />
    {job.goals && job.state !== 'finished' && <p>第 {job.leg} 次派发 · {job.goals.map((v, i) => '车 ' + (i+1) + ' → ' + visitName(v)).join('　')}</p>}
    {job.simulated && <p>模拟回执 {job.confirmations.length} / 7 · {job.clear === 'measured' ? '仿真已测得清场' : '尚未测得清场'}
      {job.blocked && ' · 第 ' + job.blocked + ' 次派发受阻'}
      {job.retreat && '，退让至 ' + job.retreat + (job.recheck_clear === 'measured' ? '，已复核清场' : '，等待复核')}
    </p>}
    {!!job.not_executed?.length && <p>后续 {job.not_executed.length} 段未派发。</p>}
    {job.error && <p role="alert">{job.error}</p>}
    {job.rows.length > 0 && <>
      <small>按派发顺序列出已复核段。每车显示中心误差、航向误差和连续停稳时长。</small>
      {job.rows.map(row => <div className="tourRow" key={row.leg}>
        <b>#{row.leg}</b>
        {row.cars.map(({ visit, precision: p }, i) => <div key={i}>车 {i+1} · {visitName(visit)}
          {p && <small>{(p.center_error_m * 1000).toFixed(4)} mm · {Math.abs(p.yaw_error_rad * 180 / Math.PI).toFixed(4)}° · {p.hold_s.toFixed(3)} s</small>}
        </div>)}
      </div>)}
    </>}
  </section>
}

export default function FleetTour({ draft, edit, visible, onLock }: Pick<Props, 'draft' | 'edit'> & {
  visible: boolean
  onLock: (value: boolean) => void
}) {
  const plan = draft.fleet_plan!
  const [checked, setChecked] = useState<{ draft: Draft; preview?: Preview; error?: string }>()
  const [confirmed, confirm] = useState<Draft>()
  const [status, setStatus] = useState<Status>()
  const [pending, setPending] = useState(false)
  const [error, setError] = useState('')
  const [offline, setOffline] = useState('')
  const current = checked?.draft === draft ? checked : undefined
  const preview = current?.preview
  const job = status?.state !== 'idle' ? status : undefined
  const active = job?.state === 'running' || job?.state === 'stopping'
  const ready = plan.precision_stop && (draft.static_clearance_m ?? .1) === .1 &&
    plan.dispatch === (plan.supply ? 'async' : 'rounds')

  useEffect(() => {
    onLock(active || pending)
  }, [active, pending, onLock])

  useEffect(() => {
    setError('')
    confirm(undefined)
    if (!visible || !ready) return
    const ctrl = new AbortController()
    const timer = setTimeout(() => {
      api<Preview>('fleet-tour/preview', draft, ctrl.signal)
        .then(preview => { if (!ctrl.signal.aborted) setChecked({ draft, preview }) })
        .catch(e => { if (!ctrl.signal.aborted) setChecked({ draft, error: message(e) }) })
    }, 300)
    return () => { ctrl.abort(); clearTimeout(timer) }
  }, [draft, ready, visible])

  useEffect(() => {
    if (!visible || pending) return
    const ctrl = new AbortController()
    let timer = 0
    async function poll() {
      let delay = 1000
      try {
        const next = await api<Status>('fleet-tour', undefined, ctrl.signal)
        if (ctrl.signal.aborted) return
        setStatus(next)
        setOffline('')
        if (!next.busy) delay = 3000
      } catch (e) {
        if (!ctrl.signal.aborted) setOffline(message(e))
      }
      if (!ctrl.signal.aborted) timer = window.setTimeout(poll, delay)
    }
    poll()
    return () => { ctrl.abort(); clearTimeout(timer) }
  }, [visible, pending])

  async function send() {
    setPending(true)
    setError('')
    try {
      if (active) setStatus(await api<Status>('fleet-tour/stop', { id: job.id }))
      else if (preview) {
        setStatus(await api<Status>('fleet-tour', { draft, key: preview.key, simulate_receipts: confirmed === draft }))
        confirm(undefined)
      }
    } catch (e) {
      setError(message(e))
    } finally {
      setPending(false)
    }
  }

  return <section className="fleetTour" aria-label="车队连续巡回">
    <div className="tourHeader">
      <div><h3>连续巡回 · {plan.supply ? '模拟补料' : '分轮同步'}</h3>
        <small>fab_map_true · 要求静态净距 100 mm · {plan.jobs.length} 辆车</small></div>
      {active
        ? <button disabled={pending || job.state === 'stopping'} onClick={send}><Square />{job.state === 'stopping' ? '正在取消…' : '取消巡回'}</button>
        : <button className="primary" disabled={pending || !preview || !status || status.busy || !!offline ||
            (preview.simulated && confirmed !== draft)} onClick={send}>
          <Play />{pending ? '正在发起…' : plan.supply ? '发起模拟补料' : '发起连续巡回'}
        </button>}
    </div>
    <div className="tourBody">
      <p>每段全队停稳并复核后，沿用实测位姿和舵角继续。精停中心误差 ≤ 0.01 mm，航向误差 ≤ 0.01°，连续停稳 ≥ 0.5 s。</p>
      {plan.supply && <div className="tourNotice">
        <strong>仅模拟补料回执，不代表真实交付或人工签收。</strong>
        <p>B 车退出后须在仿真中测得清场，A 车才能申请恢复。{plan.standby && '恢复互锁时允许退让至备用位 ' + plan.standby + ' 一次。'}</p>
        {!active && <label><input type="checkbox" checked={confirmed === draft} disabled={pending || !preview}
          onChange={e => confirm(e.target.checked ? draft : undefined)} />我确认本次使用模拟回执</label>}
      </div>}
      {(offline || error) && <p role="alert">{offline || error}</p>}
      {status?.busy && !active && <p role="status">二维预演或自动调参正在运行，请等待结束。</p>}
      {job && (job.key === preview?.key || active) && <>
        {job.key !== preview?.key && <p>正在运行「{job.name}」发起时的配置。当前草稿尚未匹配该批次。</p>}
        <Results job={job} />
      </>}
      {!ready ? <div className="tourNotice">
        <p>巡回需要全队精停、静态净距 100 mm 和{plan.supply ? '双车异步补料' : '分轮调度'}。应用后只更新当前草稿。</p>
        <button disabled={active || pending} onClick={() => edit({ static_clearance_m: .1,
          fleet_plan: { ...plan, precision_stop: true, dispatch: plan.supply ? 'async' : 'rounds' } })}>应用巡回设置</button>
      </div> : current?.error ? <p role="alert">预检未通过 · {current.error}</p> : preview ? <>
        <h3>静态预检通过 · 计划 {preview.legs.length} 段</h3>
        <small>以下为计划站序。可在「场景与任务」中调整各车路线和圈数。实际通行以逐段放行为准。</small>
        {preview.legs.map(leg => <div className="tourRow" key={leg.leg}>
          <b>第 {leg.leg} 段</b>
          {leg.vehicles.map((v,i) => <div key={i}>车 {i+1} · {visitName(v.visit)}</div>)}
        </div>)}
      </> : <p role="status">正在检查各段工位、净距与路权预约…</p>}
    </div>
  </section>
}
