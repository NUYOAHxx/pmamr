import { useEffect, useState } from 'react'
import { Play, Square } from 'lucide-react'
import { api, message, type Draft } from './api'
import type { Props } from './Workspace'
import './fleetTour.css'

type Visit = { id: string; cycle: number; center: number[]; stage?: 'sync' | 'pullout' } | null
type Reservation = { after: string[]; bay: number[] | null; bay_after?: string[]; channel?: number; hold?: boolean }
type Passage = { kind: 'goal' | 'bay'; requested_s: number; granted_s: number; released_s: number; channel_after?: string[]; sweep_heading_rad?: number }
type Preview = {
  key: string
  simulated: boolean
  automatic: boolean
  legs: { leg: number; vehicles: { robot: string; visit: Visit }[]; reservations: Record<string, Reservation>
    auto_channel: { cycles: string[][]; intent_conflicts: string[][] } | null }[]
}
type Car = {
  visit: Visit
  platform_passed: boolean | null
  precision: { center_error_m: number; yaw_error_rad: number; hold_s: number } | null
  max_tick_s: number
  stopped_s: number
  reservation: Reservation
  routes: Passage[]
  near_handoff: boolean
}
type Job = {
  id: string
  name: string
  key: string
  state: 'running' | 'stopping' | 'verifying' | 'cancelled' | 'finished' | 'error'
  simulated: boolean
  automatic: boolean
  restart_of?: string
  events_sha256?: string
  planned: number
  leg?: number
  goals?: Visit[]
  rows: { leg: number; cars: Car[]; trace_sha256: string; platform_passed: boolean }[]
  confirmations: string[]
  clear?: string
  not_executed?: number[]
  unverified?: number[]
  blocked?: number
  retreat?: string
  recheck_clear?: string
  error?: string
}
type Status = { busy: boolean } & (Job | { state: 'idle' })

function visitName(v: Visit) {
  if (v?.stage) return v.id + '（中间停靠）· ' + v.center.slice(0, 2).map(n => n.toFixed(3)).join(', ') + ' m'
  return v ? v.id + (v.cycle > 1 ? ' · 第 ' + v.cycle + ' 圈' : '') : '驻车'
}

const receiptNames: Record<string, string> = {
  request: '请求补料', pickup: '取料', ready: '就绪', admit: '准入', deliver: '交付',
  receive: '收料', reserve: '预约待命位', alternate: '预约备用位',
}

const receiptSteps = ['request', 'pickup', 'ready', 'admit', 'deliver', 'receive', 'reserve', 'clear']

function ReceiptTimeline({ job }: { job: Job }) {
  if (!job.simulated) return null
  const done = new Set(job.confirmations)
  if (job.clear === 'measured') done.add('clear')
  return <ol className="supplyTimeline" aria-label="补料步骤时间线">
    {receiptSteps.map((step, i) => <li key={step} data-state={done.has(step) ? 'done' : i === job.confirmations.length ? 'current' : 'pending'}>
      <b>{receiptNames[step] ?? step}</b><small>{done.has(step) ? '已完成' : i === job.confirmations.length ? '当前步骤' : '等待前置步骤'}</small>
    </li>)}
  </ol>
}

function PassageResult({ car, route }: { car: Car; route: Passage }) {
  const bay = route.kind === 'bay'
  const after = bay ? car.reservation.bay_after ?? [] : [...car.reservation.after, ...route.channel_after ?? []]
  const waits = after.map(token => {
    const [robot, signal] = token.split(':')
    return '车 ' + Number(robot.slice(5)) + (signal === 'clear' ? ' 退让' : ' 到站')
  })
  return <small>{bay ? '退让' : '到站'}路权 · {route.granted_s.toFixed(3)}–{route.released_s.toFixed(3)} s
    <br />申请后等待 {(route.granted_s - route.requested_s).toFixed(3)} s
    {waits.length > 0 && ' · 等待' + waits.join('、')}
    {route.sweep_heading_rad != null && ' · 同向通行，已复核逐帧转向净距'}</small>
}

function Results({ job }: { job: Job }) {
  const total = job.planned + Number(!!job.retreat)
  const title = { running: '运行中', stopping: '取消中', verifying: '正在重放全部轨迹', cancelled: '已取消', finished: '巡回复核通过', error: '巡回未通过' }[job.state]
  return <section className="tourResult" data-state={job.state}>
    <strong role="status">{title} · 已复核 {job.rows.length} / {total} 段</strong>
    <small>批次 {job.id.slice(0, 8)} · {job.simulated ? '模拟补料' : '分轮巡回'}{job.automatic && ' · 自动通道'}
      {job.restart_of && ' · 从批次 ' + job.restart_of.slice(0, 8) + ' 的起点重跑'}</small>
    <progress aria-label="已复核段数" value={job.rows.length} max={total} />
    {job.goals && (job.state === 'running' || job.state === 'stopping') && <p>第 {job.leg} 次派发 · {job.goals.map((v, i) => '车 ' + (i+1) + ' → ' + visitName(v)).join('　')}</p>}
    {job.simulated && <p>模拟回执 {job.confirmations.length} / 7 · {job.clear === 'measured' ? '仿真已测得清场' : '尚未测得清场'}
      {job.blocked && ' · 第 ' + job.blocked + ' 次派发受阻'}
      {job.retreat && '，退让至 ' + job.retreat + (job.recheck_clear === 'measured' ? '，已复核清场' : '，等待复核')}
      {job.confirmations.length > 0 && <small>{job.confirmations.map(k => receiptNames[k]).join(' → ')}</small>}
    </p>}
    {job.simulated && <ReceiptTimeline job={job} />}
    {!!job.unverified?.length && <p>已派发但未通过复核的段号为 {job.unverified.join('、')}。</p>}
    {!!job.not_executed?.length && <p>未派发的段号为 {job.not_executed.join('、')}。</p>}
    {job.state === 'cancelled' && <p>重新发起时全队回到草稿起点，已完成段和回执均不沿用。</p>}
    {job.error && <p role="alert">{job.error}</p>}
    {job.rows.length > 0 && <>
      <small>各段时间从本段启动算起。到站数据依次为中心误差、航向误差和共同仿真时钟上的连续停稳时长。</small>
      {job.rows.map(row => <div className="tourRow" key={row.leg}>
        <b>第 {row.leg} 段<small>{row.platform_passed ? '平台通过' : '未通过'}</small></b>
        {row.cars.map((car, i) => {
          const p = car.precision
          return <div key={i}>车 {i+1} · {visitName(car.visit)}
            <small className="tourVerdict">{car.platform_passed === true ? '统一验收通过' : car.visit ? '未通过统一验收' : '驻车已核验'}</small>
            {p && <small>{(p.center_error_m * 1000).toFixed(4)} mm · {Math.abs(p.yaw_error_rad * 180 / Math.PI).toFixed(4)}° · {car.stopped_s.toFixed(3)} s</small>}
            {car.near_handoff && <small>近端交接后精停</small>}
            {car.routes.map(route => <PassageResult key={route.kind} car={car} route={route} />)}
            <small>最大采样间隔 {(car.max_tick_s * 1000).toFixed(1)} ms</small>
          </div>
        })}
      </div>)}
      <details><summary>查看复核记录摘要</summary>
        {job.events_sha256 && <small>全批次事件 SHA-256 · {job.events_sha256}</small>}
        {job.rows.map(row => <small key={row.leg}>第 {row.leg} 段轨迹 SHA-256 · {row.trace_sha256}</small>)}
      </details>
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
  const active = job?.state === 'running' || job?.state === 'stopping' || job?.state === 'verifying'
  const restart = !active && job?.key === preview?.key ? job?.id : undefined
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
        setStatus(await api<Status>('fleet-tour', { draft, key: preview.key, simulate_receipts: confirmed === draft, restart_of: restart }))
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
        ? <button disabled={pending || job.state !== 'running'} onClick={send}><Square />{job.state === 'verifying' ? '正在复核…' : job.state === 'stopping' ? '正在取消…' : '取消巡回'}</button>
        : <button className="primary" disabled={pending || !preview || !status || status.busy || !!offline ||
            (preview.simulated && confirmed !== draft)} onClick={send}>
          <Play />{pending ? '正在发起…' : restart ? '从起点重新演练' : plan.supply ? '发起模拟补料' : '发起连续巡回'}
        </button>}
    </div>
    <div className="tourBody">
      <p>每段全队停稳并复核后，沿用实测位姿和舵角继续。精停中心误差 ≤ 0.01 mm，航向误差 ≤ 0.01°，连续停稳 ≥ 0.5 s。</p>
      <div className="tourChannel">
        <label><input type="checkbox" checked={plan.auto} disabled={pending || active}
          onChange={e => edit({ fleet_plan: { ...plan, auto: e.target.checked } })} />自动通道预约</label>
        <small>按实际规划路径放行。驻车车辆全程占位，有车驻车的轮次不自动换位。
          {plan.jobs.length === 5 && !plan.supply && <span>五车须启用自动通道。
            <label><input type="checkbox" checked={!!plan.park_finished} disabled={pending || active}
              onChange={e => edit({ fleet_plan: { ...plan, park_finished: e.target.checked } })} />
              短路线到站后原地驻车</label>
            {plan.park_finished ? '驻车继续占位，阻塞时拒绝放行，混合轮不换位。' :
              '短路线在到站前加同步精停，换位时单独安排退让轮。中间停靠不计作业务到站。'}
          </span>}
          {plan.supply && '模拟补料仅在确认互锁并停稳后，才可另派备用位退让。'}</small>
      </div>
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
        <p>巡回需要全队精停、静态净距 100 mm 和{plan.supply ? '异步补料' : '分轮调度'}。应用后只更新当前草稿。</p>
        <button disabled={active || pending} onClick={() => edit({ static_clearance_m: .1,
          fleet_plan: { ...plan, precision_stop: true, dispatch: plan.supply ? 'async' : 'rounds' } })}>应用巡回设置</button>
      </div> : current?.error ? <p role="alert">预检未通过 · {current.error}</p> : preview ? <>
        <h3>静态预检通过 · 计划 {preview.legs.length} 段{preview.automatic && ' · 自动通道'}</h3>
        <small>以下为计划站序。可在「场景与任务」中调整各车路线和圈数。实际通行以逐段放行为准。</small>
        {preview.legs.map(leg => <div className="tourRow" key={leg.leg}>
          <b>第 {leg.leg} 段</b>
          {leg.vehicles.map((v,i) => <div key={i}>车 {i+1} · {visitName(v.visit)}
            {leg.reservations[v.robot].bay && <small>先至退让位</small>}
          </div>)}
          {leg.auto_channel && <small className="tourIntent">按起终点预估有 {leg.auto_channel.intent_conflicts.length} 对冲突、{leg.auto_channel.cycles.length} 个等待环。实际路径尚未放行。</small>}
        </div>)}
      </> : <p role="status">正在检查各段工位、净距与路权预约…</p>}
    </div>
  </section>
}
