import { CostmapInspector } from './CostmapInspector'
import { runnable, type Queue } from './TrialQueue'
import './monitor.css'
import { useState, useEffect, useRef, type ReactNode } from 'react'
import { Activity, CarFront, ListOrdered, MonitorPlay, Pause, Play, RefreshCw, Square } from 'lucide-react'
import {
  request,
  api,
  labels,
  message,
  models,
  type Run,
  type Prepared,
  type RecordData,
  type Station,
} from './api'

type Check = {
  id: string
  scope: string
  count: number
  packages: string[]
  profiles: {
    robot: string
    model: string
    supplier_name?: string
    physical?: boolean
    planner: string
    controller: string
    requested_mm: number
    planned_mm: number
    policy: string
    count: number
  }[]
}
const policies: Record<string, string> = {
  adaptive: '直行优先 · 自适应',
  omni: '自由全向',
  no_strafe: '禁止横移',
  forward: '直行优先',
  standard: '标准',
  legacy: '原配置',
}
const reasons: Record<string, string> = {
  start: '直行优先 · 开始导航',
  bend: '全向机动 · 前方弯道',
  obstacle: '全向机动 · 前方净距不足',
  clear: '恢复直行优先',
}
const actions: Record<string, string> = {
  aligning: '对舵',
  braking_for_steer: '对舵前制动',
  tracking: '跟踪',
  stopped: '已停车',
  unreachable: '转向不可达',
}
type Sample = {
  retreat?: { bay: number[]; since: number; state: string } | null
  wait?: string
  wait_s?: number
  request?: string
  phase_s?: number
  minimum?: { static?: number; peer?: number }
  progress?: {
    number: number
    total: number
    cycle: number
    target: string
    waiting: boolean
  } | null
  robot: string
  phase: string
  mode: string
  supplier_name?: string
  physical?: boolean
  target_rates?: number[]
  model: string
  connected: boolean
  center: number[]
  seconds: number
  measured: number[]
  demand?: number[]
  drive?: number[]
  error_mm: number
  error_deg: number
  rtf: number | null
  velocity_gap?: number | null
  wheels: number[]
  steer: number[]
}
export type Kit = {
  launch_configured?: boolean
  launch_failed?: boolean
  can_launch?: boolean
  starting?: boolean
  waiting?: boolean
  operation?: { run: string; phase: string }
  scene_phase?: string
  scene_progress?: number | null
  elapsed?: number
  load_error?: string
  error_run?: string
  diagnosis?: {
    title: string
    page: string
    action: string
    fault: string
  } | null
  supply?: {
    standby?: string | null
    action: string
    label: string
    events: import('./api').SupplyEvent[]
    occupied: boolean
    stations: string[]
  }
  supplier?: {
    model: string
    body: string
    phase: string
    seconds: number
    travel: number
    motion: number
    rates: Record<string, number>
  }
  bench?: boolean
  online: boolean
  message: string
  run: string
  token: string
  busy: boolean
  controlled: boolean
  loading: boolean
  timeline: 'stopped' | 'paused' | 'playing'
  usd: string
  auto_ros: boolean
  batch: boolean
  pause_requested: boolean
  member: string
  queue?: {
    number: number
    total: number
    target: string
    variant: string
    paused: boolean
    evaluating: boolean
    upcoming: string[]
  }
  pending: string
  started: boolean
  camera_available: boolean
  view: string
  vehicles: Sample[]
}
const phases: Record<string, string> = {
  idle: '等待连接',
  ready: '准备发车',
  nav_stop: '导航停车',
  nav: '导航',
  fine: '精停',
  insert: '切入',
  settle: '停稳',
  exit: '退出',
  turn: '转向',
  depart: '驶离',
  done: '行程结束',
}
const angle = (v: number) => ((v * 180) / Math.PI).toFixed(1) + '°'

function RvizControl({ station }: { station?: Station }) {
  const [requested, requestChange] = useState<boolean>()
  const [error, setError] = useState('')
  useEffect(() => {
    if (requested === undefined) return
    if (station?.online && station.rviz === requested) {
      requestChange(undefined)
      return
    }
    const timer = setTimeout(() => {
      requestChange(undefined)
      setError('尚未收到导航服务确认，请检查共享目录和服务心跳。')
    }, 10000)
    return () => clearTimeout(timer)
  }, [requested, station?.online, station?.rviz])
  const reason = !station?.online
    ? '等待导航服务连接'
    : !station.rviz_control
      ? '请更新并重启导航服务以启用开关'
      : !station.display
        ? '导航服务未配置图形显示环境'
        : !station.packages.includes('rviz2')
          ? '导航环境缺少 rviz2'
          : ''
  return (
    <div className="rvizSetting">
      <label className="toggle">
        <input
          type="checkbox"
          checked={requested ?? !!station?.rviz}
          disabled={
            requested !== undefined ||
            !station?.online ||
            !station.rviz_control ||
            (!!reason && !station.rviz)
          }
          onChange={async (e) => {
            const enabled = e.currentTarget.checked
            requestChange(enabled)
            setError('')
            try {
              await api('station/rviz', { enabled })
            } catch (err) {
              requestChange(undefined)
              setError(message(err))
            }
          }}
        />
        下次导航试验自动启动 RViz2
      </label>
      <small role="status">
        {error ||
          (requested !== undefined
            ? '等待导航服务确认…'
            : reason || '同一试验目录共用此设置，当前试验不受影响。')}
      </small>
    </div>
  )
}

function SessionLog({ values }: { values: Record<string, string | undefined> }) {
  const previous = useRef<Record<string, string | undefined>>({})
  const [entries, setEntries] = useState<{ time: string; label: string; text: string }[]>([])
  useEffect(() => {
    const time = new Date().toLocaleTimeString('zh-CN', { hour12: false })
    const changes = Object.entries(values).flatMap(([label, text]) =>
      text && previous.current[label] !== text ? [{ time, label, text }] : [],
    )
    previous.current = values
    if (changes.length) setEntries((old) => [...changes, ...old].slice(0, 100))
  }, [values])
  return (
    <section className="card padded livePanel monitorLog">
      <div className="bar">
        <h3>
          <ListOrdered />
          会话事件日志
        </h3>
        <small>本页接收时间 · 最新在前</small>
      </div>
      <ol aria-label="会话事件" tabIndex={0}>
        {!entries.length && (
          <li className="logEmpty">暂无会话事件。连接仿真引擎并挂载试验后，这里会记录阶段与消息变化。</li>
        )}
        {entries.map(({ time, label, text }, i) => (
          <li key={entries.length - i} data-error={label === '异常'} data-label={label}>
            <time>{time}</time>
            <strong>{label}</strong>
            <span>{text}</span>
          </li>
        ))}
      </ol>
    </section>
  )
}

export default function Simulation({
  initial,
  prepare,
  environment,
  station,
  remember,
  history,
  reportEngine,
  trialQueue: { ids, setIds, revision, note: queueNote, running, saving, sync, problem: queueProblem },
  manageQueue,
}: {
  trialQueue: Queue
  manageQueue: () => void
  initial: string
  prepare: () => void
  environment: () => void
  station?: Station
  remember: (id: string) => void
  history: (name: string) => void
  reportEngine?: (state?: Kit) => void
}) {
  const [kit, setKit] = useState<Kit>(),
    [runs, setRuns] = useState<Run[]>([]),
    [selected, select] = useState(initial)
  const [chain, setChain] = useState(false)
  useEffect(() => setChain(false), [revision, selected])
  const [listed, setListed] = useState(false)
  const [error, warn] = useState(''),
    [busy, wait] = useState(false),
    [version, refresh] = useState(0)
  const [check, setCheck] = useState<Check>()
  const [issue, setIssue] = useState('')
  const [held, hold] = useState(() => sessionStorage.getItem('mrp.activeRun') || '')
  const lastRun = useRef(held)
  function latch(name: string) {
    lastRun.current = name
    if (name) sessionStorage.setItem('mrp.activeRun', name)
    else sessionStorage.removeItem('mrp.activeRun')
  }
  function receive(state?: Kit) {
    if (state?.operation) {
      latch(state.operation.run)
      hold(state.operation.run)
    } else if (state?.online) {
      latch(state.pending || (state.controlled ? state.run : ''))
      hold('')
      if (lastRun.current) select(lastRun.current)
    } else if (lastRun.current) {
      hold(lastRun.current)
    }
    setKit(state)
    reportEngine?.(state)
  }
  const [proof, setProof] = useState<RecordData>()
  useEffect(() => {
    const ctrl = new AbortController()
    api<Run[]>('runs', undefined, ctrl.signal)
      .then((items) => {
        if (ctrl.signal.aborted) return
        const allowed = items.filter(runnable)
        setRuns(allowed)
        setListed(true)
        select((s) => s || allowed.find((r) => r.status === 'prepared')?.id || allowed[0]?.id || '')
      })
      .catch((e) => {
        if (!ctrl.signal.aborted) warn(message(e))
      })
    return () => ctrl.abort()
  }, [version])
  useEffect(() => {
    if (busy) return
    const ctrl = new AbortController()
    let timer: number
    async function poll() {
      let online = false
      try {
        const state = await api<Kit>('kit', undefined, ctrl.signal)
        if (ctrl.signal.aborted) return
        receive(state)
        online = !!(state.online || state.operation || state.starting)
      } catch {
        if (!ctrl.signal.aborted) receive()
      }
      if (!ctrl.signal.aborted) timer = window.setTimeout(poll, online ? 500 : 2500)
    }
    poll()
    return () => {
      ctrl.abort()
      clearTimeout(timer)
    }
  }, [busy, version])
  useEffect(() => {
    if (held) remember(held)
    else if (kit?.controlled) remember(kit.run)
    else if (selected) remember(selected)
  }, [kit?.controlled, kit?.run, selected, remember, held])
  const pending = !!kit?.pending
  const name = held || kit?.pending || (kit?.controlled ? kit.run : selected)
  const owned = !!(kit?.online && kit.controlled && kit.run === name)
  useEffect(() => {
    setProof(undefined)
    if (!name || owned || pending || held) return
    const ctrl = new AbortController()
    let timer: number
    async function collect() {
      try {
        const row = await api<RecordData>('runs/0/' + encodeURIComponent(name), undefined, ctrl.signal)
        if (ctrl.signal.aborted) return
        setProof(row)
        setRuns((items) => items.map((item) => (item.id === row.id ? { ...item, status: row.status } : item)))
        if (['running', 'pending', 'incomplete'].includes(row.status))
          timer = window.setTimeout(collect, 2500)
      } catch (e) {
        if (!ctrl.signal.aborted) warn(message(e))
      }
    }
    collect()
    return () => {
      ctrl.abort()
      clearTimeout(timer)
    }
  }, [name, owned, pending, held, version])
  const checking = proof?.id === name && proof.status === 'prepared' && !owned && !pending && !held
  useEffect(() => {
    setCheck(undefined)
    setIssue('')
    if (!checking) return
    const ctrl = new AbortController()
    api<Check>('preflight/' + encodeURIComponent(name), undefined, ctrl.signal)
      .then((result) => {
        if (!ctrl.signal.aborted) setCheck({ ...result, id: name })
      })
      .catch((e) => {
        if (!ctrl.signal.aborted) setIssue(message(e))
      })
    return () => ctrl.abort()
  }, [checking, name, version])
  const verified = checking && check?.id === name ? check : undefined
  const missing = station?.online
    ? (verified?.packages.filter((n) => !station.packages?.includes(n)) ?? [])
    : []
  const checkBlock =
    checking && !verified
      ? issue || '正在校验试验输入…'
      : missing.length
        ? '缺少导航组件 ' + missing.join('、')
        : ''

  async function launch() {
    wait(true)
    warn('')
    try {
      await api('kit/launch', {})
    } catch (err) {
      warn(message(err))
    } finally {
      wait(false)
    }
  }
  async function send(action: string) {
    if (busy || held || !name) return
    if (
      action === 'abort' &&
      !pending &&
      !confirm('中止 ' + name + '？本次运行将保留中止记录，不能原地继续。')
    )
      return
    if (
      action === 'play' &&
      !confirm(
        '确认启动 ' +
          name +
          ' 的物理仿真？请勿在单趟中暂停时间线。' +
          (chain ? '通过后后台将挂载下一项，关闭页面后仍生效。' : ''),
      )
    )
      return
    wait(true)
    warn('')
    try {
      if (action === 'repeat') {
        const created = await api<Prepared>('repeat/' + encodeURIComponent(name), {})
        select(created.id)
        remember(created.id)
        refresh((n) => n + 1)
      } else {
        latch(name)
        const command = {
          action,
          run: name,
          token: kit?.token,
          ...(action === 'play' && chain ? { chain, revision } : {}),
        }
        if (['setup', 'open', 'attach'].includes(action)) {
          await api('kit/load', command)
          hold(name)
          return
        }
        const state = await api<Kit>('kit', command)
        if (action === 'play' || action === 'abort') void sync()
        receive(state)
        if (state.controlled) {
          select(state.run)
          remember(state.run)
        }
      }
    } catch (e) {
      warn(message(e))
      if (action !== 'repeat') {
        receive()
      }
    } finally {
      wait(false)
    }
  }
  const idle = kit?.online && !kit.busy && !kit.loading && kit.timeline === 'stopped'
  const nativeRobot = owned ? !!kit?.supplier : proof?.id === name && proof.kind === 'supplier'
  const bench = owned ? kit?.bench : proof?.id === name && ['physics', 'supplier'].includes(proof.kind)
  const canOpen = idle && !!verified
  const usable = canOpen && !checkBlock
  const record = !owned && proof?.id === name ? proof : undefined
  const archived = !!record && record.status !== 'prepared'
  const readyRuns = runs.filter((r) => r.status === 'prepared')
  const pastRuns = runs.filter((r) => r.status !== 'prepared')
  const blocker = !name
    ? listed
      ? '还没有试验，请先在「试验与选型」准备。'
      : '正在读取试验列表…'
    : !record
      ? '正在核对试验记录…'
      : checkBlock
        ? checkBlock
        : !kit?.online
          ? '等待 Isaac Sim 连接。请启动仿真引擎并启用 Studio 连接。'
          : kit.loading
            ? '正在加载场景，请稍候。'
            : kit.busy
              ? '仿真引擎正被其他任务占用。'
              : kit.timeline !== 'stopped'
                ? '请先停止其他任务的时间线。'
                : !kit.auto_ros
                  ? '自动启动导航服务未启用，请检查 Auto ROS 设置。'
                  : !bench && !station?.online
                    ? '等待导航服务连接，请检查服务状态。'
                    : ''
  const progress =
    kit?.operation?.phase ||
    (kit?.starting || kit?.waiting
      ? kit.message
      : kit?.loading || pending
        ? kit?.scene_phase || '正在加载场景'
        : '')
  const connection = kit?.online
    ? '已连接'
    : kit?.starting
      ? '启动中'
      : kit?.operation || kit?.waiting
        ? '等待回执'
        : '未连接'
  const phase =
    progress ||
    (held
      ? '连接中断，正在复核「' + held + '」。仿真可能仍在运行，已锁定操作，不会重发指令。'
      : owned && kit?.diagnosis
        ? '试验发生故障，请查看诊断和记录。'
        : pending
          ? '正在加载场景，加载完成后将自动挂载。'
          : owned
            ? kit?.started
              ? kit.queue?.paused
                ? '批次已暂停，可继续执行。'
                : kit.queue?.evaluating
                  ? '正在验收当前目标，请等待。'
                  : '仿真已启动，请查看车辆状态和运行进度。'
              : !bench && !station?.online
                ? '试验已挂载，等待导航服务连接。'
                : kit?.timeline !== 'stopped'
                  ? '试验已挂载，等待时间线停止。'
                  : '试验已挂载。核对场景后，点击「启动仿真」。'
            : archived
              ? ['pending', 'running', 'incomplete'].includes(record.status)
                ? '记录尚未完成，请检查运行状态。此时不能重复挂载。'
                : '当前记录已使用。可查看结果，或选择另一条已准备的试验。'
              : blocker || '可直接挂载。同一场景会自动复用，切换场景前请先保存并关闭原场景。')
  return (
    <div className="simulationMonitor">
      <div className="workspace runWorkspace monitorGrid">
        <Viewport
          online={!!kit?.online}
          progress={progress}
          status={kit}
          loadError={!kit?.error_run || kit.error_run === name ? kit?.load_error : undefined}
          launch={launch}
          busy={busy}
          head={
            <>
              <h3>
                <MonitorPlay />
                仿真画面
              </h3>
              <div className="stageChips">
                <span data-ok={!!kit?.online}>Isaac Sim · {connection}</span>
                {name && <span>{name}</span>}
                {kit?.online && kit.controlled && (
                  <span>
                    时间线 ·{' '}
                    {{ playing: '运行中', paused: '已暂停', stopped: '已停止' }[kit.timeline] || kit.timeline}
                  </span>
                )}
                {kit?.queue && (
                  <span>
                    {kit.queue.number} / {kit.queue.total} · {kit.queue.target}
                  </span>
                )}
              </div>
              {owned && kit && !nativeRobot && (
                <label className="stageCamera">
                  相机
                  <select
                    disabled={busy || !kit.camera_available}
                    value={kit.view}
                    onChange={(e) => send(e.target.value)}
                  >
                    <option value="view_auto">自动 · 导航跟车 / 停靠俯视</option>
                    <option value="view_follow">跟车</option>
                    <option value="view_top">俯视</option>
                    <option value="view_original">原视角</option>
                  </select>
                </label>
              )}
            </>
          }
        />
        <section className="card inspector runSteps">
          <header className="runInspectorHead">
            <span className="runInspectorIcon"><Activity /></span>
            <div>
              <h3>实时控制</h3>
              <small>选择试验并挂载场景</small>
            </div>
          </header>
          <div className="runQueue" data-active={ids.length > 0 || running || undefined}>
            <header className="runQueueHead">
              <span className="runQueueIcon"><ListOrdered /></span>
              <div className="runQueueText">
                <strong>执行队列 <em>{ids.length}</em></strong>
                <small>{ids.length > 0 ? `首项 ${ids[0]}` : '暂无待接续试验'}</small>
              </div>
              <button className="small runQueueManage" disabled={busy} onClick={manageQueue}>
                管理队列
              </button>
            </header>
            {queueProblem && <p role="alert" className="runQueueAlert">{queueProblem}</p>}
            {running && (
              <button className="runQueueAction" disabled={saving} onClick={() => setIds(null)}>
                停止后台接续
              </button>
            )}
            {!running && ids.length > 1 && (
              <label className="runQueueChain">
                <input
                  type="checkbox"
                  checked={chain}
                  disabled={!chain && (ids[0] !== name || busy || !!kit?.started || !!held)}
                  onChange={(e) => setChain(e.target.checked)}
                />
                通过后后台挂载下一项（关页后继续）
              </label>
            )}
            {queueNote && <small role="status" className="runQueueNote">{queueNote}</small>}
            {ids.length > 0 && ids[0] !== name && !held && !owned && !pending && (
              <button
                className="runQueueAction"
                disabled={busy}
                onClick={() => {
                  select(ids[0])
                  warn('')
                }}
              >
                选择首项
              </button>
            )}
          </div>
          <div className="runStep" data-step="1">
            <header className="stepHead">
              <span className="stepNo">1</span>
              <h3>选择试验</h3>
              <small className="stepMeta">
                已准备 {readyRuns.length} · 其他 {pastRuns.length}
              </small>
            </header>
            <select
              aria-label="试验记录"
              value={name}
              disabled={busy || owned || pending || !!held}
              onChange={(e) => {
                select(e.target.value)
                remember(e.target.value)
                warn('')
              }}
            >
              {!runs.some((r) => r.id === name) && <option value={name}>{name || '请先准备试验'}</option>}
              {[readyRuns, pastRuns].map(
                (group, i) =>
                  group.length > 0 && (
                    <optgroup key={i} label={i ? '其他记录 · 仅查看' : '可挂载的试验'}>
                      {group.map((r) => (
                        <option key={r.id} value={r.id}>
                          {r.id} · {labels[r.kind] || r.kind} · {labels[r.status] || r.status}
                        </option>
                      ))}
                    </optgroup>
                  ),
              )}
            </select>
            {listed && name && !owned && !held && !pending && !runs.some((r) => r.id === name) && (
              <p className="alert">当前试验已不在列表中，请刷新或选择其他试验。</p>
            )}
            {!held && !owned && !pending && (
              <button className="ghost small stepLink" disabled={busy} onClick={prepare}>
                {readyRuns.length ? '去准备其他试验' : '去试验与选型'}
              </button>
            )}
          </div>
          <div className="runStep" data-step="2">
            <header className="stepHead">
              <span className="stepNo">2</span>
              <h3>
                {pending
                  ? '等待挂载'
                  : owned
                    ? kit?.started
                      ? '运行控制'
                      : '确认启动'
                    : archived
                      ? '查看记录'
                      : '挂载场景'}
              </h3>
              {!archived && (
                <span className="stepMeta runChecks">
                  <span data-ok={!!kit?.online}>Isaac Sim · {connection}</span>
                  <span data-ok={!!bench || !!station?.online}>
                    {bench ? '动力学试验 · 无需导航' : '导航 · ' + (station?.online ? '在线' : '未连接')}
                  </span>
                </span>
              )}
            </header>
            <p role="status" className="flowNote">
              {phase}
            </p>
            {error && <p className="alert">{error}</p>}
            {pending && <p>取消自动挂载不会中断场景加载。</p>}
            {owned && !kit?.started && (
              <button
                className="primary wide"
                disabled={
                  busy ||
                  !!kit?.diagnosis ||
                  kit?.loading ||
                  kit?.timeline !== 'stopped' ||
                  (!bench && !station?.online)
                }
                onClick={() => send('play')}
              >
                启动仿真 <Play />
              </button>
            )}
            {owned && kit?.batch && (
              <button
                className="wide"
                disabled={busy || kit.timeline !== 'playing'}
                onClick={() => send(kit.pause_requested ? 'resume' : 'pause_after')}
              >
                {kit.pause_requested ? '继续批次' : '本目标完成后暂停'}
                <Pause />
              </button>
            )}
            {(owned || pending) && (
              <button className="wide monitorAbort" disabled={busy} onClick={() => send('abort')}>
                {pending ? '取消自动挂载' : '中止试验'}
                <Square />
              </button>
            )}
            {busy ? (
              <p>等待控制回执，请勿重复操作。</p>
            ) : (
              owned && <p>请勿在单趟中暂停时间线。卸载试验后，Studio 只停止自己启动且场景未变的播放。</p>
            )}
            <RvizControl station={station} />
            {!owned &&
              !pending &&
              !archived &&
              name &&
              (missing.length > 0 || !kit?.online || !kit.auto_ros || (!bench && !station?.online)) && (
                <button disabled={busy} onClick={environment}>
                  检查服务连接
                </button>
              )}
            {!held && !owned && !pending && !archived && !!name && (
              <>
                <button
                  className="primary wide"
                  disabled={busy || !usable || !kit?.auto_ros || (!bench && !station?.online)}
                  onClick={() => send('setup')}
                >
                  {nativeRobot ? '打开场景并加载原车' : '打开场景并挂载'}
                </button>
                <p>
                  {nativeRobot
                    ? 'Isaac Sim 将在项目起点加载所选模型。请核对放置与碰撞空间。'
                    : bench
                      ? '挂载时复核单车验收与轮速记录。'
                      : '挂载时自动请求导航服务。'}
                  挂载后需单独确认启动。
                </p>
                <details>
                  <summary>分步操作</summary>
                  <button className="wide" disabled={busy || !canOpen} onClick={() => send('open')}>
                    仅打开对应场景
                  </button>
                  <button
                    className="wide"
                    disabled={busy || !usable || !kit?.auto_ros || (!bench && !station?.online) || !kit.usd}
                    onClick={() => send('attach')}
                  >
                    {nativeRobot ? '加载原车到当前场景' : bench ? '挂载动力学试验' : '挂载并请求 ROS'}
                  </button>
                </details>
              </>
            )}
            {verified?.profiles.some((v) => v.physical) && (
              <p className="runHint">
                物理驱动 ·{' '}
                {verified.profiles
                  .filter((v) => v.physical)
                  .map((v) =>
                    v.supplier_name ? '原车关节驱动 · ' + v.supplier_name : '自建 PhysX · ' + models[v.model],
                  )
                  .filter((v, i, a) => a.indexOf(v) === i)
                  .join('、')}
                。挂载时检查物理机构，启动后读取实测反馈。
              </p>
            )}
            {verified && (
              <details className="runPreflight">
                <summary>
                  {nativeRobot
                    ? verified.scope
                    : '输入校验通过 · ' + verified.scope + ' ' + verified.count + ' 项'}
                </summary>
                {verified.profiles.map((v, i) => (
                  <p key={i}>
                    {v.robot} · {v.physical && !v.supplier_name && '自建 PhysX · '}
                    {v.supplier_name &&
                      v.supplier_name + (v.physical ? ' · 原车关节驱动 · ' : ' · 等效驱动 · ')}
                    {models[v.model] || v.model} {v.count > 1 ? '× ' + v.count : ''}
                    <br />
                    {v.planner.toUpperCase()} / {v.controller.toUpperCase()} ·{' '}
                    {policies[v.policy] || v.policy}
                    {v.requested_mm > 0 && (
                      <>
                        <br />
                        切入设定 {v.requested_mm} mm · 初始规划 {v.planned_mm} mm
                      </>
                    )}
                  </p>
                ))}
                <small>
                  {nativeRobot
                    ? '已核对场景和车辆根文件。挂载时由 Isaac Sim 检查依赖、碰撞体和关节。'
                    : '仅核对已保存的输入。场景锚点、实际运动和停车精度由仿真及验收确认。'}
                </small>
              </details>
            )}
            {record?.metrics['试验来源'] && (
              <p className="runHint">
                试验来源 · {record.metrics['试验来源']}
                <br />
                <small>使用准备时保存的配置。修改设计后需要重新准备。</small>
              </p>
            )}
          </div>
          {!owned && !pending && record && (
            <div className="runFoot">
              <button
                className={archived ? 'primary' : 'ghost'}
                disabled={busy}
                onClick={() => history(name)}
              >
                {archived ? '查看本次结果' : '查看试验记录'}
              </button>
              <button
                className="ghost"
                hidden={!['single', 'batch'].includes(record.kind)}
                disabled={busy}
                onClick={() => send('repeat')}
              >
                按原配置新建试验
              </button>
            </div>
          )}
        </section>
        <div className="monitorDetails">
          <section className="card padded livePanel">
            <div className="bar">
              <h3>
                <Activity /> 运行数据
              </h3>
              <span className="liveState" data-ok={!!kit?.online}>
                {owned ? '试验已挂载' : connection}
              </span>
              <button
                className="ghost small"
                disabled={busy}
                onClick={() => {
                  warn('')
                  refresh((n) => n + 1)
                }}
              >
                <RefreshCw />
                刷新
              </button>
            </div>
            {owned && kit?.supply && (
              <section className="liveBlock">
                <h3>双车补料 · {kit.supply.occupied ? '交接位已锁定' : '交接位未占用'}</h3>
                <p>B 路线 · {kit.supply.stations.join(' → ')}</p>
                {kit.supply.events.map((e) => (
                  <p key={e.label}>
                    {(e.stamp_ns / 1e9).toFixed(2)} s · {e.label}
                  </p>
                ))}
                {kit.supply.action === 'reserve' && kit.supply.standby && (
                  <button
                    disabled={busy || kit.timeline !== 'playing'}
                    onClick={() => {
                      if (confirm('确认备用位可用并预约 ' + kit.supply!.standby + '？'))
                        send('supply_alternate')
                    }}
                  >
                    预约备用位 · {kit.supply.standby}
                  </button>
                )}
                {kit.supply.action ? (
                  <button
                    className="primary"
                    disabled={busy || kit.timeline !== 'playing'}
                    onClick={() => {
                      if (confirm('请核实实际状态后确认：' + kit.supply!.label))
                        send('supply_' + kit.supply!.action)
                    }}
                  >
                    {kit.supply.label}
                    {kit.supply.action === 'reserve' ? ' · ' + kit.supply.stations[3] : ''}
                  </button>
                ) : (
                  <p>
                    {kit.supply.events.length < 8 ? '等待车辆到位 · ' : ''}
                    {kit.supply.label}
                  </p>
                )}
              </section>
            )}
            {kit?.diagnosis ? (
              <div className="alert">
                <strong>{kit.diagnosis.title}</strong>
                <p>{kit.diagnosis.fault}</p>
                <p>
                  建议检查 · {kit.diagnosis.page} · {kit.diagnosis.action}
                </p>
              </div>
            ) : (
              !progress && kit?.message && <p>{kit.message}</p>
            )}
            {kit?.online ? (
              <>
                <div className="blocks">
                  <div>
                    <small>时间线</small>
                    <strong>{{ playing: '运行', paused: '暂停', stopped: '已停止' }[kit.timeline]}</strong>
                  </div>
                  <div>
                    <small>控制状态</small>
                    <strong>
                      {pending
                        ? '等待挂载'
                        : owned
                          ? 'Studio 任务'
                          : kit.busy
                            ? '其他任务占用'
                            : kit.loading
                              ? '加载中'
                              : '空闲'}
                    </strong>
                  </div>
                  <div>
                    <small>Auto ROS</small>
                    <strong>{bench ? '无需导航' : kit.auto_ros ? '开启' : '关闭'}</strong>
                  </div>
                </div>
                <p className="path">当前 USD · {kit.usd?.split('/').at(-1) || '未打开根场景'}</p>
                {kit.queue && (
                  <section className="telemetry">
                    <h3>
                      {kit.batch ? '批次序号' : '巡回已完成'} {kit.queue.number} / {kit.queue.total}　·　
                      {kit.queue.target}
                    </h3>
                    <p>
                      {kit.queue.variant}　/　{kit.member}　·　
                      {kit.queue.paused
                        ? '已暂停 · 请保持物理时间线运行'
                        : kit.queue.evaluating
                          ? '等待本目标验收'
                          : kit.pause_requested
                            ? '本目标结束后暂停'
                            : kit.timeline === 'playing'
                              ? '执行中'
                              : '已挂载'}
                    </p>
                    {kit.queue.upcoming.length > 0 && <p>后续目标　{kit.queue.upcoming.join(' → ')}</p>}
                  </section>
                )}
              </>
            ) : progress ? (
              <p>Studio 会自动检查连接，无需重复操作。</p>
            ) : (
              <div className="liveIdle">
                {!kit?.message && <p>仿真引擎未连接。按下面几步接通后即可看到实时数据。</p>}
                <ul className="liveCheck">
                  <li data-ok={!!kit?.online}>
                    <strong>{kit?.online ? '连接正常' : '未连接到 Isaac Sim'}</strong>
                    <small>
                      {kit?.online
                        ? '可读取场景、时间线与车辆数据。'
                        : '先启动 Isaac Sim，再在 Kit 中启用 MRP Studio 连接。'}
                    </small>
                  </li>
                  <li data-ok={!!bench || !!station?.online}>
                    <strong>
                      {bench ? '动力学试验 · 无需导航' : station?.online ? '导航服务在线' : '导航服务未连接'}
                    </strong>
                    <small>
                      {bench ? '本试验只核对单车动力学。' : '挂载时自动请求导航服务，缺失会阻止启动。'}
                    </small>
                  </li>
                  <li data-ok={!!kit?.usd}>
                    <strong>{kit?.usd ? '场景已打开' : '场景尚未打开'}</strong>
                    <small>在实时控制区第 2 步执行「打开场景并挂载」。</small>
                  </li>
                </ul>
                <div className="blocks">
                  <div>
                    <small>试验状态</small>
                    <strong>{record ? labels[record.status] || record.status : '未选择'}</strong>
                  </div>
                  <div>
                    <small>时间线</small>
                    <strong>—</strong>
                  </div>
                  <div>
                    <small>实时率 RTF</small>
                    <strong>—</strong>
                  </div>
                </div>
                {verified && (
                  <div className="liveInput">
                    <h3>
                      试验输入<small>挂载前预检</small>
                    </h3>
                    <ul className="liveRows">
                      <li>
                        <span>校验范围</span>
                        <strong>
                          {verified.scope} · {verified.count} 项
                        </strong>
                      </li>
                      {verified.profiles.map((v, i) => (
                        <li key={i}>
                          <span>
                            {v.robot} · {v.supplier_name || models[v.model] || v.model}
                          </span>
                          <strong>
                            {v.planner.toUpperCase()} / {v.controller.toUpperCase()} ·{' '}
                            {policies[v.policy] || v.policy}
                          </strong>
                        </li>
                      ))}
                      <li>
                        <span>导航组件</span>
                        <strong>
                          {station?.online
                            ? verified.packages.length + ' 项已安装'
                            : verified.packages.length + ' 项待连接核对'}
                        </strong>
                      </li>
                    </ul>
                  </div>
                )}
                {record && (
                  <p className="liveMeta">记录更新 · {new Date(record.mtime * 1000).toLocaleString()}</p>
                )}
              </div>
            )}
            {record && Object.keys(record.metrics).length > 0 && (
              <div className="liveSummary">
                <h3>
                  记录摘要
                  <small>{labels[record.status] || record.status}</small>
                </h3>
                <ul className="liveRows">
                  {Object.entries(record.metrics).map(([key, value]) => (
                    <li key={key}>
                      <span>{key}</span>
                      <strong>{value}</strong>
                    </li>
                  ))}
                </ul>
              </div>
            )}
          </section>
          <section className="card padded livePanel monitorVehicles">
            <div className="bar">
              <h3>
                <CarFront />
                车辆状态
              </h3>
            </div>
            <CostmapInspector
              run={name}
              member={owned ? kit?.member || '' : ''}
              robots={owned ? kit?.vehicles.map((v) => v.robot) || [] : []}
              unsupported={!!bench || !!(owned && kit?.supplier)}
            />
            {(!owned || !kit?.online || (!kit.supplier && !kit.vehicles.length)) && (
              <div className="vehicleEmpty">
                <span>
                  <CarFront />
                </span>
                <strong>{owned ? '等待车辆遥测' : '尚未挂载试验'}</strong>
                <p>
                  {owned
                    ? '场景已挂载，正在等待车辆反馈位置、速度与阶段误差。'
                    : '挂载试验并连接仿真引擎后，这里会显示车辆位置、速度、阶段误差与实时率。'}
                </p>
                {!owned && (
                  <ol>
                    <li>选择并准备试验</li>
                    <li>连接仿真引擎</li>
                    <li>打开场景并挂载</li>
                  </ol>
                )}
              </div>
            )}
            {owned && kit?.supplier && (
              <section className="telemetry">
                <h3>
                  {kit.supplier.model} · {kit.supplier.phase}
                </h3>
                <p>跟踪刚体 {kit.supplier.body}</p>
                <p>
                  仿真 {kit.supplier.seconds.toFixed(2)} s　水平行程 {kit.supplier.travel.toFixed(3)} m
                </p>
                {Object.entries(kit.supplier.rates).map(([k, v]) => (
                  <small key={k}>
                    {k} 目标 {v} rad/s　
                  </small>
                ))}
              </section>
            )}
            {owned &&
              kit?.online &&
              kit.vehicles.map((v) => (
                <section className="telemetry" key={v.robot}>
                  <h3>
                    {v.robot} · {v.physical && !v.supplier_name && '自建 PhysX · '}
                    {v.supplier_name &&
                      v.supplier_name + (v.physical ? ' · 原车关节驱动 · ' : ' · 等效驱动 · ')}
                    {models[v.model] || v.model} · {phases[v.phase] || v.phase}
                  </h3>
                  <p>
                    {v.progress && (
                      <strong>
                        第 {v.progress.cycle} 圈 · {v.progress.target} · {v.progress.number}/
                        {v.progress.total} 段 ·{' '}
                        {v.progress.waiting
                          ? '等待工位放行'
                          : v.phase === 'done'
                            ? v.progress.number === v.progress.total
                              ? '已停放'
                              : '本站到达'
                            : '执行中'}
                        <br />
                      </strong>
                    )}
                    {v.connected ? 'ROS 已连接' : '等待 ROS'} · 仿真 {v.seconds.toFixed(2)} s ·{' '}
                    {actions[v.mode] || v.mode}
                    {v.phase_s != null && <> · 本阶段 {v.phase_s.toFixed(1)} s</>}
                  </p>
                  {v.wait && (
                    <p className="flowNote">
                      {v.wait} · {(v.wait_s ?? 0).toFixed(1)} s
                      {v.retreat && (
                        <>
                          {' '}
                          · 退让位 (
                          {v.retreat.bay
                            .slice(0, 2)
                            .map((n) => n.toFixed(2))
                            .join('，')}
                          ) m · 恢复用时 {Math.max(0, v.seconds - v.retreat.since).toFixed(1)} / 45 s
                        </>
                      )}
                      {v.wait.includes('持续阻塞') && (
                        <>
                          <br />
                          检查通道净宽和退让位，调整后重新准备试验。
                        </>
                      )}
                    </p>
                  )}
                  {v.request && reasons[v.request] && (
                    <p>导航请求 · {reasons[v.request]}。实际运动请核对实测速度。</p>
                  )}
                  {v.minimum && (
                    <p>
                      累计最小净距下界　
                      {v.minimum.static != null && <>环境 {v.minimum.static} mm　</>}
                      {v.minimum.peer != null && <>车辆 {v.minimum.peer} mm</>}
                    </p>
                  )}
                  <div className="blocks">
                    <div>
                      <small>实测速度</small>
                      <strong>{Math.hypot(v.measured[0], v.measured[1]).toFixed(3)} m/s</strong>
                    </div>
                    <div>
                      <small>车身中心 X / Y（m）</small>
                      <strong>
                        {v.center
                          .slice(0, 2)
                          .map((n) => n.toFixed(3))
                          .join(' / ')}
                      </strong>
                    </div>
                    <div>
                      <small>朝向</small>
                      <strong>{angle(v.center[2])}</strong>
                    </div>
                  </div>
                  <div className="blocks">
                    <div>
                      <small>阶段目标距离</small>
                      <strong>{v.error_mm.toFixed(2)} mm</strong>
                    </div>
                    <div>
                      <small>阶段航向误差</small>
                      <strong>{v.error_deg.toFixed(3)}°</strong>
                    </div>
                    <div>
                      <small>实时率 RTF</small>
                      <strong>{v.rtf == null ? '—' : (v.rtf * 100).toFixed(1) + '%'}</strong>
                    </div>
                  </div>
                  <p>阶段误差按当前导航、切入或退出目标计算，非最终验收结果。</p>
                  <div className="table">
                    <table>
                      <thead>
                        <tr>
                          <th>速度</th>
                          <th>纵向 m/s</th>
                          <th>横向 m/s</th>
                          <th>角速度 rad/s</th>
                        </tr>
                      </thead>
                      <tbody>
                        {[v.demand, v.drive, v.measured].map(
                          (values, i) =>
                            values && (
                              <tr key={i}>
                                <td>{['指令', '驱动', '实测'][i]}</td>
                                {values.map((x, j) => (
                                  <td key={j}>{x.toFixed(3)}</td>
                                ))}
                              </tr>
                            ),
                        )}
                      </tbody>
                    </table>
                  </div>
                  {v.velocity_gap != null && <p>轮式里程计与刚体速度差　{v.velocity_gap.toFixed(3)} m/s</p>}
                  {v.physical && v.target_rates && (
                    <p>
                      目标轮速 rad/s　
                      {v.target_rates.map((n) => n.toFixed(2)).join('　')}
                    </p>
                  )}
                  <p>
                    {v.physical ? '实测轮速' : '轮速'} rad/s　
                    {v.wheels.map((n) => n.toFixed(2)).join('　')}
                  </p>
                  {v.steer.length > 0 && <p>舵角　{v.steer.map(angle).join('　')}</p>}
                </section>
              ))}
          </section>
          <SessionLog
            values={{
              试验: name,
              引擎: kit ? connection : undefined,
              时间线: kit?.online
                ? { playing: '运行中', paused: '已暂停', stopped: '已停止' }[kit.timeline]
                : undefined,
              阶段: phase,
              目标: kit?.queue && `${kit.queue.number}/${kit.queue.total} · ${kit.queue.target}`,
              消息: kit?.message !== phase ? kit?.message : undefined,
              异常:
                error ||
                kit?.diagnosis?.fault ||
                (!kit?.error_run || kit.error_run === name ? kit?.load_error : undefined),
            }}
          />
        </div>
      </div>
    </div>
  )
}

type Camera = { id: string; path: string }
function CameraFeed({ id, stop }: { id: string; stop: () => void }) {
  const [src, show] = useState('')
  const [error, warn] = useState('')
  useEffect(() => {
    const c = new AbortController()
    let timer = 0,
      url = '',
      empty = 0
    async function next() {
      try {
        const res = await request('cameras/' + id, undefined, c.signal)
        if (res.status === 204) {
          if (++empty > 30) throw Error('未收到原生帧，请检查 Kit 渲染设置')
        } else {
          const frame = await res.blob()
          if (c.signal.aborted) return
          empty = 0
          if (url) URL.revokeObjectURL(url)
          url = URL.createObjectURL(frame)
          show(url)
        }
        if (!c.signal.aborted) timer = window.setTimeout(next, 250)
      } catch (e) {
        if (!c.signal.aborted) warn(message(e))
      }
    }
    void next()
    return () => {
      c.abort()
      clearTimeout(timer)
      if (url) URL.revokeObjectURL(url)
    }
  }, [id])
  return (
    <>
      {src && !error ? <img src={src} alt="Kit 原生相机" /> : <small>{error || '等待原生画面…'}</small>}
      <button className="stopCamera" onClick={stop}>
        停止相机
      </button>
    </>
  )
}
function useWindowShare() {
  const video = useRef<HTMLVideoElement>(null)
  const [active, setActive] = useState(false)
  const [requesting, wait] = useState(false)
  const [error, warn] = useState('')
  function stop(el: HTMLVideoElement) {
    const stream = el.srcObject as MediaStream | null
    el.srcObject = null
    stream?.getTracks().forEach((track) => track.stop())
  }
  useEffect(() => {
    const el = video.current!
    return () => stop(el)
  }, [])
  async function toggle() {
    const el = video.current!
    warn('')
    if (active) {
      stop(el)
      setActive(false)
      return
    }
    if (!window.isSecureContext) return warn('当前地址不允许共享。请通过 HTTPS 或 localhost 打开 Studio。')
    if (!navigator.mediaDevices?.getDisplayMedia)
      return warn('浏览器不支持窗口共享，请用独立浏览器打开，或使用原生视口。')
    wait(true)
    let attached = false
    let stream: MediaStream | undefined
    try {
      stream = await navigator.mediaDevices.getDisplayMedia({
        video: { displaySurface: 'window' },
        audio: false,
      })
      if (video.current !== el) return stream.getTracks().forEach((t) => t.stop())
      const track = stream.getVideoTracks()[0]
      if (!track || track.readyState === 'ended') throw new Error('没有可用的视频轨道')
      el.srcObject = stream
      attached = true
      track.onended = () => {
        if (el.srcObject !== stream) return
        stop(el)
        setActive(false)
      }
      setActive(true)
      await el.play()
    } catch (e) {
      stream?.getTracks().forEach((t) => t.stop())
      if (video.current !== el || (attached && el.srcObject !== stream)) return
      stop(el)
      setActive(false)
      const name = e instanceof Error ? e.name : ''
      const reasons: Record<string, string> = {
        NotAllowedError: '已取消或权限被拒绝。请检查浏览器、系统录屏权限及页面共享策略。',
        NotReadableError: '系统无法采集该窗口，请检查录屏权限或远程桌面会话。',
        InvalidStateError: '请在当前活动标签页重新点击共享。',
        NotFoundError: '未找到可共享画面。远程 Isaac 请使用原生视口预览。',
      }
      warn(reasons[name] || `共享失败：${message(e)}`)
    } finally {
      wait(false)
    }
  }
  return { video, active, requesting, error, toggle }
}
function ExtraWindow({ slot, cameras }: { slot: number; cameras: Camera[] }) {
  const [camera, choose] = useState('')
  const source = cameras.find((c) => c.id === camera)
  const { video, active, requesting, error, toggle } = useWindowShare()
  return (
    <div className="extraWindow">
      <video hidden={!active} ref={video} autoPlay muted playsInline />
      {source ? (
        <CameraFeed key={source.id} id={source.id} stop={() => choose('')} />
      ) : (
        <div className="feedChoice">
          {!active && cameras.length > 0 && (
            <select
              aria-label={'副屏 ' + slot + ' 原生相机'}
              value=""
              disabled={requesting}
              onChange={(e) => choose(e.target.value)}
            >
              <option value="" disabled>
                选择原生相机 · {slot}
              </option>
              {cameras.map((c) => (
                <option key={c.id} value={c.id}>
                  {c.path}
                </option>
              ))}
            </select>
          )}
          <button disabled={requesting} onClick={toggle}>
            {active ? '停止共享' : requesting ? '等待授权…' : '选择窗口'} · {slot}
          </button>
          {error && <small role="alert">{error}</small>}
        </div>
      )}
    </div>
  )
}

function Viewport({
  online,
  head,
  progress,
  status,
  loadError,
  launch,
  busy,
}: {
  loadError?: string
  online: boolean
  head?: ReactNode
  progress: string
  status?: Kit
  launch: () => void
  busy: boolean
}) {
  const [count, setCount] = useState(1)
  const [cameras, list] = useState<Camera[]>([])
  const [scanning, scan] = useState(false)
  useEffect(() => {
    list([])
    scan(false)
  }, [online, status?.usd, status?.controlled, status?.run])
  useEffect(() => {
    if (!scanning) return
    const c = new AbortController()
    api<Camera[]>('cameras', undefined, c.signal)
      .then((rows) => {
        if (!c.signal.aborted) {
          list(rows)
          warn(rows.length ? '' : '场景中未发现可用相机，请先挂载试验')
        }
      })
      .catch((e) => {
        if (!c.signal.aborted) warn(message(e))
      })
      .finally(() => {
        if (!c.signal.aborted) scan(false)
      })
    return () => c.abort()
  }, [scanning])
  const panel = useRef<HTMLDivElement>(null)
  const [full, setFull] = useState(false)
  useEffect(() => {
    const sync = () => setFull(document.fullscreenElement === panel.current)
    document.addEventListener('fullscreenchange', sync)
    return () => document.removeEventListener('fullscreenchange', sync)
  }, [])
  const [native, enable] = useState(false)
  const image = useRef<HTMLImageElement>(null)
  useEffect(() => {
    if (!native || !online) {
      enable(false)
      return
    }
    const c = new AbortController()
    let timer: number,
      url = ''
    async function next() {
      try {
        const res = await request('viewport', undefined, c.signal)
        const blob = await res.blob()
        if (c.signal.aborted || !image.current) return
        if (url) URL.revokeObjectURL(url)
        url = URL.createObjectURL(blob)
        image.current.src = url
        timer = window.setTimeout(next, 250)
      } catch (e) {
        if (!c.signal.aborted) {
          warn(message(e))
          enable(false)
        }
      }
    }
    next()
    return () => {
      c.abort()
      clearTimeout(timer)
      if (url) URL.revokeObjectURL(url)
    }
  }, [native, online])
  const [note, warn] = useState('')
  const { video, active, requesting, error, toggle } = useWindowShare()
  return (
    <div className="stagePanel" ref={panel}>
      <div className="stageHead">
        {head}
        <div className="stageActions">
          {status?.can_launch && (
            <button className="primary" disabled={busy} onClick={launch}>
              启动 Isaac Sim
            </button>
          )}
          <button
            className={native || active || !online ? undefined : 'primary'}
            disabled={!online || active || requesting}
            onClick={() => {
              warn('')
              enable(!native)
            }}
          >
            {native ? '停止视口预览' : '预览仿真视口'}
          </button>
          <button
            disabled={requesting}
            onClick={() => {
              enable(false)
              warn('')
              void toggle()
            }}
          >
            {active ? '停止窗口预览' : requesting ? '等待选择窗口…' : '共享 Isaac 窗口'}
          </button>
        </div>
      </div>
      {!native && error && (
        <p role="alert" className="shareError">
          {error}
        </p>
      )}
      {requesting && (
        <p role="status">
          请在浏览器弹窗中选择窗口。仅能共享浏览器所在桌面的窗口，远程 Isaac 请用「预览仿真视口」。
        </p>
      )}
      {progress && (
        <div className="engineProgress">
          <strong role="status">{progress}</strong>
          <progress aria-label="引擎与场景加载" max={100} value={status?.scene_progress ?? undefined} />
          <span>
            {status?.scene_progress != null && `文件 ${status.scene_progress}% · `}
            {status?.elapsed != null ? `已等待 ${status.elapsed} 秒` : '自动重连中'}
          </span>
        </div>
      )}
      {loadError && (
        <p role="alert" className="alert">
          {loadError}
        </p>
      )}
      {status?.launch_failed && (
        <p role="alert" className="alert">
          {status.message}
        </p>
      )}
      <div className="stageBody">
      <div className="monitorViews">
        <div className="segment" role="group" aria-label="画面数量">
          {[1, 2, 4].map((n) => (
            <button
              key={n}
              aria-pressed={count === n}
              className={count === n ? 'selected' : ''}
              onClick={() => setCount(n)}
            >
              {n} 画面
            </button>
          ))}
        </div>
        {count > 1 && (
          <>
            <button disabled={!online || scanning} onClick={() => scan(true)}>
              {scanning ? '正在读取…' : '读取原生相机'}
            </button>
            <small>副屏可独立取帧或共享窗口，多路渲染可能降低实时率。</small>
          </>
        )}
        {document.fullscreenEnabled && (
          <button
            className="small"
            onClick={() => {
              const action = full ? document.exitFullscreen() : panel.current!.requestFullscreen()
              action.catch(() => warn('浏览器未允许全屏'))
            }}
          >
            {full ? '退出全屏' : '全屏'}
          </button>
        )}
      </div>
        <div className="stageFrame" data-count={count}>
        <div className="mainFeed">
          <img ref={image} hidden={!native} alt="仿真视口当前帧" />
          <video hidden={!active} ref={video} muted playsInline autoPlay controls />
          {!native && !active && (
            <div className="stageIdle">
              <MonitorPlay />
              <strong>{progress || (online ? '仿真画面未开启' : '等待 Isaac Sim 连接')}</strong>
              <p>
                {progress
                  ? '正在自动检查状态，请勿重复启动或挂载。'
                  : online
                    ? '点击「预览仿真视口」抓取画面，或共享 Isaac 应用程序窗口。'
                    : status?.can_launch
                      ? '可点击上方「启动 Isaac Sim」，已有实例请等待连接。'
                      : status?.launch_configured
                        ? status.message
                        : '请启动 Isaac Sim 并启用 Studio 扩展。启动 Studio 时可用 --isaac-sim 配置启动脚本。'}
              </p>
            </div>
          )}
        </div>
        {Array.from({ length: count - 1 }, (_, i) => (
          <ExtraWindow key={i} slot={i + 2} cameras={cameras} />
        ))}
      </div>
      </div>
      <p className="stageNote">
        {note ||
          (native
            ? '按帧获取仿真视口，可能降低仿真实时率；长时间验收建议停止预览。'
            : '视口预览按需开启；应用窗口共享需在浏览器弹窗中选择 Isaac Sim 窗口。切页自动停止。')}
      </p>
    </div>
  )
}
