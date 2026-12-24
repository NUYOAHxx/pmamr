import { useEffect, useRef, useState } from 'react'
import {
  Activity,
  BookOpen,
  ChartNoAxesCombined,
  ChevronDown,
  FolderOpen,
  Hexagon,
  House,
  Layers3,
  ListChecks,
  Monitor,
  PanelLeftClose,
  PanelLeftOpen,
  Settings2,
} from 'lucide-react'
import { api, type Station } from './api'
import './shell.css'

export const isDesign = (page: number) => [1, 6, 0, 12].includes(page)
const spaces = [
  [8, '工作首页', House],
  [6, '设计工作台', Layers3],
  [9, '试验中心', ListChecks],
  [5, '仿真运行', Monitor],
  [3, '结果分析', ChartNoAxesCombined],
  [2, '项目与资源', FolderOpen],
  [10, '系统设置', Settings2],
  [7, '使用指南', BookOpen],
] as const

type Navigation = { page: number; nav: (page: number) => void }
export function Sidebar({
  page,
  nav,
  compact,
  toggle,
}: Navigation & { compact: boolean; toggle: () => void }) {
  const current = isDesign(page) ? 6 : [4, 11].includes(page) ? 9 : page
  const lastDesign = useRef(1)
  useEffect(() => {
    if (isDesign(page)) lastDesign.current = page
  }, [page])
  return (
    <aside className="rail">
      <div className="brand">
        <Hexagon />
        <span>
          MRP <em>Studio</em>
        </span>
      </div>
      <nav aria-label="工作空间">
        {spaces.map(([id, name, Icon]) => (
          <button
            key={id}
            title={name}
            aria-label={name}
            className={current === id ? 'active' : ''}
            aria-current={current === id ? 'page' : undefined}
            onClick={() => nav(id === 6 ? lastDesign.current : id)}
          >
            <Icon />
            <span>{name}</span>
          </button>
        ))}
      </nav>
      <div className="railFoot">
        <button
          onClick={toggle}
          aria-expanded={!compact}
          aria-label={compact ? '展开导航' : '收起导航'}
          title={compact ? '展开导航' : '收起导航'}
        >
          {compact ? <PanelLeftOpen /> : <PanelLeftClose />}
          <span>收起导航</span>
        </button>
      </div>
    </aside>
  )
}

export type EngineStatus = {
  online: boolean
  starting?: boolean
  operation?: { run: string; phase: string }
  waiting?: boolean
  timeline?: string
  busy?: boolean
  controlled?: boolean
  run?: string
  message?: string
  scene_phase?: string
  scene_progress?: number | null
  loading?: boolean
  usd?: string
  elapsed?: number
}

export function useEngine(page: number) {
  const [engine, setEngine] = useState<EngineStatus>()
  function reportEngine(state?: EngineStatus) {
    // Only forward fields used by the shell. High-frequency vehicle telemetry stays in the monitor.
    const summary = state && {
      online: state.online,
      starting: state.starting,
      operation: state.operation,
      waiting: state.waiting,
      timeline: state.timeline,
      busy: state.busy,
      controlled: state.controlled,
      run: state.run,
      message: state.message,
      scene_phase: state.scene_phase,
      scene_progress: state.scene_progress,
      loading: state.loading,
      usd: state.usd,
      elapsed: state.elapsed,
    }
    setEngine((previous) => (JSON.stringify(previous) === JSON.stringify(summary) ? previous : summary))
  }
  const monitoring = page === 5
  useEffect(() => {
    // Simulation already polls Kit while the monitor is visible.
    if (monitoring) return
    const ctrl = new AbortController()
    let timer: number
    async function poll() {
      try {
        const state = await api<EngineStatus>('kit', undefined, ctrl.signal)
        if (!ctrl.signal.aborted) reportEngine(state)
      } catch {
        if (!ctrl.signal.aborted) reportEngine({ online: false, message: '暂时无法读取引擎状态' })
      }
      if (!ctrl.signal.aborted) timer = window.setTimeout(poll, 3000)
    }
    poll()
    return () => {
      ctrl.abort()
      clearTimeout(timer)
    }
  }, [monitoring])
  return { engine, reportEngine }
}

type MemoryUsage = { used: number; total: number }
type Usage = {
  cpu: number | null
  memory: MemoryUsage | null
  gpus: (MemoryUsage & { index: number; utilization: number })[]
}
function HostResources() {
  const [usage, set] = useState<Usage>()
  const [failed, fail] = useState(false)
  useEffect(() => {
    const ctrl = new AbortController()
    let timer: number
    async function poll() {
      try {
        const value = await api<Usage>('host-usage', undefined, ctrl.signal)
        if (!ctrl.signal.aborted) {
          set(value)
          fail(false)
        }
      } catch {
        if (!ctrl.signal.aborted) fail(true)
      }
      if (!ctrl.signal.aborted) timer = window.setTimeout(poll, 3000)
    }
    void poll()
    return () => {
      ctrl.abort()
      clearTimeout(timer)
    }
  }, [])
  const memory = (m: MemoryUsage) => `${(m.used / 1024).toFixed(1)} / ${(m.total / 1024).toFixed(1)} GiB`
  return (
    <section className="hostUsage">
      <h3>Studio 主机</h3>
      {failed ? (
        <small>无法读取资源，请检查后台版本或连接。</small>
      ) : !usage ? (
        <small>采样中…</small>
      ) : (
        <dl>
          <div>
            <dt>CPU 使用率</dt>
            <dd>{usage.cpu == null ? (usage.memory ? '等待采样' : '不可用') : usage.cpu + '%'}</dd>
          </div>
          <div>
            <dt>内存</dt>
            <dd>{usage.memory ? memory(usage.memory) : '不可用'}</dd>
          </div>
          {!usage.gpus.length && (
            <div>
              <dt>NVIDIA GPU</dt>
              <dd>不可用</dd>
            </div>
          )}
          {usage.gpus.map((g) => (
            <div key={g.index}>
              <dt>
                GPU {g.index} · {g.utilization}%
              </dt>
              <dd>显存 {memory(g)}</dd>
            </div>
          ))}
        </dl>
      )}
    </section>
  )
}

export function SystemStatus({
  engine,
  station,
  nav,
}: {
  engine?: EngineStatus
  station?: Station
  nav: Navigation['nav']
}) {
  const panel = useRef<HTMLDetailsElement>(null)
  const [expanded, expand] = useState(false)
  useEffect(() => {
    function outside(e: PointerEvent) {
      if (panel.current && !panel.current.contains(e.target as Node)) panel.current.open = false
    }
    document.addEventListener('pointerdown', outside)
    return () => document.removeEventListener('pointerdown', outside)
  }, [])
  const phase = !engine
    ? '检查中'
    : engine.starting
      ? '启动中'
      : engine.operation
        ? '处理中'
        : engine.waiting
          ? '等待回执'
          : !engine.online
            ? '未连接'
            : engine.loading
              ? '加载中'
              : engine.timeline === 'playing'
                ? '运行中'
                : engine.controlled
                  ? '已挂载'
                  : '已连接'
  const progress = engine?.loading && engine.scene_progress != null ? ` ${engine.scene_progress}%` : ''
  const go = (page: number) => {
    if (panel.current) panel.current.open = false
    nav(page)
  }
  return (
    <details
      className="systemStatus"
      ref={panel}
      onToggle={(e) => expand(e.currentTarget.open)}
      onKeyDown={(e) => {
        if (e.key === 'Escape') {
          e.currentTarget.open = false
          e.currentTarget.querySelector('summary')?.focus()
        }
      }}
    >
      <summary aria-label="查看仿真环境状态">
        <Activity />
        <span data-ok={engine?.online}>
          Isaac Sim {phase}
          {progress}
        </span>
        <span data-ok={station?.online}>ROS 2 {station?.online ? '在线' : '离线'}</span>
        <ChevronDown />
      </summary>
      <section className="systemPanel card">
        <h3>仿真环境</h3>
        <dl>
          <div>
            <dt>Isaac Sim</dt>
            <dd>{phase}</dd>
          </div>
          <div>
            <dt>当前场景</dt>
            <dd title={engine?.usd}>{engine?.usd?.split('/').at(-1) || '—'}</dd>
          </div>
          <div>
            <dt>场景状态</dt>
            <dd>
              {engine?.operation?.phase || engine?.scene_phase || '—'}
              {progress}
            </dd>
          </div>
          <div>
            <dt>当前试验</dt>
            <dd>{engine?.operation?.run || (engine?.controlled && engine.run) || '—'}</dd>
          </div>
          <div>
            <dt>ROS 2 心跳</dt>
            <dd>{station?.online ? '在线' : station?.reason || '待检查'}</dd>
          </div>
          <div>
            <dt>RViz2 自动启动</dt>
            <dd>{!station?.online ? '未知' : station.rviz ? '开启' : '关闭'}</dd>
          </div>
        </dl>
        {engine?.elapsed != null &&
          (engine.loading || engine.starting || engine.operation || engine.waiting) && (
            <p>已等待 {engine.elapsed} 秒</p>
          )}
        {engine?.message && <p>{engine.message}</p>}
        {expanded && <HostResources />}
        <div className="actions">
          <button onClick={() => go(10)}>系统设置</button>
          <button className="primary" onClick={() => go(5)}>
            仿真运行
          </button>
        </div>
      </section>
    </details>
  )
}
