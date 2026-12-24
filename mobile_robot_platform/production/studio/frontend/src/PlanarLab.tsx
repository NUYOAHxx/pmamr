import { useEffect, useMemo, useRef, useState } from 'react'
import { createPortal } from 'react-dom'
import { api, download, message } from './api'
import { Download, Pause, Play, SkipBack, SkipForward, X } from 'lucide-react'
import PlanCanvas, { type Mark, type PathLine } from './PlanCanvas'
import type { AssemblyData } from './VehicleStage'
import type { Scene } from './api'
import './engineering.css'
import type { Props } from './Workspace'

const scenes: Record<string, string> = {
  project: '项目预演',
  straight: '空旷直线',
  corridor: '窄通道',
  corner: '90° 转弯',
  detour: '绕障',
  all: '全部四种工况',
}
function RunAlert({ text }: { text: string }) {
  const raw = text.trim()
  const lines = raw.split('\n')
  let head = lines[0]
  if (lines.length > 1 || /Traceback|File "|\.py", line|", line \d+/.test(head)) {
    const cut = head.search(/Traceback|File "|\.py", line|", line \d+/)
    if (cut > 0) head = head.slice(0, cut)
    head = head
      .replace(/[\w./-]+$/, '')
      .replace(/[：:]\s*$/, '')
      .trim()
  }
  const detail = raw.length > head.length + 4
  return (
    <div className="runAlert" role="alert">
      <strong>{head}</strong>
      {detail && (
        <details>
          <summary>查看技术详情</summary>
          <pre>{raw}</pre>
        </details>
      )}
    </div>
  )
}

type Line = number[][]
type Live = {
  members?: Live[]
  goal: number[]
  boxes: Line
  xy: Line
  plan: Line
  footprint?: Line
  yaw: number
  speed: number
  distance: number
  monitor?: [number, string]
}
type Trace = Live & { members?: Trace[]; samples: Line; precision?: { samples: Line } }
type ProjectMap = {
  reservations?: Record<string, { after: string[]; bay: number[] | null }>
  members?: {
    start: number[]
    center: number[]
    box: number[]
    model: string
    controller: string
    planner: string
    goal_mm: number
  }[]
  entries?: { gate: number[]; preferred_mm: number; back_m: number; lateral_m: number }[]
  disturbance?: { sigma_mm: number; delay_ms: number; loss_pct: number } | null
  key: string
  model: string
  width: number
  height: number
  resolution: number
  origin: number[]
  image: string
  start: number[]
  stops: [string, number[]][]
  continuous: boolean
  forward: number
  goal_mm: number
  stopped: boolean
}
type Job = {
  project?: ProjectMap
  state: string
  id: string
  planned: number
  scene: string
  motion?: Record<string, number>
  spec: {
    use_candidate?: boolean
    model: string
    planner: string
    controller: string
    tolerance_mm: number
    precision: boolean
  }
  error?: string
  live?: Live
  rows: {
    scene: string
    station?: string
    scan_stats?: { input: number; dropped: number; published: number }
    observation?: string
    yaw_error_rad?: number
    native_target_passed?: boolean
    peer_beams?: number
    traffic?: { event: string; seconds: number }[]
    navigation_passed: boolean
    navigation_outcome?: { center_error_m: number; yaw_error_rad: number; terminal_active: boolean } | null
    final_error_m: number
    precision?: {
      passed?: boolean
      corrected?: boolean
      gate_error_m?: number
      center_error_m?: number
      yaw_error_rad?: number
    }
    failures: string[]
  }[]
}
const names: Record<string, string> = {
  idle: '待命',
  running: '运行中',
  stopping: '停止中',
  cancelled: '已终止',
  error: '运行异常',
  finished: '已结束',
}
const noop = () => {}
function ProjectViewport({
  map,
  draft,
  current,
  flat,
  toggle,
  live,
  trace,
  frame,
}: {
  map: ProjectMap
  draft: Props['draft']
  current: boolean
  flat: boolean
  toggle: (v: boolean) => void
  live?: Live
  trace?: Trace
  frame: number
}) {
  const [focus, locate] = useState(0),
    [reset, home] = useState(0),
    [follow, track] = useState(false)
  const [assets, setAssets] = useState<{ key: string; scene: Scene; assembly: AssemblyData }>()
  const key = JSON.stringify([
    draft.source,
    draft.layout,
    draft.anchors,
    draft.model,
    draft.size,
    draft.structure,
    draft.vendor,
    current ? 'current' : map.key,
  ])
  const [failed, fail] = useState('')
  useEffect(() => {
    const ctrl = new AbortController()
    fail('')
    Promise.all([
      api<Scene>('scene/' + draft.source, draft.layout ?? null, ctrl.signal),
      api<AssemblyData>('assembly/parts', draft, ctrl.signal),
      draft.anchors
        ? api<{ ok: boolean; transform: number[] }>('registration', draft.anchors, ctrl.signal)
        : undefined,
    ])
      .then(([scene, assembly, fit]) => {
        if (fit) scene.map_from_world = fit.ok ? fit.transform : undefined
        if (!ctrl.signal.aborted) setAssets({ key, scene, assembly })
      })
      .catch(() => {
        if (!ctrl.signal.aborted) {
          setAssets(undefined)
          fail('场景装配载入失败，仅显示冻结地图。')
        }
      })
    return () => ctrl.abort()
  }, [key, current])
  const loaded = assets?.key === key ? assets : undefined
  const scene = useMemo<Scene>(
    () => ({
      ...loaded?.scene,
      key: loaded?.scene.key ?? map.key,
      origin: map.origin,
      width: map.width * map.resolution,
      height: map.height * map.resolution,
      resolution: map.resolution,
      png: map.image.split(',')[1],
      floor: loaded?.scene.floor ?? 0,
      defaults: loaded?.scene.defaults ?? null,
      solids: loaded?.scene.solids ?? [],
      faces: loaded?.scene.faces ?? [],
      roots: loaded?.scene.roots ?? [],
      anchors: loaded?.scene.anchors ?? [],
    }),
    [key, loaded, map.image],
  )
  const assembly = map.members ? undefined : loaded?.assembly
  const path = trace ? trace.samples.slice(0, frame + 1).map((r) => [r[1], r[2]]) : (live?.xy ?? [])
  const fine = trace?.precision?.samples.slice(0, Math.max(0, frame + 1 - trace.samples.length)) ?? []
  const base =
    fine.at(-1) ?? (path.length ? [...path.at(-1)!, trace?.samples[frame]?.[3] ?? live?.yaw ?? 0] : null)
  const [cx, cy] = assembly?.center ?? [0, 0],
    a = base?.[2] ?? 0
  const pose = base
    ? [base[0] + cx * Math.cos(a) - cy * Math.sin(a), base[1] + cx * Math.sin(a) + cy * Math.cos(a), a]
    : map.start
  const marks: Mark[] = [
    { layer: 'car', key: 'vehicle', title: '', pose, color: '#0071e3', assembly, locked: true },
    ...map.stops.map(([name, pose], i): Mark => ({
      layer: 'goal',
      key: 'goal' + i,
      title: i + 1 + ' · ' + name,
      pose,
      color: '#00756c',
      assembly,
      locked: true,
    })),
  ]
  const lines: PathLine[] = [
    { points: trace?.plan ?? live?.plan ?? [], color: '#6457b6', trace: true },
    { points: path, color: '#0671db', trace: true },
    { points: fine, color: '#d56802', trace: true },
  ]
  // Display only: select the latest real sample at this replay time. No pose integration.
  if (map.members) {
    marks.length = lines.length = 0
    const elapsed = trace?.samples[frame]?.[0] ?? Infinity
    map.members.forEach((m, i) => {
      const color = ['#0671db', '#b55512', '#00756c', '#8850ba'][i]
      const peer = trace?.members?.[i]
      const streaming = live?.members?.[i]
      const samples = peer?.samples.filter((row) => row[0] <= elapsed)
      const route = samples?.map((row) => row.slice(1, 3)) ?? streaming?.xy ?? []
      const a = samples?.at(-1)?.[3] ?? streaming?.yaw ?? m.start[2]
      const [x, y] = route.at(-1) ?? m.start
      const [bx, by, w, h] = m.box
      const dx = bx - (route.length ? 0 : m.center[0]),
        dy = by - (route.length ? 0 : m.center[1])
      const pose = [x + dx * Math.cos(a) - dy * Math.sin(a), y + dx * Math.sin(a) + dy * Math.cos(a), a]
      marks.push(
        {
          layer: 'car',
          key: i ? 'vehicle' + i : 'vehicle',
          title: `车 ${i + 1}`,
          pose,
          zone: [w, h],
          color,
          locked: true,
        },
        {
          layer: 'goal',
          key: 'goal' + i,
          title: `终点 ${i + 1}`,
          pose: map.stops[i][1],
          color,
          locked: true,
        },
      )
      lines.push({ points: route, color, trace: true })
    })
  }
  if (base && !map.members)
    marks.push({
      layer: 'stop',
      key: 'start',
      pose: map.start,
      title: '起点',
      color: '#00756c',
      locked: true,
    })
  map.entries?.forEach(({ gate }, i) => {
    marks.push({ layer: 'stop', key: 'gate' + i, pose: gate, title: '接管', color: '#d56802', locked: true })
    lines.push({ points: [gate, map.stops[i][1]], color: '#d56802' })
  })
  useEffect(() => {
    if (follow) locate((n) => n + 1)
  }, [follow, pose[0], pose[1]])
  return (
    <div className="rehearsalViewport">
      <PlanCanvas
        scene={scene}
        matrix={scene.map_from_world}
        flat={flat}
        marks={marks}
        lines={lines}
        active="vehicle"
        tool="preview"
        equipment={noop}
        pick={noop}
        hover={noop}
        commit={noop}
        face={noop}
        place={noop}
        focus={focus}
        reset={reset}
        layers={{
          map: true,
          solids: true,
          usd: !!loaded,
          labels: true,
          envelope: true,
          stop: true,
        }}
      />
      {current && failed && <small role="alert">{failed}</small>}
      <div className="viewportTools">
        {!current && <strong>历史回放</strong>}
        <div className="segment">
          {['三维', '二维'].map((l, i) => (
            <button
              key={l}
              aria-pressed={flat === !!i}
              className={flat === !!i ? 'selected' : ''}
              onClick={() => toggle(!!i)}
            >
              {l}
            </button>
          ))}
        </div>
        <button aria-pressed={follow} onClick={() => track(!follow)}>
          跟随车辆
        </button>
        <button
          onClick={() => {
            track(false)
            home(reset + 1)
          }}
        >
          全景
        </button>
      </div>
    </div>
  )
}
function MapView({ data, fine }: { data: Live; fine?: Line }) {
  const w = 5.65,
    h = 4.9,
    left = -1.25,
    top = -3.45
  const points = (p: Line) => p.map(([x, y]) => `${x},${-y}`).join(' ')
  const [zoom, scale] = useState(1)
  const [follow, track] = useState(true)
  const [x, y, angle] = fine?.at(-1) ?? [...(data.xy.at(-1) ?? [0, 0]), data.yaw]
  const center = follow && data.xy.length > 0
  const ox = center ? x : left + w / 2,
    oy = center ? -y : top + h / 2
  return (
    <>
      <div className="trialFacts">
        <button style={{ marginLeft: 0 }} disabled={zoom === 1} onClick={() => scale(zoom / 2)}>
          −
        </button>
        {zoom}×
        <button style={{ marginLeft: 0 }} disabled={zoom >= 8} onClick={() => scale(zoom * 2)}>
          ＋
        </button>
        {!!data.xy.length && (
          <label>
            <input type="checkbox" checked={follow} onChange={(e) => track(e.target.checked)} />
            跟随车辆
          </label>
        )}
      </div>
      <svg
        width="100%"
        viewBox={`${zoom === 1 ? left : ox - w / zoom / 2} ${zoom === 1 ? top : oy - h / zoom / 2} ${w / zoom} ${h / zoom}`}
        className="projectMap"
        style={{ background: '#f3f6fb', borderRadius: 12 }}
        aria-label="灰色障碍物、虚线规划路径、蓝色行驶轨迹、橙色精停轨迹"
      >
        {data.boxes.map(([l, b, r, t], i) => (
          <rect key={i} x={l} y={-t} width={r - l} height={t - b} fill="#a4afbf" />
        ))}
        {!!data.goal.length && (
          <circle
            cx={data.goal[0]}
            cy={-data.goal[1]}
            r=".1"
            fill="none"
            stroke="#253045"
            strokeWidth=".02"
          />
        )}
        <polyline
          points={points(data.plan)}
          fill="none"
          stroke="#7b61bd"
          strokeWidth=".04"
          strokeDasharray=".08 .04"
        />
        <polyline points={points(data.xy)} fill="none" stroke="#0671db" strokeWidth=".025" />
        {fine && <polyline points={points(fine)} fill="none" stroke="#d56802" strokeWidth=".03" />}
        {!!data.xy.length && (
          <g transform={`translate(${x},${-y}) rotate(${(-angle * 180) / Math.PI})`}>
            {data.footprint && (
              <polygon points={points(data.footprint)} fill="#2679e52b" stroke="#1961b8" strokeWidth=".015" />
            )}
            <path d="M.1 0 L-.08 -.07 L-.08 .07 Z" fill="#193553" />
          </g>
        )}
      </svg>
      <small>{data.xy.length > 0 && '　虚线：规划 · 蓝色：导航 · 橙色：精停 · 箭头：当前车姿'}</small>
    </>
  )
}
function SpeedPlot({ samples, frame, seek }: { samples: Line; frame: number; seek: (n: number) => void }) {
  const { paths, limit, duration } = useMemo(() => {
    const duration = Math.max(0.001, samples.at(-1)?.[0] ?? 0)
    const limit = samples.reduce(
      (m, row) => Math.max(m, Math.abs(row[4]), Math.abs(row[6] ?? 0), Math.abs(row[8] ?? 0)),
      0.01,
    )
    const paths = [6, 8, 4].map((col) =>
      samples
        .map((row, i) =>
          Number.isFinite(row[col])
            ? `${i && Number.isFinite(samples[i - 1][col]) ? 'L' : 'M'}${((600 * row[0]) / duration).toFixed(2)},${(55 - (50 * row[col]) / limit).toFixed(2)}`
            : '',
        )
        .join(' '),
    )
    return { paths, limit, duration }
  }, [samples])
  const at = Math.min(frame, samples.length - 1)
  const row = samples[at]
  const x = (600 * row[0]) / duration
  const dot = (col: number, color: string) =>
    Number.isFinite(row[col]) ? (
      <circle cx={x} cy={55 - (50 * row[col]) / limit} r="3.4" fill="#fff" stroke={color} strokeWidth="1.8" />
    ) : null
  return (
    <div className="speedPlot">
      <div className="speedLegend">
        <span className="speedLegendItem">
          <i style={{ background: '#824db7' }} />
          控制器
        </span>
        <span className="speedLegendItem">
          <i style={{ background: '#da7310' }} />
          平滑器
        </span>
        <span className="speedLegendItem">
          <i style={{ background: '#0671db' }} />
          车体
        </span>
        <small>±{limit.toFixed(2)} m/s · 点击曲线定位</small>
      </div>
      <svg
        viewBox="0 0 600 110"
        aria-label="导航速度曲线"
        preserveAspectRatio="none"
        onClick={(e) => {
          const b = e.currentTarget.getBoundingClientRect(),
            t = (duration * (e.clientX - b.left)) / b.width
          seek(
            samples.reduce(
              (best, r, i) => (Math.abs(r[0] - t) < Math.abs(samples[best][0] - t) ? i : best),
              0,
            ),
          )
        }}
      >
        <path d="M0 30H600M0 80H600" stroke="#e3e9f1" strokeWidth="1" />
        <path d="M0 55H600" stroke="#b8c4d2" strokeDasharray="3 3" />
        {paths.map((d, i) => (
          <path
            key={i}
            d={d}
            fill="none"
            stroke={['#824db7', '#da7310', '#0671db'][i]}
            strokeWidth={1.8 - i * 0.35}
            strokeLinejoin="round"
            strokeLinecap="round"
          />
        ))}
        <line x1={x} x2={x} y1="4" y2="106" stroke="#172d44" strokeWidth="1" opacity="0.55" />
        {dot(6, '#824db7')}
        {dot(8, '#da7310')}
        {dot(4, '#0671db')}
        {dot(4, '#0671db')}
      </svg>
    </div>
  )
}

function Replay({
  trace,
  map,
  frame,
  seek,
  onClose,
}: {
  trace: Trace
  map?: ProjectMap
  frame: number
  seek: (n: number) => void
  onClose?: () => void
}) {
  const [playing, setPlaying] = useState(false)
  const n = trace.samples.length,
    fine = trace.precision?.samples ?? [],
    total = Math.max(1, n + fine.length)
  useEffect(() => {
    if (!playing) return
    if (frame >= total - 1) {
      setPlaying(false)
      return
    }
    const step = total > 400 ? Math.ceil(total / 300) : 1
    const timer = window.setTimeout(() => seek(Math.min(total - 1, frame + step)), 40)
    return () => clearTimeout(timer)
  }, [playing, frame, total, seek])
  const r = trace.samples[Math.min(frame, n - 1)]
  if (!r) return <p>没有可回放的导航帧。</p>
  return (
    <div className="replayPanel">
      {!map && (
        <MapView
          data={{ ...trace, xy: trace.samples.slice(0, frame + 1).map((row) => [row[1], row[2]]), yaw: r[3] }}
          fine={fine.slice(0, Math.max(0, frame - n + 1))}
        />
      )}
      <div className="replayControls">
        <div className="replayTransport">
          <button
            type="button"
            aria-label="上一帧"
            title="上一帧"
            disabled={frame === 0}
            onClick={() => {
              setPlaying(false)
              seek(Math.max(0, frame - 1))
            }}
          >
            <SkipBack />
          </button>
          <button
            type="button"
            className="replayPlay"
            aria-label={playing ? '暂停' : '播放'}
            title={playing ? '暂停' : '播放'}
            onClick={() => {
              if (!playing && frame >= total - 1) seek(0)
              setPlaying(!playing)
            }}
          >
            {playing ? <Pause /> : <Play />}
          </button>
          <button
            type="button"
            aria-label="下一帧"
            title="下一帧"
            disabled={frame >= total - 1}
            onClick={() => {
              setPlaying(false)
              seek(Math.min(total - 1, frame + 1))
            }}
          >
            <SkipForward />
          </button>
        </div>
        <input
          className="replayRange"
          aria-label="回放帧"
          type="range"
          min={0}
          max={total - 1}
          value={frame}
          onChange={(e) => {
            setPlaying(false)
            seek(Number(e.target.value))
          }}
        />
        <output className="replayCount">
          {frame + 1}
          <i>/ {total}</i>
        </output>
        <div className="replayActions">
          <button
            type="button"
            title="下载轨迹"
            onClick={() => download(new Blob([JSON.stringify(trace)]), 'trace.json')}
          >
            <Download />
            <span>下载轨迹</span>
          </button>
          {onClose && (
            <button type="button" title="关闭回放" onClick={onClose}>
              <X />
              <span>关闭回放</span>
            </button>
          )}
        </div>
      </div>
      <SpeedPlot samples={trace.samples} frame={Math.min(frame, n - 1)} seek={seek} />
      {frame < n ? (
        <div className="replayReadout">
          <span>
            <small>时间</small>
            <b>{r[0].toFixed(2)} s</b>
          </span>
          <span>
            <small>控制器</small>
            <b>{r[6]?.toFixed(3) ?? '—'} m/s</b>
          </span>
          <span>
            <small>平滑器</small>
            <b>{r[8]?.toFixed(3) ?? '—'} m/s</b>
          </span>
          <span>
            <small>车体</small>
            <b>{r[4].toFixed(3)} m/s</b>
          </span>
          <span>
            <small>角速度</small>
            <b>{r[5].toFixed(3)} rad/s</b>
          </span>
        </div>
      ) : (
        <div className="replayReadout single">
          <span>
            <small>{String(fine[frame - n]?.[3]) === 'insert' ? '工位切入' : '精停对正'}</small>
            <b>理想位姿反馈</b>
          </span>
        </div>
      )}
    </div>
  )
}
function failureHint(text: string) {
  if (/static clearance/i.test(text)) return '未满足项目静态净距'
  return text.startsWith('follow_path: 105 ')
    ? '跟踪无进展'
    : text.startsWith('follow_path: 104 ')
      ? '等待有效控制超时'
      : text.startsWith('compute_path_to_pose:')
        ? '全局规划失败'
        : text.startsWith('Simulator missed')
          ? '二维仿真心跳超时'
          : text.startsWith('insert')
            ? '工位切入失败'
            : text.startsWith('precision')
              ? '精停未达标'
              : '预演异常'
}

export default function PlanarLab({
  draft: d,
  template,
  visible = true,
  projectMode = false,
  flat = true,
  toggleFlat,
  runSlot,
}: Props & {
  visible?: boolean
  projectMode?: boolean
  flat?: boolean
  toggleFlat?: (flat: boolean) => void
  runSlot?: HTMLElement | null
}) {
  const [stress, setStress] = useState(false)
  const [preview, load] = useState<{
    stress: boolean
    input: Props['draft']
    map?: ProjectMap
    error?: string
  }>()
  const fresh = preview?.input === d && preview.stress === stress
  const map = preview?.map

  useEffect(() => {
    if (!projectMode || !visible || fresh) return
    const c = new AbortController()
    const id = setTimeout(
      () =>
        api<ProjectMap>('planar/preview?stress=' + stress, d, c.signal)
          .then((map) => {
            if (!c.signal.aborted) load({ stress, input: d, map })
          })
          .catch((e) => {
            if (!c.signal.aborted) load({ stress, input: d, error: message(e) })
          }),
      250,
    )
    return () => {
      clearTimeout(id)
      c.abort()
    }
  }, [d, projectMode, stress, visible, fresh])
  const [scene, choose] = useState('straight'),
    [repeat, times] = useState(1),
    [precision, fine] = useState(false),
    [mm, limit] = useState<number | null>(null)
  const [candidate, usePreset] = useState(false)
  const [job, set] = useState<Job>(),
    [history, list] = useState<Job[]>([]),
    [past, view] = useState(''),
    [error, warn] = useState(''),
    [busy, wait] = useState(false),
    [trace, plot] = useState<Trace>()
  const model = d.model === 'original' ? template.original : d.model
  const active = job?.state === 'running' || job?.state === 'stopping'
  const panel = useRef<HTMLDivElement>(null)
  const replayRequest = useRef(0)
  const records = history.filter((j) => !!j.project === projectMode)
  const shown =
    records.find((j) => j.id === past) ??
    (job?.spec && !!job.project === projectMode && (!projectMode || job.project?.key === map?.key)
      ? job
      : projectMode && map
        ? records.find((j) => j.project?.key === map.key)
        : undefined)
  useEffect(() => {
    replayRequest.current++
    plot(undefined)
  }, [shown?.id])
  useEffect(() => {
    const c = new AbortController()
    if (!visible) return
    let timer = 0
    async function poll() {
      try {
        const v = await api<Job | { state: 'idle' }>('planar', undefined, c.signal)
        if (!c.signal.aborted) set('spec' in v ? v : undefined)
      } catch (e) {
        if (!c.signal.aborted) warn(message(e))
      } finally {
        if (!c.signal.aborted) timer = window.setTimeout(poll, active ? 450 : 2000)
      }
    }
    void poll()
    return () => {
      c.abort()
      clearTimeout(timer)
    }
  }, [active, busy, visible])
  useEffect(() => {
    if (visible && !active)
      api<Job[]>('planar/history')
        .then(list)
        .catch((e) => warn(message(e)))
  }, [active, job?.id, visible])
  async function run(stop: boolean) {
    replayRequest.current++
    wait(true)
    warn('')
    view('')
    plot(undefined)
    try {
      set(
        await api<Job>(
          stop ? 'planar/stop' : projectMode ? 'planar/project' : 'planar',
          stop
            ? {}
            : projectMode
              ? { draft: d, key: map?.key, stress }
              : {
                  model,
                  scene,
                  repeat,
                  precision,
                  tolerance_mm: candidate ? (mm ?? 50) : mm,
                  planner: d.planner,
                  controller: d.controller,
                  use_candidate: candidate,
                  motion: candidate || d.model === 'original' ? {} : { ...d.motion, forward: d.speed },
                  low_rtf: !candidate && d.low_rtf,
                  overrides: candidate ? {} : (d.nav_tuning ?? {}),
                },
        ),
      )
    } catch (e) {
      warn(message(e))
    } finally {
      wait(false)
    }
  }
  const [frame, seek] = useState(0)
  const live = shown?.state === 'running' ? shown.live : undefined
  const resultFailed = !!shown?.rows.some((r) => r.failures.length)
  const runHeader = map ? (
    <div ref={panel} className="runHeader">
      <strong>
        {shown?.project && shown.project.key !== map.key
          ? '历史回放'
          : active
            ? '预演运行中'
            : map.continuous
              ? '顺序巡回'
              : '项目预演'}{' '}
        · {map.stops.length} {map.members ? '辆同步' : '段'}
      </strong>
      {active ? (
        <button disabled={busy} onClick={() => run(true)}>
          终止当前批次
        </button>
      ) : (
        <button className="primary" disabled={!fresh || active || busy} onClick={() => run(false)}>
          {fresh ? '启动项目预演' : '更新输入中…'}
        </button>
      )}
    </div>
  ) : null
  return (
    <>
      {projectMode ? (
        <>
          {map ? (
            <>
              {runSlot ? createPortal(runHeader, runSlot) : null}
              <ProjectViewport
                map={shown?.project ?? map}
                draft={d}
                current={!shown?.project || shown.project.key === map.key}
                flat={flat}
                toggle={toggleFlat!}
                live={live}
                trace={trace}
                frame={frame}
              />
              {trace ? (
                <Replay
                  frame={frame}
                  seek={seek}
                  trace={trace}
                  map={shown?.project ?? map}
                  onClose={() => plot(undefined)}
                />
              ) : (
                live && (
                  <p>
                    {live.members ? '车 1 · ' : ''}
                    {live.speed.toFixed(3)} m/s · 剩余 {live.distance.toFixed(3)} m · 最近保护状态{' '}
                    {live.monitor?.[1] || '—'}
                  </p>
                )
              )}
              {map.members ? (
                <>
                  <p>同步导航 · 冲突路段按优先级预约，退让仅使用项目指定位置。</p>
                  {Object.entries(map.reservations ?? {}).map(
                    ([id, rule]) =>
                      rule.after.length > 0 && (
                        <small key={id}>
                          {id} {rule.bay && `先前往退让位 (${rule.bay.slice(0, 2).join(', ')})，`}等待{' '}
                          {rule.after
                            .map((t) => t.replace(':clear', ' 退让停稳').replace(':arrived', ' 到达停稳'))
                            .join('、')}{' '}
                          后通行
                        </small>
                      ),
                  )}
                  {map.members.map((m, i) => (
                    <p key={i}>
                      车 {i + 1} · {m.model} · {m.planner} / {m.controller} · 收敛半径 {m.goal_mm} mm
                    </p>
                  ))}
                </>
              ) : (
                <>
                  <div className="trialFacts">
                    <span>
                      <small>
                        地图 · {map.width} × {map.height}
                      </small>
                      {map.resolution * 1000} mm / 格
                    </span>
                    <span>
                      <small>车身 · 前进上限</small>
                      {d.model === 'original' ? '原车' : d.size.join(' × ') + ' mm'} · {map.forward} m/s
                    </span>
                    <span>
                      <small>
                        {map.continuous ? '顺序巡回' : '逐段复位'} · {map.stops.length}{' '}
                        {map.members ? '辆同步' : '段'}
                      </small>
                      原生目标 0.01 mm · 0.01°
                    </span>
                  </div>
                  <p className="runRoute">
                    <strong>路线</strong>
                    <span className="runStop">
                      <small>起点</small>
                      {map.start
                        .slice(0, 2)
                        .map((v) => v.toFixed(2))
                        .join(', ')}{' '}
                      m
                    </span>
                    {map.stops.map(([name, pose], i) => (
                      <span className="runStopWrap" key={i}>
                        <i>→</i>
                        <span className="runStop">
                          <small>{name}</small>
                          {pose
                            .slice(0, 2)
                            .map((v) => v.toFixed(2))
                            .join(', ')}{' '}
                          m
                        </span>
                      </span>
                    ))}
                  </p>
                </>
              )}
              {map.entries?.map((e, i) => (
                <p className="runEntryNote" key={i}>
                  {map.stops[i][0]} · 期望后退 {e.preferred_mm} mm → 接管点纵向 {Math.round(e.back_m * 1000)}{' '}
                  mm · 横移 {Math.round(e.lateral_m * 1000)}{' '}
                  mm。橙色标记为接管中心，预演至切入停稳，不含退出。
                </p>
              ))}
            </>
          ) : preview?.input === d && preview.error ? (
            <RunAlert text={preview.error} />
          ) : (
            <p>正在校验车辆、地图与任务…</p>
          )}
          {active && job?.project?.key !== map?.key && (
            <p role="alert">有其他配置的批次正在运行，不能作为当前项目结果。</p>
          )}
        </>
      ) : (
        <>
          {' '}
          <h3>
            二维试验场 · {model} / {d.planner.toUpperCase()} / {d.controller.toUpperCase()}
          </h3>
          <p>
            {candidate
              ? '使用参考底盘默认运动能力和矩阵候选参数，不使用草稿或低实时率。'
              : `当前草稿 · 前进上限 ${d.speed} m/s · ${d.low_rtf ? '低实时率' : '正常实时率'} · ${Object.keys(d.nav_tuning ?? {}).length} 项导航覆盖（含保留项）`}
          </p>
          <p>
            使用标准车身和地图，不含自定义尺寸与载荷。
            {candidate || mm !== null ? '按选定半径测试，强制检查停速。' : '沿用草稿到达半径和停速判据。'}
          </p>
          <fieldset
            disabled={active || busy}
            style={{ display: 'flex', flexWrap: 'wrap', gap: 12, border: 0, padding: 0 }}
          >
            <label>
              参数来源
              <select
                value={candidate ? 'preset' : 'draft'}
                onChange={(e) => {
                  usePreset(e.target.value === 'preset')
                  limit(null)
                }}
              >
                <option value="preset">矩阵候选 · 非标定</option>
                <option value="draft">当前草稿</option>
              </select>
            </label>
            <label>
              工况
              <select value={scene} onChange={(e) => choose(e.target.value)}>
                {Object.entries(scenes)
                  .filter(([k]) => k !== 'project')
                  .map(([k, v]) => (
                    <option key={k} value={k}>
                      {v}
                    </option>
                  ))}
              </select>
            </label>
            <label>
              目标容差
              <select
                value={mm ?? (candidate ? 50 : 'draft')}
                onChange={(e) => limit(e.target.value === 'draft' ? null : +e.target.value)}
              >
                {!candidate && <option value="draft">沿用草稿</option>}
                {[100, 75, 50, 30, 20, 10].map((n) => (
                  <option key={n} value={n}>
                    {n} mm
                  </option>
                ))}
              </select>
            </label>
            <label>
              重复
              <select value={repeat} onChange={(e) => times(+e.target.value)}>
                {[1, 2, 3, 5, 10].map((n) => (
                  <option key={n}>{n}</option>
                ))}
              </select>
            </label>
            <label>
              <input type="checkbox" checked={precision} onChange={(e) => fine(e.target.checked)} />
              接管后精停 · 理想反馈
            </label>
          </fieldset>
          <button
            className="primary"
            disabled={busy || active || d.vehicle_source === 'supplier'}
            onClick={() => run(false)}
          >
            启动 {repeat * (scene === 'all' ? 4 : 1)} 次试验
          </button>
        </>
      )}
      {projectMode && (
        <details className="runLimits">
          <summary>仿真假设与雷达扰动{stress ? ' · 已开启' : ''}</summary>
          <p>占据地图与理想定位，不模拟动态障碍或三维传感器，不代替现场验收。</p>
          {projectMode && (
            <label>
              <input
                type="checkbox"
                disabled={active || busy}
                checked={stress}
                onChange={(e) => {
                  setStress(e.target.checked)
                  view('')
                  plot(undefined)
                }}
              />{' '}
              雷达压力测试 · 10 mm 标准差 / 延迟 100 ms / 丢帧 5%（实验假设，单独记录）
            </label>
          )}
        </details>
      )}
      {active && (!projectMode || !map) && (
        <button disabled={busy} onClick={() => run(true)}>
          终止当前批次
        </button>
      )}
      {error && <RunAlert text={error} />}
      <div className="runHistory">
        <label className="runHistoryPick">
          <span>批次记录</span>
          <select
            value={past}
            onChange={(e) => {
              view(e.target.value)
              plot(undefined)
            }}
          >
            <option value="">当前批次</option>
            {records.map((h) => (
              <option key={h.id} value={h.id}>
                {h.project?.disturbance ? '压力 · ' : ''}
                {h.id.slice(0, 8)} ·{' '}
                {h.project?.members ? `${h.planned} 车同步` : `${h.spec.model} / ${h.spec.controller}`} ·{' '}
                {h.rows.length}/{h.planned}
              </option>
            ))}
          </select>
        </label>
        {shown?.spec && (
          <button
            className="runDownload"
            title="下载批次记录"
            onClick={() => download(new Blob([JSON.stringify(shown)]), 'planar-run.json')}
          >
            <Download />
            下载批次记录
          </button>
        )}
      </div>
      {shown?.spec && (
        <section className="runResult" data-failed={resultFailed || undefined}>
          {projectMode && shown.project?.key !== map?.key && (
            <p role="alert">历史输入与当前项目不同，下方结果仅供回看。</p>
          )}
          <div className="runResultHead">
            <div className="runResultTitle">
              <span className="runResultDot" aria-hidden="true" />
              <div>
                <h3>
                  {names[shown.state]} · {shown.rows.length}/{shown.planned} · {scenes[shown.scene]}
                </h3>
                <p>
                  {shown.project?.members
                    ? shown.project.reservations
                      ? '多车同步 · 路段预约'
                      : '多车同步 · 独立导航'
                    : `${shown.spec.model} · ${shown.spec.planner} / ${shown.spec.controller}`}
                </p>
              </div>
            </div>
            <div className="runMetaChips">
              {shown.project?.members ? (
                <span>按各车独立配置</span>
              ) : (
                <>
                  <span>{shown.spec.tolerance_mm} mm 容差</span>
                  <span>{shown.spec.use_candidate ? '矩阵候选' : '草稿快照'}</span>
                  {shown.motion && <span>前进 {shown.motion.forward} m/s</span>}
                  {shown.motion && <span>加速度 {shown.motion.linear_accel} m/s²</span>}
                  {shown.spec.precision && shown.motion && <span>精停 {shown.motion.fine_speed} m/s</span>}
                </>
              )}
            </div>
          </div>
          {shown.error && <RunAlert text={shown.error} />}
          {projectMode && fresh && shown.project?.key === map?.key && shown.state === 'finished' && (
            <p className="runOutcome" role="status">
              {shown.rows.length === shown.planned && shown.rows.every((r) => !r.failures.length)
                ? shown.project?.disturbance
                  ? '压力测试通过，仅用于敏感性分析。'
                  : '已通过各自配置的任务判据。原生精度另见下表。'
                : '预演未通过，请查看失败段并调整策略。'}
            </p>
          )}
          {!projectMode && (
            <>
              {trace ? (
                <Replay
                  frame={frame}
                  seek={seek}
                  key={JSON.stringify([trace.goal, trace.samples.length, trace.samples.at(-1)?.[0]])}
                  trace={trace}
                  map={shown.project}
                  onClose={() => plot(undefined)}
                />
              ) : (
                live && (
                  <>
                    {!projectMode && <MapView data={live} />}
                    <p>
                      {live.members ? '车 1 · ' : ''}
                      {live.speed.toFixed(3)} m/s · 剩余 {live.distance.toFixed(3)} m · 最近保护状态{' '}
                      {live.monitor?.[1] || '—'}
                    </p>
                  </>
                )
              )}
            </>
          )}
          <table>
            <thead>
              <tr>
                <th>轨迹回放</th>
                <th>到位误差</th>
                <th>角度误差</th>
                <th>判定</th>
              </tr>
            </thead>
            <tbody>
              {shown.rows.map((r, i) => {
                const measured = r.navigation_outcome
                const member = shown.project?.members?.[i]
                return (
                  <tr key={i} className={r.failures.length ? 'runFailed' : 'runPassed'}>
                    <td>
                      <button
                        type="button"
                        className="runTraceBtn"
                        title="回放该段轨迹（不会重新运行）"
                        aria-label={member ? `回放车 ${i + 1} 同步轨迹` : `回放第 ${i + 1} 段轨迹`}
                        onClick={() => {
                          const token = ++replayRequest.current
                          api<Trace>(`planar/trace/${shown.id}/${i}`)
                            .then((t) => {
                              if (token === replayRequest.current) {
                                seek(Math.max(0, t.samples.length + (t.precision?.samples.length ?? 0) - 1))
                                plot(t)
                                if (projectMode) document.querySelector('.runCanvas')?.scrollTo({ top: 0 })
                              }
                            })
                            .catch((e) => warn(message(e)))
                        }}
                      >
                        <Play />
                        <span>
                          {member
                            ? `车 ${i + 1} · ${member.controller.toUpperCase()}`
                            : `${i + 1} · ${r.station ?? scenes[r.scene]}`}
                        </span>
                      </button>
                    </td>
                    <td className="runErrorCell">
                      {measured?.center_error_m != null ? (
                        <strong>{(measured.center_error_m * 1000).toFixed(5)} mm</strong>
                      ) : (
                        <span className="runEmpty">未测量</span>
                      )}
                    </td>
                    <td className="runPrecisionCell">
                      {measured?.yaw_error_rad != null ? (
                        <strong>{((Math.abs(measured.yaw_error_rad) * 180) / Math.PI).toFixed(4)}°</strong>
                      ) : (
                        <span className="runEmpty">未测量</span>
                      )}
                    </td>
                    <td className="runVerdictCell">
                      <div className="runVerdict">
                        <span className={r.failures.length ? 'verdictBadge fail' : 'verdictBadge pass'}>
                          {r.failures.length
                            ? '未通过'
                            : r.precision?.corrected
                              ? '任务通过 · 已额外修正'
                              : '任务通过'}
                        </span>
                        {r.failures.map((f, k) => (
                          <span className="runReasonShort" key={k}>
                            {failureHint(f)}
                          </span>
                        ))}
                      </div>
                      {!r.navigation_passed && measured && <small>导航失败，误差为末帧值。</small>}
                      {r.native_target_passed != null && (
                        <small className="runObs">
                          {r.navigation_outcome?.terminal_active
                            ? '实验末段，非原生'
                            : `原生 0.01 mm / 0.01°：${r.native_target_passed ? '达标' : '未达标'}`}
                        </small>
                      )}
                      {r.precision?.gate_error_m != null && (
                        <small>导航目标是切入接管点，不是工位终点。</small>
                      )}
                      {r.traffic && r.traffic.length > 0 && (
                        <small>
                          {r.traffic
                            .map(
                              (t) =>
                                `${t.event === 'clear' ? '退让停稳' : t.event === 'start' ? '获准通行' : '到达停稳'} ${t.seconds.toFixed(2)} s`,
                            )
                            .join(' → ')}
                        </small>
                      )}
                      {r.peer_beams != null && <small>其他车辆回波 · {r.peer_beams} 束（扰动前）</small>}
                      {r.observation && (
                        <small className="runObs">
                          {(
                            {
                              'controller near zero at last sample': '末帧控制器接近零',
                              'output stale or missing': '末帧输出缺失或过期',
                              'smoother near zero at last sample': '末帧平滑器接近零',
                              'output near zero at last sample': '末帧输出接近零',
                            } as Record<string, string>
                          )[r.observation] ?? r.observation}
                        </small>
                      )}
                      {r.scan_stats && (
                        <div className="runScan">
                          <small>
                            雷达发布 {r.scan_stats.published} / {r.scan_stats.input} · 丢弃{' '}
                            {r.scan_stats.dropped}
                          </small>
                        </div>
                      )}
                    </td>
                  </tr>
                )
              })}
            </tbody>
          </table>
          {resultFailed && (
            <div className="runDiagnostics">
              {shown.rows.map(
                (r, i) =>
                  r.failures.length > 0 && (
                    <details key={i} className="reasonDetail">
                      <summary>
                        第 {i + 1} 段 · {r.station ?? scenes[r.scene]} · 技术详情
                      </summary>
                      {r.failures.map((f, k) => (
                        <code key={k}>{f}</code>
                      ))}
                    </details>
                  ),
              )}
            </div>
          )}
        </section>
      )}
    </>
  )
}

// Never use a standard fixture or an unrelated project's last result for the handoff.
export function RehearsalStatus({ draft }: { draft: Props['draft'] }) {
  const [status, update] = useState<{ draft: Props['draft']; note: string }>()
  useEffect(() => {
    const c = new AbortController()
    let timer = 0
    const tell = (note: string) => {
      if (!c.signal.aborted) update({ draft, note })
    }
    async function check(key: string) {
      try {
        const running = await api<Job>('planar', undefined, c.signal)
        if (c.signal.aborted) return
        if (running.project?.key === key && ['running', 'stopping'].includes(running.state)) {
          tell(`运行中 · ${running.rows.length}/${running.planned} 段，请等待结果`)
          timer = window.setTimeout(() => check(key), 1500)
          return
        }
        const last =
          running.project?.key === key
            ? running
            : (await api<Job[]>('planar/history', undefined, c.signal)).find((j) => j.project?.key === key)
        if (!last) return tell('最近批次没有与当前输入一致的记录。')
        const ok =
          last.state === 'finished' &&
          last.rows.length === last.planned &&
          last.rows.every((r) => !r.failures.length)
        tell(
          `${last.id.slice(0, 8)} · ${ok ? `任务判据通过 · 原生精度达标 ${last.rows.filter((r) => r.native_target_passed).length}/${last.planned}，仅代表二维预演` : '未通过或未完成，建议返回检查'} · ${last.rows.length}/${last.planned} 段`,
        )
      } catch {
        tell('无法读取预演记录。')
      }
    }
    api<ProjectMap>('planar/preview', draft, c.signal)
      .then((p) => check(p.key))
      .catch((e) => tell(message(e)))
    return () => {
      c.abort()
      clearTimeout(timer)
    }
  }, [draft])
  return (
    <p className="flowHint flowHintWide">
      当前项目预演：{status?.draft === draft ? status.note : '正在核对车辆、地图和任务…'}
    </p>
  )
}
