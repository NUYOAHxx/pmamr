import type { useNavigationPreview } from './NavigationPreview'
import { type ReactNode, useEffect, useMemo, useRef, useState } from 'react'
import { createPortal } from 'react-dom'
import { api, download, message } from './api'
import { Download, Pause, Play, ChevronDown, ChevronUp, SkipBack, SkipForward, X } from 'lucide-react'
import PlanCanvas, { type Mark, type PathLine } from './PlanCanvas'
import type { AssemblyData } from './VehicleStage'
import type { Scene } from './api'
import './engineering.css'
import { controllerLabel, plannerLabel, type Props } from './Workspace'

const scenes: Record<string, string> = {
  project: '项目预演',
  straight: '空旷直线',
  corridor: '窄通道',
  corner: '90° 转弯',
  detour: '绕障',
  all: '全部四种工况',
}
function dockingLabel(
  model: string,
  controller: string,
  active: boolean,
  tuning?: Record<string, number>,
) {
  if (!active) return '原生 Nav2'
  if (controller === 'nmpc') return 'NMPC / 位姿 PD + 舵轮控制'
  if (['mecanum', 'orthogonal_omni', 'dual_steer'].includes(model)) return '三轴位姿 PD'
  return tuning?.terminal_range_m ? '非线性位姿控制' : '连续末段控制'
}
const terminalOn = (model: string, controller: string, tuning?: Record<string, number>) =>
  controller === 'nmpc' || Number(tuning?.terminal_range_m ?? 0) > 0
function RunAlert({ text }: { text: string }) {
  const raw = text.trim()
  const lines = raw.split('\n')
  const lifecycle = raw.match(/(Timeout|No service): (?:\/[^\s/]+\/)?(\w+)\/(change_state|get_state)/)
  const robot = raw.match(/_robot0*(\d+)\//)?.[1]
  const server = lifecycle?.[2]
  const title = server === 'planner_server' ? '规划器' : server === 'controller_server' ? '控制器' : server
  const head = lifecycle
    ? `${robot ? `车 ${robot} · ` : ''}${title}${lifecycle[1] === 'Timeout' ? '启动超时' : '服务不可用'}，未取得轨迹。`
    : ([...lines].reverse().find((line) => /^\w+(Error|Exception): /.test(line)) ??
      lines[0].replace(/：\^+$/, ''))
  const detail = raw !== head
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
type Trace = Live & { members?: Trace[]; samples: Line; precision?: { samples: Line }; steering?: Line; steering_columns?: string[] }
export const chassis: Record<string, string> = {
  differential: '差速',
  mecanum: '麦克纳姆',
  orthogonal_omni: '正交全向',
  dual_steer: '双舵轮',
}
function poseText(p: number[]) {
  return `${+p[0].toFixed(6)}, ${+p[1].toFixed(6)} m · ${+((p[2] * 180) / Math.PI).toFixed(5)}°`
}
type ProjectMap = {
  preflight?: { label: string; status: 'ok' | 'warning' | 'error'; message: string }[]
  static_clearance_m?: number
  center?: number[]
  settings?: {
    navigation: { planner: string; controller: string }
    nav_tuning?: Record<string, number>
    controllers?: { FollowPath?: { plugin?: string; terminal_range?: number; terminal_lateral?: boolean } }
  }
  study?: { hz: number; controller: { v_linear_max: number }; sample_gap_m: number }
  reservations?: Record<string, { after: string[]; bay: number[] | null }>
  members?: {
    start: number[]
    center: number[]
    box: number[]
    model: string
    controller: string
    planner: string
    goal_mm: number
    terminal?: boolean
  }[]
  entries?: { gate: number[]; preferred_mm: number; back_m: number; lateral_m: number }[]
  station_flags?: boolean[]
  precision_stop?: boolean | null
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
    readback_status?: string
    navigation_readback?: { status: string }
    final_segment_sampled?: boolean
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
  const [assets, setAssets] = useState<{ key: string; scene: Scene; assemblies: AssemblyData[] }>()
  const key = JSON.stringify([
    draft.source,
    draft.layout,
    draft.anchors,
    draft.model,
    draft.size,
    draft.structure,
    draft.vendor,
    map.members ? draft.fleet_plan?.profiles : null,
    current ? 'current' : map.key,
  ])
  const [failed, fail] = useState('')
  useEffect(() => {
    const ctrl = new AbortController()
    fail('')
    Promise.all([
      api<Scene>('scene/' + draft.source, draft.layout ?? null, ctrl.signal),
      current
        ? Promise.all(
            (map.members ?? [null]).map((_, i) => {
              const profile = map.members && draft.fleet_plan?.profiles?.[i]
              return api<AssemblyData>(
                'assembly/parts',
                profile ? { ...draft, ...profile } : draft,
                ctrl.signal,
              )
            }),
          )
        : Promise.resolve([]),
      draft.anchors
        ? api<{ ok: boolean; transform: number[] }>('registration', draft.anchors, ctrl.signal)
        : undefined,
    ])
      .then(([scene, assemblies, fit]) => {
        if (fit) scene.map_from_world = fit.ok ? fit.transform : undefined
        if (!ctrl.signal.aborted) setAssets({ key, scene, assemblies })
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
  const assembly = loaded?.assemblies[0]
  const path = trace ? trace.samples.slice(0, frame + 1).map((r) => [r[1], r[2]]) : (live?.xy ?? [])
  const fine = trace?.precision?.samples.slice(0, Math.max(0, frame + 1 - trace.samples.length)) ?? []
  const base =
    fine.at(-1) ?? (path.length ? [...path.at(-1)!, trace?.samples[frame]?.[3] ?? live?.yaw ?? 0] : null)
  const [cx, cy] = map.center ?? assembly?.center ?? [0, 0],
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
      const [, , w, h] = m.box
      const assembly = loaded?.assemblies[i]
      const [ecx, ecy] = m.center ?? assembly?.center ?? [0, 0]
      const last = route.at(-1)
      const pose = last
        ? [
            last[0] + ecx * Math.cos(a) - ecy * Math.sin(a),
            last[1] + ecx * Math.sin(a) + ecy * Math.cos(a),
            a,
          ]
        : [m.start[0], m.start[1], m.start[2] ?? a]
      marks.push(
        {
          layer: 'car',
          key: i ? 'vehicle' + i : 'vehicle',
          title: `车 ${i + 1}`,
          pose,
          zone: assembly ? undefined : [w, h],
          assembly,
          color,
          locked: true,
        },
        {
          layer: 'goal',
          key: 'goal' + i,
          title: `终点 ${i + 1}`,
          assembly,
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
  // 场景工程的「精细」/「场景模型」偏好直读 localStorage（页签切换会重渲染，读到最新值）。
  const sceneFine = localStorage.getItem('mrp.sceneFine') === '1'
  const sceneModel = localStorage.getItem('mrp.sceneUsd') !== '0'
  return (
    <div className="rehearsalViewport">
      <PlanCanvas
        scene={scene}
        matrix={scene.map_from_world}
        flat={flat}
        fine={sceneFine}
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
          usd: sceneModel && !!loaded,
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
      {(() => {
        const rows = trace.steering ?? []
        if (!rows.length) return null
        const elapsed = trace.samples[Math.min(frame, n - 1)]?.[0] ?? 0
        const steer = rows.reduce((last, row) => (row[0] <= elapsed ? row : last), rows[0])
        const mode = ['NMPC', '末段精调', '巡航回退'][Math.round(steer[7] ?? 0)] ?? 'NMPC'
        const deg = (v: number) => `${(v * 180 / Math.PI).toFixed(1)}°`
        return (
          <div className="steeringReadout" data-mode={Math.round(steer[7] ?? 0)}>
            <span><small>舵轮模式</small><b>{mode}</b></span>
            <span><small>舵角 1 / 2</small><b>{deg(steer[1])} / {deg(steer[2])}</b></span>
            <span><small>目标 1 / 2</small><b>{deg(steer[3])} / {deg(steer[4])}</b></span>
            <span><small>轮速 1 / 2</small><b>{steer[5]?.toFixed(2) ?? '—'} / {steer[6]?.toFixed(2) ?? '—'} rad/s</b></span>
          </div>
        )
      })()}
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
function carLabel(id: string) {
  return id.replace(/^robot0*(\d+)$/, '车 $1')
}
function failureHint(text: string) {
  if (/Simulator missed heartbeat/.test(text)) return '二维仿真心跳超时'
  if (/static clearance/i.test(text)) return '未满足项目静态净距'
  const peer = /^Fleet stopped: (robot\d+):/.exec(text)
  if (peer) return `${carLabel(peer[1])} 失败，本车联停`
  if (text.startsWith('Fleet stopped: ')) return '车队保护停止，请查看技术详情'
  if (text === 'Navigation success not confirmed') return '未收到 Nav2 成功状态'
  if (text.startsWith('Traffic reservation timeout')) return '等待通行许可超时'
  if (/Final centre|precision outside center band/i.test(text)) return '到位误差超过 0.01 mm 或 0.01°'
  if (/compute_path_to_pose: 207/.test(text)) return '全局规划超时（207），尚未开始跟踪'
  if (/navigate_to_pose: 208/.test(text)) return '规划器未找到有效路径（208）'
  return text.startsWith('follow_path: 105 ')
    ? '跟踪无进展（105）'
    : text.startsWith('follow_path: 104 ')
      ? '等待有效控制超时（104）'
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
  draft: source,
  edit,
  template,
  visible = true,
  projectMode = false,
  flat = true,
  toggleFlat,
  runSlot,
  memberIndex = -1,
  scope,
  setScope,
  previewResult,
  configPanel,
}: Props & {
  visible?: boolean
  projectMode?: boolean
  flat?: boolean
  toggleFlat?: (flat: boolean) => void
  runSlot?: HTMLElement | null
  memberIndex?: number
  scope?: 'one' | 'fleet'
  setScope?: (scope: 'one' | 'fleet') => void
  previewResult?: ReturnType<typeof useNavigationPreview>
  configPanel?: ReactNode
}) {
  const [stress, setStress] = useState(false)
  const [tab, openTab] = useState('检查与结果')
  const [expanded, expand] = useState(false)
  const solo = scope === 'one' ? memberIndex : -1
  const fleet = source.mode === 'fleet' ? source.fleet_plan : null
  const jobs = fleet?.jobs
  const canIsolate =
    !!fleet && !fleet.auto && !fleet.zones?.length && !fleet.supply && !fleet.routes?.some(Boolean)
  const singleRun = canIsolate && !!jobs?.[solo]
  const d = useMemo<Props['draft']>(() => {
    if (!singleRun || !fleet) return source
    const job = fleet.jobs[solo]
    return {
      ...source,
      ...fleet.profiles?.[solo],
      mode: 'single',
      fleet_plan: null,
      start: job.slice(0, 3),
      goal: job.slice(3, 6),
      missing_start: fleet.missing_starts?.includes(solo),
      missing_goal: fleet.missing_goals?.includes(solo),
      route: null,
      single_goal: true,
      stops: [],
      entry_mm: null,
    }
  }, [source, singleRun, fleet, solo])
  const model = d.model === 'original' ? template.original : d.model
  const [preview, load] = useState<{
    stress: boolean
    input: Props['draft']
    map?: ProjectMap
    error?: string
  }>()
  const fresh = preview?.input === d && preview.stress === stress
  const map = fresh ? preview?.map : undefined

  useEffect(() => {
    if (!projectMode || !visible || fresh) return
    const c = new AbortController()
    const id = setTimeout(
      () =>
        api<ProjectMap>(`planar/preview?stress=${stress}`, d, c.signal)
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
        if (!c.signal.aborted) timer = window.setTimeout(poll, active ? 250 : 2000)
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
    expand(false)
    warn('')
    openTab('检查与结果')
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
  const routeMap = shown?.project ?? map
  const historical = !!shown?.project && (!!past || shown.project.key !== map?.key)
  const review = previewResult?.data?.review
  const warnings = previewResult?.data?.safety?.warnings ?? []
  const alerts = review ? warnings.length + review.changes.length + Object.keys(review.inactive).length : 0
  const inputError = (fresh && preview?.error) || previewResult?.error
  const preflight = map?.preflight ?? []
  const preflightErrors = preflight.filter((item) => item.status === 'error')
  const preflightWarnings = preflight.filter((item) => item.status === 'warning')
  const ready = !!map && !inputError && !preflightErrors.length && !!previewResult?.data
  const automaticPrecision = !!map && (!!map.entries?.length || !!map.station_flags?.some(Boolean))
  const precisionOn = d.precision_stop ?? automaticPrecision
  const precisionLocked = !map || active || busy || historical
  const precisionReason = !map
    ? '地图载入中'
    : historical
      ? '历史回放为只读快照'
      : active
        ? '预演运行中'
        : busy
          ? '正在启动预演'
          : ''
  const activeRows = shown?.rows.length ?? 0
  const runStatus = active
    ? `运行中 · ${activeRows}/${shown?.planned ?? '—'} 段`
    : historical
      ? ''
      : !map
        ? '载入地图'
        : inputError
          ? '输入待处理'
          : previewResult?.error
            ? '参数生成失败'
            : !previewResult?.data
              ? '参数核对中'
              : preflightErrors.length
                ? '预检未通过'
                : busy
                  ? '正在启动'
                  : '已就绪'
  const runStatusTone = active
    ? 'running'
    : historical
      ? 'idle'
      : !map || inputError || previewResult?.error || !previewResult?.data || preflightErrors.length || busy
        ? 'wait'
        : 'ready'
  const activeModel = routeMap?.model ?? shown?.spec.model ?? model
  const activeController =
    routeMap?.settings?.navigation.controller ?? shown?.spec.controller ?? d.controller
  const activeTuning = routeMap?.settings?.nav_tuning
  const activeTerminal =
    activeController === 'nmpc' ||
    Number(routeMap?.settings?.controllers?.FollowPath?.terminal_range ?? 0) > 0 ||
    terminalOn(activeModel, activeController, activeTuning)
  const activeDocking = dockingLabel(activeModel, activeController, activeTerminal, activeTuning)
  const runHeader = (
    <div ref={panel} className="runHeader">
      {canIsolate && (
        <div className="scopeSwitch" aria-label="预演范围">
          {(['fleet', 'one'] as const).map((value) => (
            <button
              key={value}
              type="button"
              disabled={active || busy}
              aria-pressed={value === (singleRun ? 'one' : 'fleet')}
              onClick={() => {
                setScope?.(value)
                view('')
                openTab('检查与结果')
              }}
            >
              {value === 'fleet' ? '全队' : `仅车 ${memberIndex + 1}`}
            </button>
          ))}
        </div>
      )}
      {historical && (
        <button
          onClick={() => {
            view('')
            plot(undefined)
            openTab('检查与结果')
          }}
        >
          退出回放
        </button>
      )}
      {runStatus && (
        <span className="runReadiness" data-tone={runStatusTone} role="status" aria-live="polite">
          <i aria-hidden="true" />
          {runStatus}
        </span>
      )}
      {!map?.members && (
        <label
          className={`runPrecision${precisionOn ? ' is-on' : ''}${precisionLocked ? ' is-locked' : ''}`}
          aria-label={`到站精停：${precisionOn ? '开启' : '关闭'}`}
          title={
            precisionReason ||
            '到站后是否追加低速精停对正；修改会随当前项目草稿保存并按新预演输入重新核对'
          }
        >
          <input
            type="checkbox"
            checked={precisionOn}
            disabled={precisionLocked}
            onChange={(e) => {
              edit({ precision_stop: e.target.checked })
              view('')
              plot(undefined)
            }}
          />
          <span>
            <b>到站精停</b>
            <em>{precisionOn ? '开启' : '关闭'}</em>
          </span>
        </label>
      )}
      {active ? (
        <button disabled={busy} onClick={() => run(true)}>
          终止预演
        </button>
      ) : (
        !historical && (
          <button
            className="primary"
            disabled={!ready || busy}
            title={
              ready
                ? `按当前策略${precisionOn ? '（开启到站精停）' : '（关闭到站精停）'}启动项目预演`
                : runStatus
            }
            onClick={() => run(false)}
          >
            <Play size={14} fill="currentColor" />
            {busy ? '正在启动…' : '启动预演'}
          </button>
        )
      )}
    </div>
  )
  const rows = shown?.rows ?? []
  const readback = rows.filter(
    (r) => (r.readback_status ?? r.navigation_readback?.status) === 'matched',
  ).length
  const outcome =
    shown?.state === 'finished'
      ? rows.length === shown.planned && !resultFailed
        ? '通过'
        : '未通过'
      : shown && names[shown.state]
  const modelNav = routeMap?.settings?.navigation
  const isWaiting = (r: Job['rows'][number], i: number) =>
    !!shown?.project?.members?.[i] &&
    r.traffic?.length === 0 &&
    r.failures.some((f) => f.startsWith('Fleet stopped:') || f.startsWith('Traffic reservation timeout'))
  const measurement = (r: Job['rows'][number], i: number) =>
    isWaiting(r, i) ? undefined : r.precision?.center_error_m != null ? r.precision : r.navigation_outcome
  const measured = rows.map(measurement)
  const positions = measured.flatMap((m) => (m?.center_error_m == null ? [] : [m.center_error_m * 1000]))
  const angles = measured.flatMap((m) =>
    m?.yaw_error_rad == null ? [] : [(Math.abs(m.yaw_error_rad) * 180) / Math.PI],
  )
  const firstFailure = rows
    .flatMap((r) => r.failures)
    .find((f) => !f.startsWith('Fleet stopped:') && f !== 'Navigation success not confirmed')
  async function replay(index: number) {
    if (!shown) return
    const token = ++replayRequest.current
    try {
      const data = await api<Trace>(`planar/trace/${shown.id}/${index}`)
      if (token !== replayRequest.current) return
      seek(Math.max(0, data.samples.length + (data.precision?.samples.length ?? 0) - 1))
      plot(data)
      if (projectMode) {
        expand(false)
        openTab('回放')
      }
    } catch (err) {
      if (token === replayRequest.current) warn(message(err))
    }
  }
  useEffect(() => {
    if (tab === '回放' && !trace) openTab('检查与结果')
  }, [tab, trace])
  const panelRef = useRef<HTMLDivElement>(null)
  useEffect(() => {
    if (panelRef.current) panelRef.current.scrollTop = 0
  }, [tab, shown?.id, inputError])
  useEffect(() => {
    if (inputError || error) openTab('检查与结果')
  }, [inputError, error])
  useEffect(() => {
    view('')
    plot(undefined)
    warn('')
    openTab('检查与结果')
  }, [memberIndex, source.source])
  return (
    <>
      {projectMode ? (
        <>
          {runSlot ? createPortal(runHeader, runSlot) : runHeader}
          <div className="navMapStage" hidden={expanded}>
            {routeMap ? (
              <>
                <ProjectViewport
                  map={routeMap}
                  draft={d}
                  current={!historical}
                  flat={flat}
                  toggle={toggleFlat!}
                  live={live}
                  trace={trace}
                  frame={frame}
                />
                {!trace && live && (
                  <p className="mapHud">
                    <span>{live.members ? '车 1' : activeController.toUpperCase()}</span>
                    {live.speed.toFixed(3)} m/s · 剩余 {live.distance.toFixed(3)} m · 保护状态{' '}
                    {live.monitor?.[1] || '—'} · {activeDocking}
                  </p>
                )}
              </>
            ) : (
              <div className="mapEmpty">{inputError ? '请先处理下方检查项' : '正在载入地图…'}</div>
            )}
          </div>
        </>
      ) : (
        <>
          {' '}
          <h3>
            二维试验场 · {model} / {d.planner.toUpperCase()} / {d.controller.toUpperCase()}
          </h3>
          <p>
            {candidate
              ? '使用参考底盘默认运动能力和矩阵候选参数，不使用草稿参数。'
              : `当前草稿 · 前进上限 ${d.speed} m/s · ${Object.keys(d.nav_tuning ?? {}).length} 项导航覆盖（含保留项）`}
          </p>
          <p>
            使用标准车身和地图，不含自定义尺寸与载荷。
            {candidate || mm !== null
              ? '本次覆盖 Nav2 位置半径并检查停速，不修改草稿或原生精度标准。'
              : '沿用草稿到达半径和停速判据。'}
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
              Nav2 收敛半径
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
              导航成功后额外精停 · 理想反馈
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
      <div className={projectMode ? 'navDock' : undefined} data-expanded={expanded || undefined}>
        {projectMode && (
          <div className="dockBar">
            {[
              '检查与结果',
              '任务路线',
              '参数核对',
              '历史记录',
              ...(trace || rows.length === 1 ? ['回放'] : []),
            ].map((label) => (
              <button
                key={label}
                aria-pressed={tab === label}
                onClick={() => {
                  if (label === '回放') {
                    if (!trace) void replay(0)
                    return
                  }
                  replayRequest.current++
                  plot(undefined)
                  openTab(label)
                }}
              >
                {label}
                {label === '参数核对' && alerts > 0 && <b>{alerts}</b>}
              </button>
            ))}
            <button
              className="dockToggle"
              aria-label={expanded ? '恢复地图' : '展开底部面板'}
              onClick={() => expand(!expanded)}
            >
              <span>{expanded ? '收起' : '展开'}</span>
              {expanded ? <ChevronDown size={16} /> : <ChevronUp size={16} />}
            </button>
          </div>
        )}
        <div ref={panelRef} className={projectMode ? 'dockBody' : undefined}>
          {projectMode && tab === '回放' && trace && (
            <Replay frame={frame} seek={seek} trace={trace} map={routeMap} onClose={() => plot(undefined)} />
          )}
          {projectMode && historical && tab !== '回放' && (
            <p className="pastNotice">
              历史回放 · {shown?.id.slice(0, 8)}
              {shown?.project?.key !== map?.key && ' · 与当前草稿不同'}。右侧只编辑当前车辆。
            </p>
          )}
          {projectMode &&
            tab === '任务路线' &&
            (routeMap ? (
              <>
                {routeMap.members ? (
                  <>
                    <p>
                      {Object.values(routeMap.reservations ?? {}).some((rule) => rule.after.length > 0)
                        ? '多车共用地图，以下车辆需等待通行。'
                        : '各车独立导航，无需等待通行。'}
                    </p>
                    {Object.entries(routeMap.reservations ?? {}).map(
                      ([id, rule]) =>
                        rule.after.length > 0 && (
                          <small key={id}>
                            {carLabel(id)} {rule.bay && `先前往退让位 (${rule.bay.slice(0, 2).join(', ')})，`}
                            等待{' '}
                            {rule.after
                              .map((t) => {
                                const [peer, event] = t.split(':')
                                return (
                                  carLabel(peer) +
                                  (event === 'clear' ? ' 在退让位停稳' : ' 到达终点并通过验收')
                                )
                              })
                              .join('、')}
                            后通行
                          </small>
                        ),
                    )}
                    {routeMap.members.map((m, i) => (
                      <div key={i} className="routeInfo">
                        车 {i + 1} · {chassis[m.model] ?? m.model} ·{' '}
                        {plannerLabel(m.planner, m.model, m.controller)} / {controllerLabel(m.controller)}
                        {' · '}
                        {dockingLabel(m.model, m.controller, !!m.terminal)} · Nav2 参考点收敛半径 {m.goal_mm}{' '}
                        mm
                        <p>
                          起点 {poseText(m.start)} → 终点 {poseText(routeMap.stops[i][1])}
                        </p>
                      </div>
                    ))}
                  </>
                ) : (
                  <>
                    <div className="routeInfo">
                      <strong>
                        {chassis[routeMap.model] ?? routeMap.model} ·{' '}
                        {routeMap.settings
                          ? `${plannerLabel(routeMap.settings.navigation.planner, routeMap.model, routeMap.settings.navigation.controller)} / ${controllerLabel(routeMap.settings.navigation.controller)}`
                          : '项目策略'}
                      </strong>
                      {' · '}最终位置容差 {+routeMap.goal_mm.toFixed(3)} mm{' · '}精确对接 {activeDocking}
                      {routeMap.study && (
                        <details>
                          <summary>
                            运行参数 · {routeMap.study.controller.v_linear_max} m/s · {routeMap.study.hz} Hz ·
                            不横移
                          </summary>
                          <p>
                            原生 Nav2 控制器。在规划路径末段长度足够时，补一个距终点{' '}
                            {+(routeMap.study.sample_gap_m * 1000).toFixed(6)} mm
                            的采样点，不改目标，不追加精停。仅二维理想里程计实验。
                          </p>
                          <pre>{JSON.stringify({ ...routeMap.settings, ...routeMap.study }, null, 2)}</pre>
                        </details>
                      )}
                    </div>
                    <div className="strategyChain" aria-label="策略链路">
                      <span>
                        <small>全局规划</small>
                        <b>
                          {plannerLabel(
                            routeMap.settings?.navigation.planner ?? d.planner,
                            routeMap.model,
                            activeController,
                          )}
                        </b>
                      </span>
                      <i>→</i>
                      <span>
                        <small>局部控制</small>
                        <b>{controllerLabel(activeController)}</b>
                      </span>
                      <i>→</i>
                      <span data-on={activeTerminal || undefined}>
                        <small>精确对接</small>
                        <b>{activeDocking}</b>
                      </span>
                    </div>
                    <p className="runRoute">
                      <strong>路线</strong>
                      <span className="runStop">
                        <small>起点</small>
                        {poseText(routeMap.start)}
                      </span>
                      {routeMap.stops.map(([name, pose], i) => (
                        <span className="runStopWrap" key={i}>
                          <i>→</i>
                          <span className="runStop">
                            <small>{name}</small>
                            {poseText(pose)}
                          </span>
                        </span>
                      ))}
                    </p>
                  </>
                )}
                {routeMap.entries?.map((e, i) => (
                  <p className="runEntryNote" key={i}>
                    {routeMap.stops[i][0]} · 期望后退 {e.preferred_mm} mm → 接管点纵向{' '}
                    {Math.round(e.back_m * 1000)} mm · 横移 {Math.round(e.lateral_m * 1000)}{' '}
                    mm。橙色标记为接管中心，预演至切入停稳，不含退出。
                  </p>
                ))}
                {projectMode && (
                  <details className="runLimits" open>
                    <summary>仿真假设与雷达扰动{stress ? ' · 已开启' : ''}</summary>
                    <p>
                      占据地图与理想定位；导航与到站精停统一按当前最终位置容差核对。
                      {precisionOn
                        ? '当前开启到站精停：导航停稳后追加低速对正并验收。'
                        : '当前关闭到站精停：只核对导航到达，不追加对正阶段。'}
                    </p>
                    {projectMode && (
                      <label>
                        <input
                          type="checkbox"
                          disabled={active || busy || historical}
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
              </>
            ) : (
              <p>{inputError || '正在核对任务…'}</p>
            ))}
          {projectMode && tab === '参数核对' && (
            <div className="navPreview">
              <strong>{memberIndex >= 0 ? `车 ${memberIndex + 1} · ` : ''}当前策略</strong>
              {configPanel}
            </div>
          )}
          {(!projectMode || tab === '历史记录') && (
            <>
              <div className="runHistory">
                <label className="runHistoryPick">
                  <span>批次记录</span>
                  <select
                    disabled={active || busy}
                    value={past}
                    onChange={(e) => {
                      view(e.target.value)
                      openTab('检查与结果')
                      plot(undefined)
                    }}
                  >
                    <option value="">当前批次</option>
                    {records.map((h) => (
                      <option key={h.id} value={h.id}>
                        {h.project?.disturbance ? '压力 · ' : ''}
                        {h.id.slice(0, 8)} ·{' '}
                        {h.project?.members
                          ? `${h.planned} 辆车`
                          : `${chassis[h.spec.model] ?? h.spec.model} / ${controllerLabel(h.spec.controller)}`}{' '}
                        · 轨迹 {h.rows.length}/{h.planned}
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
            </>
          )}
          {(!projectMode || tab === '检查与结果') && (
            <>
              {projectMode && (
                <>
                  <div className="runModeBar">
                    <div className="runModeLead">
                      <strong>
                        {routeMap?.members
                          ? `${routeMap.members.length} 车共同预演`
                          : `${plannerLabel(routeMap?.settings?.navigation.planner ?? d.planner, activeModel, activeController)} / ${controllerLabel(activeController)}`}
                      </strong>
                      <small>
                        精确对接 · {activeDocking}
                        {routeMap?.members ? ' · 按各车配置' : ''}
                      </small>
                    </div>
                    <span className={`runModeChip${precisionOn ? ' on' : ''}`}>
                      到站精停 {precisionOn ? '开启' : '关闭'}
                    </span>
                    <button type="button" onClick={() => openTab('参数核对')}>
                      核对参数 →
                    </button>
                  </div>
                  {!historical && preflight.length > 0 && (preflightErrors.length > 0 || preflightWarnings.length > 0) && (
                    <div className="preflightBox" data-tone={preflightErrors.length ? 'error' : 'warning'} role="status">
                      {[...preflightErrors, ...preflightWarnings].map((item) => (
                        <p key={`${item.label}-${item.status}`}>{item.message}</p>
                      ))}
                    </div>
                  )}
                  {!historical && inputError && <RunAlert text={inputError} />}
                  {active && job?.project?.key !== map?.key && (
                    <p role="alert">另一个配置正在运行，当前项目尚未启动。</p>
                  )}
                  {shown?.error && <RunAlert text={shown.error} />}
                  <div className="checkStrip" role="status">
                    {rows.length ? (
                      <>
                        <div>
                          <span>{rows.length > 1 ? '最大' : ''}中心误差</span>
                          <strong>
                            {positions.length ? `${Math.max(...positions).toFixed(5)} mm` : '未测量'}
                          </strong>
                        </div>
                        <div>
                          <span>{rows.length > 1 ? '最大' : ''}航向误差</span>
                          <strong>{angles.length ? `${Math.max(...angles).toFixed(5)}°` : '未测量'}</strong>
                        </div>
                      </>
                    ) : (
                      <>
                        <div>
                          <span>地图与任务</span>
                          <strong>
                            {historical
                              ? '历史快照'
                              : inputError
                                ? '需处理'
                                : active
                                  ? `运行中 · ${activeRows}/${shown?.planned ?? '—'}`
                                  : ready
                                    ? '已就绪'
                                    : '核对中…'}
                          </strong>
                        </div>
                        <div>
                          <span>静态净距要求</span>
                          <strong>
                            {routeMap?.static_clearance_m != null
                              ? `${+(routeMap.static_clearance_m * 1000).toFixed(3)} mm`
                              : '—'}
                          </strong>
                        </div>
                      </>
                    )}
                    <div>
                      <span>Nav2 读回</span>
                      <strong>
                        {!rows.length
                          ? shown
                            ? active
                              ? '核对中…'
                              : '无记录'
                            : '待运行'
                          : rows.every((r) => !r.readback_status && !r.navigation_readback)
                            ? '无记录'
                            : `${readback}/${rows.length} 一致`}
                      </strong>
                    </div>
                    <div>
                      <span>任务判定</span>
                      <strong data-failed={resultFailed || !!shown?.error || undefined}>
                        {outcome || '未运行'}
                      </strong>
                    </div>
                  </div>
                  {firstFailure && <p role="alert">{failureHint(firstFailure)} · 失败时显示末帧误差</p>}
                  {shown?.project && !shown.error && !firstFailure && (
                    <p className="checkCaption">
                      {shown.state === 'finished' &&
                        `${historical ? '批次' : '最近记录'} ${shown.id.slice(0, 8)} · `}
                      {shown.project.members
                        ? `全队 · ${shown.planned} 辆车`
                        : `${plannerLabel(shown.spec.planner, shown.spec.model, shown.spec.controller)} / ${controllerLabel(shown.spec.controller)}`}{' '}
                      · 轨迹 {rows.length}/{shown.planned} · 通过{' '}
                      {rows.filter((r) => !r.failures.length).length}/{shown.planned}
                      {shown.project.disturbance && ' · 雷达压力测试'}
                      {shown.project.study &&
                        (rows[0]?.final_segment_sampled ? ' · 已补采样点' : ' · 末段按需采样')}
                    </p>
                  )}
                  {!shown && !inputError && (
                    <p className="checkCaption">
                      {singleRun ? `仅车 ${memberIndex + 1} · ` : ''}
                      {routeMap?.members
                        ? `${routeMap.members.length} 辆车 · 共享地图`
                        : modelNav &&
                          `${plannerLabel(modelNav.planner, routeMap!.model, modelNav.controller)} / ${controllerLabel(modelNav.controller)}`}{' '}
                      {!routeMap?.members && `· 精确对接 ${activeDocking}`} · 车身中心 ≤ 0.01 mm，航向 ≤ 0.01°
                      {stress && ' · 雷达扰动开启'}
                    </p>
                  )}
                  {!historical && !!alerts && (
                    <button className="checkWarning" onClick={() => openTab('参数核对')}>
                      {memberIndex >= 0 ? `车 ${memberIndex + 1} · ` : ''}
                      {[
                        warnings.length && `${warnings.length} 条安全提示`,
                        review!.changes.length && `${review!.changes.length} 项限幅`,
                        Object.keys(review!.inactive).length &&
                          `${Object.keys(review!.inactive).length} 项未启用`,
                      ]
                        .filter(Boolean)
                        .join(' · ')}
                      ，查看参数核对 →
                    </button>
                  )}
                </>
              )}
              {active && !projectMode && (
                <button disabled={busy} onClick={() => run(true)}>
                  终止当前批次
                </button>
              )}
              {error && <RunAlert text={error} />}
              {shown?.spec && (
                <section className="runResult" data-failed={resultFailed || undefined}>
                  {!projectMode && (
                    <>
                      <div className="runResultHead">
                        <div className="runResultTitle">
                          <span className="runResultDot" aria-hidden="true" />
                          <div>
                            <h3>
                              {names[shown.state]} · {scenes[shown.scene]} · 轨迹 {shown.rows.length}/
                              {shown.planned}
                              {shown.rows.length > 0 &&
                                ` · 通过 ${shown.rows.filter((r) => !r.failures.length).length}/${shown.planned}`}
                            </h3>
                            <p>
                              {shown.project?.members
                                ? Object.values(shown.project.reservations ?? {}).some(
                                    (rule) => rule.after.length > 0,
                                  )
                                  ? '多车预演 · 路段预约'
                                  : '多车预演 · 独立导航'
                                : `${chassis[shown.spec.model] ?? shown.spec.model} · ${plannerLabel(shown.spec.planner, shown.spec.model, shown.spec.controller)} / ${controllerLabel(shown.spec.controller)}`}
                            </p>
                          </div>
                        </div>
                        <div className="runMetaChips">
                          {shown.project?.members ? (
                            <span>按各车独立配置</span>
                          ) : (
                            <>
                              <span>
                                Nav2 参考点收敛半径 {shown.project?.goal_mm ?? shown.spec.tolerance_mm} mm
                              </span>
                              <span>
                                {shown.project?.study
                                  ? 'Graceful · 末段按需采样'
                                  : shown.spec.use_candidate
                                    ? '矩阵候选'
                                    : '草稿快照'}
                              </span>
                              {shown.motion && (
                                <span>
                                  前进上限{' '}
                                  {shown.project?.study?.controller.v_linear_max ?? shown.motion.forward} m/s
                                </span>
                              )}
                              {shown.motion && <span>加速度 {shown.motion.linear_accel} m/s²</span>}
                              {shown.spec.precision && shown.motion && (
                                <span>精停 {shown.motion.fine_speed} m/s</span>
                              )}
                            </>
                          )}
                        </div>
                      </div>
                      {shown.error && <RunAlert text={shown.error} />}
                    </>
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
                  {rows.length > 0 && (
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
                          const member = shown.project?.members?.[i]
                          const waiting = isWaiting(r, i)
                          const measured = measurement(r, i)
                          return (
                            <tr key={i} className={r.failures.length ? 'runFailed' : 'runPassed'}>
                              <td>
                                <button
                                  type="button"
                                  className="runTraceBtn"
                                  title="回放该段轨迹（不会重新运行）"
                                  aria-label={member ? `回放车 ${i + 1} 轨迹` : `回放第 ${i + 1} 段轨迹`}
                                  onClick={() => {
                                    void replay(i)
                                  }}
                                >
                                  <Play />
                                  <span>
                                    {member
                                      ? `车 ${i + 1} · ${plannerLabel(member.planner, member.model)} / ${member.controller.toUpperCase()}`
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
                                  <strong>
                                    {((Math.abs(measured.yaw_error_rad) * 180) / Math.PI).toFixed(5)}°
                                  </strong>
                                ) : (
                                  <span className="runEmpty">未测量</span>
                                )}
                              </td>
                              <td className="runVerdictCell">
                                <div className="runVerdict">
                                  <span
                                    className={r.failures.length ? 'verdictBadge fail' : 'verdictBadge pass'}
                                  >
                                    {r.failures.length
                                      ? waiting
                                        ? '等待通行 · 未出发'
                                        : '未通过'
                                      : r.precision?.corrected
                                        ? '任务通过 · 已额外修正'
                                        : '任务通过'}
                                  </span>
                                  {r.failures
                                    .filter(
                                      (f) =>
                                        r.failures.length === 1 || f !== 'Navigation success not confirmed',
                                    )
                                    .map((f, k) => (
                                      <span className="runReasonShort" key={k}>
                                        {failureHint(f)}
                                      </span>
                                    ))}
                                </div>
                                {r.precision?.center_error_m != null && r.navigation_outcome && (
                                  <small>
                                    导航结束：{(r.navigation_outcome.center_error_m * 1000).toFixed(5)} mm /{' '}
                                    {((Math.abs(r.navigation_outcome.yaw_error_rad) * 180) / Math.PI).toFixed(
                                      5,
                                    )}
                                    °
                                  </small>
                                )}
                                {!r.navigation_passed && measured && <small>导航失败，误差为末帧值。</small>}
                                {!waiting && r.native_target_passed != null && (
                                  <small className="runObs">
                                    {member?.terminal || r.navigation_outcome?.terminal_active
                                      ? `精确对接 · ${dockingLabel(member?.model ?? shown.spec.model, member?.controller ?? shown.spec.controller, true)}`
                                      : `${r.final_segment_sampled ? 'Nav2 + 路径加密' : '原生'} 0.01 mm / 0.01°：${r.native_target_passed ? '达标' : '未达标'}`}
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
                                {r.peer_beams != null && (
                                  <small>其他车辆回波 · {r.peer_beams} 束（扰动前）</small>
                                )}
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
                  )}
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
          )}
        </div>
      </div>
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
          `${last.id.slice(0, 8)} · ${ok ? `任务判据通过 · ${last.project?.study ? '路径采样到位' : '到位精度达标'} ${last.rows.filter((r) => !r.failures.length).length}/${last.planned}，仅代表二维预演` : '未通过或未完成，建议返回检查'} · ${last.rows.length}/${last.planned} 段`,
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
