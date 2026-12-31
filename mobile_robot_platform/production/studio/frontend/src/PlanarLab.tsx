import type { useNavigationPreview } from './NavigationPreview'
import { fleetFrame, fleetReplay, fleetTrack, type FleetReplay } from './fleetReplay'
import ManualDrive from './ManualDrive'
import RandomGoal from './RandomGoal'
import { RuntimeInventory } from './NavigationInventory'
import { type ReactNode, useEffect, useMemo, useRef, useState, useSyncExternalStore } from 'react'
import { createPortal } from 'react-dom'
import { api, pointArrivalText, directionLabel, download, message, type DirectionZone } from './api'
import { Download, Maximize2, Minimize2, Scan, Focus, LocateFixed, Pause, Play, ChevronDown, ChevronUp, ChevronLeft, ChevronRight, SkipBack, SkipForward, X } from 'lucide-react'
import PlanCanvas, { type CanvasStream, type CostGrid, type Mark, type PathLine } from './PlanCanvas'
import type { AssemblyData } from './VehicleStage'
import type { Scene } from './api'
import './engineering.css'
import { controllerLabel, isolatedJob, plannerLabel, supportsFleetPrecision, type Props } from './Workspace'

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
  if (!active) return 'Nav2 官方控制器'
  if (controller === 'nmpc' || model === 'dual_steer') return '自研 NMPC 舵轮控制'
  if (['mecanum', 'orthogonal_omni'].includes(model))
    return tuning?.terminal_damping ? '自研三轴位姿 PD' : '自研三轴位姿 P'
  return tuning?.terminal_range_m ? '自研非线性位姿控制' : '自研末段控制'
}
const terminalOn = (controller: string, tuning?: Record<string, number>) =>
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
  job?: string
  leg?: number
  stage?: 'navigation' | 'precision' | 'departure'
  members?: Live[]
  goal: number[]
  boxes: Line
  x?: number
  y?: number
  xy: Line
  plan: Line
  plan_version?: string
  fineTrail?: Line
  footprint?: Line
  yaw: number
  speed: number
  distance: number
  monitor?: [number, string] | null
  model?: string
  controller?: string
  phase?: string
  terminal_seen?: boolean
  gate?: boolean
  vx?: number
  vy?: number
  angular?: number
  center_error_m?: number
  yaw_error_rad?: number
}
type DirectionAudit = {
  requested?: boolean
  rerouted?: boolean
  original_violation?: { zone: number }
  attempts?: { via: number[][]; accepted?: boolean }[]
  samples: { plan: number; motion: number }
  violation?: { stage: 'plan' | 'motion'; zone: number; xy: [number, number]; against_m: number } | null
  failure?: string | null
}
type Trace = Omit<Live, 'members'> & {
  entry?: { gate: number[] } | null
  direction_audit?: DirectionAudit
  columns?: string[]
  members?: Trace[]
  samples: Line
  precision?: { samples: Line; final_base?: number[] }
  fleet_precision_samples?: Line
  departure?: { samples: Line; final_base: number[] }
  steering?: Line
  steering_columns?: string[]
}

function afterNavigation(trace?: Trace) {
  return (trace?.precision?.samples ?? []).concat(trace?.departure?.samples ?? [])
}

const stationPhases: Record<string, string> = { adjust: '短距退让', curve: '行进中对正', insert: '直线切入', reverse_insert: '倒车入位', exit: '倒退至接管点', turn: '退站转向', depart: '倒车离站' }
const travelReasons: Record<string, string> = { start: '起步', bend: '前方弯道', behind: '路径在车后方', obstacle: '前方受阻', clear: '恢复直行' }
export const chassis: Record<string, string> = {
  differential: '差速',
  mecanum: '麦克纳姆',
  orthogonal_omni: '正交全向',
  dual_steer: '双舵轮',
}
function poseText(p: number[]) {
  return `${+p[0].toFixed(6)}, ${+p[1].toFixed(6)} m · ${+((p[2] * 180) / Math.PI).toFixed(5)}°`
}
function arrivalLabel(map?: ProjectMap) {
  const limits = pointArrivalText(map?.arrival_mm, map?.arrival_yaw_rad, map?.arrival_profile)
  return map?.members
    ? `每车中心误差 / 航向 ≤ ${limits}，连续停稳 ≥ 0.5 秒`
    : `车身中心误差 / 航向 ≤ ${limits}`
}

type ProjectMap = {
  navigation_identity?: { vehicle?: string }
  footprint?: Line
  arrival_profile?: string | null
  link_grid_goal?: boolean
  direction_checks?: DirectionZone[]
  direction_detour?: boolean
  drive_rise_ms?: number
  terminal?: boolean
  preflight?: { label: string; status: 'ok' | 'warning' | 'error'; message: string }[]
  static_clearance_m?: number
  center?: number[]
  settings?: {
    navigation: { planner: string; controller: string }
    nav_tuning?: Record<string, number>
    controllers?: { FollowPath?: { plugin?: string; terminal_range?: number; terminal_lateral?: boolean } }
  }
  study?: { hz: number; controller: { v_linear_max: number }; sample_gap_m: number }
  auto_channel?: { cycles: string[][]; formal_acceptance: false }
  reservations?: Record<string, { after: string[]; bay: number[] | null; bay_after?: string[] }>
  members?: {
    precision_stop?: boolean
    start: number[]
    center: number[]
    box: number[]
    model: string
    controller: string
    planner: string
    goal_mm: number
    goal_yaw_rad?: number
    terminal?: boolean
  }[]
  entries?: ({ gate: number[]; preferred_mm?: number; back_m: number; lateral_m: number; strategy?: string; span_m?: number } | null)[]
  initial_turn_conflicts?: { clockwise?: number; counterclockwise?: number }
  point_alignment?: 'clear' | 'forward' | 'reverse' | 'unavailable' | 'corridor-v1' | 'turn-v1' | 'auto-axis-v1' | 'auto-axis-v2'
  hybrid_approach?: 'handoff' | 'corridor' | 'turn' | 'reserve'
  controller_turn?: { strategy: 'turn-v1' | 'corridor-v1'; gate: number[]; span_m: number }
  departure_radius_advice?: { current_m: number; proposed_m: number; direction: 'left' | 'right' }
  approach_advice?: { mode: NonNullable<ProjectMap['hybrid_approach']>; reason?: 'short' | 'away' | 'constrained' | 'tolerance'; heading_rad?: number; span_m?: number }
  forward_access?: { start_short: boolean; goal_short: boolean; reverse_m: number | null; can_try_reverse: boolean }
  local_grid_risk?: {cell_m: number; spare_m: number; can_match: boolean}
  station_flags?: boolean[]
  near_handoff_mm?: number
  arrival_mm?: number
  arrival_yaw_rad?: number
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
  goal_yaw_rad?: number
  stopped: boolean
}
function handoffLabel(map: ProjectMap) {
  const options = map.settings?.nav_tuning
  const xy = (options?.path_xy_reserve_m ?? 0) * 1000
  const yaw = options?.path_yaw_reserve_rad ?? 0
  const limits = (mm: number, rad?: number) =>
    `${+mm.toFixed(3)} mm${rad == null ? '' : ' / ' + +(rad * 180 / Math.PI).toFixed(4) + '°'}`
  const node = limits(map.goal_mm, map.goal_yaw_rad)
  if (!xy && !yaw) return `Nav2 停止判据（底盘参考点）≤ ${node}`
  const requested = limits(map.goal_mm + xy, map.goal_yaw_rad == null ? undefined : map.goal_yaw_rad + yaw)
  return `Nav2 停止判据（底盘参考点）· 路径末端 ≤ ${node} · 原目标 ≤ ${requested}`
}
type GridValues = Record<string, number | string | boolean | string[]>
function GridAudit({ title, values }: { title: string; values?: GridValues }) {
  const fields = [
    ['resolution', '栅格边长', 'm'],
    ['inflation_layer.inflation_radius', '膨胀半径', 'm'],
    ['inflation_layer.cost_scaling_factor', '代价衰减', '1/m'],
    ['update_frequency', '更新频率', 'Hz'],
    ['publish_frequency', '发布频率', 'Hz'],
    ['footprint_padding', 'Nav2 足迹填充', 'm'],
  ]
  if (title === '局部') fields.unshift(['width', '窗口宽', 'm'], ['height', '窗口高', 'm'])
  for (const key of Object.keys(values ?? {})) {
    const parts = key.split('.')
    const label = parts[2] === 'obstacle_max_range' ? '标记距离' : parts[2] === 'raytrace_max_range' ? '清除距离' : ''
    if (label) fields.push([key, `${parts[0] === 'vehicle_layer' ? '车辆层 ' : ''}${parts[1]} ${label}`, 'm'])
  }
  return <>
    <h6>{title}代价地图 · 本次 Nav2 读回</h6>
    {values ? <dl>{fields.map(([key, label, unit]) => (
      <div key={key}>
        <dt>{label}</dt><dd>{values[key] == null ? '未读回' : `${values[key]} ${unit}`}</dd>
      </div>
    ))}</dl> : <small>本次没有{title}代价地图读回记录</small>}
  </>
}
type HistoryItem = {
  id: string
  project_key: string | null
  fleet: boolean
  disturbance: boolean
  model: string
  controller: string
  planned: number
  count: number
}

async function readSnapshot(id: string, signal: AbortSignal) {
  const item = await api<Job>('planar/history/' + id, undefined, signal)
  if (item.id !== id) throw new Error('历史批次编号不符')
  return item
}

function Diagnostics({ failures, children }: { failures: number; children: () => ReactNode }) {
  const [opened, setOpened] = useState(failures > 0)
  return (
    <details className="runObsList" open={failures > 0} onToggle={event => {
      if (event.currentTarget.open) setOpened(true)
    }}>
      <summary>
        <span>诊断与证据</span>
        <em className={failures ? 'fail' : 'pass'}>{failures ? `${failures} 项未通过` : '参数核对通过'}</em>
      </summary>
      {opened && children()}
    </details>
  )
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
    progress?: {
      duration_s: number
      allowance_s: number
      radius_m: number
      displacement_m: number
      rotation_deg: number
      intervention_s: number | null
      peaks: (number | null)[]
    }
    yaw_error_rad?: number
    platform_passed?: boolean | null
    point_comparison_passed?: boolean
    acceptance?: { version: number; reason?: string; point_passed?: boolean; point_profile?: string }
    heading_correction?: { kind?: string; planner_yaw_rad: number; control_yaw_rad: number }
    native_target_passed?: boolean
    strict_navigation_passed?: boolean
    strict_target_passed?: boolean
    controller_plugin?: string
    planner_plugin?: string
    cruise_plugin?: string
    maneuver_plugin?: string
    local_costmap_readback?: GridValues
    global_costmap_readback?: GridValues
    axis_critic?: boolean
    speed_limited_steps?: number
    navigation_guard?: { checks: number; limited: number; brakes: number; held?: number; pivot_steps?: number; axis_steps?: number; blocked?: number[] }
    approach_run_in_m?: number
    longest_step?: {step: number; gap_ms: number; thread_cpu_ms: number; runnable_wait_ms: number | null; stages_ms?: Record<string, number>}
    straight_plan?: {against_path_m?: number; reverse_m?: number; heading_p95_deg: number; forward_within_5deg: number; course_p95_deg: number; cross_track_p95_mm: number; distance_m: number}
    readback_checked?: number
    readback_missing?: string[]
    readback_differences?: Record<string, unknown>
    plugins_matched?: boolean
    steering_modes?: { nmpc: number; fine: number; fallback: number; takeovers: number }
    travel_changes?: { seconds: number; controller: string; reason: string }[]
    departure?: { passed: boolean; reverse_m: number; elapsed_s: number; failure?: string }
    planned_next?: { label: string; points: number }
    corridor?: { rejected: boolean; rerouted: boolean; original_points: number; candidate_points: number }
    used_preplan?: boolean
    controller_turn?: { endpoint: number[]; control_yaw_rad?: number }
    grid_link?: { length_m?: number }
    pivot_chord?: { length_m?: number }
    navigation_to_gate?: boolean
    destination_at_handoff?: { center_error_m: number; yaw_error_rad: number } | null
    point_stop_comparison?: { center_error_m: number; yaw_error_rad: number; requested_xy_m?: number; requested_yaw_rad?: number }
    blocked_final_turn?: { clockwise_deg: number; counterclockwise_deg: number; clearance_m: number }
    path_points?: number
    planner_endpoint_error_m?: number
    planner_endpoint_center_error_m?: number
    planner_endpoint_yaw_error_rad?: number
    peak_lateral_mps?: number
    peer_beams?: number
    peer_brakes?: number | null
    routes?: {
      kind: 'goal' | 'bay'
      requested_s: number
      granted_s: number | null
      released_s: number | null
      blockers: string[]
      points: number
    }[]
    traffic?: { event: string; seconds: number }[]
    nav2_action_succeeded?: boolean
    near_handoff?: { passed: boolean; cancel_confirmed: boolean; distance_m: number; stopped_m?: number; reason: 'slow' | 'stalled' | 'overshoot' }
    navigation_passed: boolean
    navigation_outcome?: { center_error_m: number; yaw_error_rad: number; terminal_active: boolean } | null
    monitor_events?: { seconds: number; action: number; polygon: string }[]
    elapsed_s?: number
    coast_m?: number
    measured_hz?: number
    max_sample_gap_ms?: number
    feedback_period_s?: number
    low_rtf?: boolean
    execution?: string
    peak_speed_mps?: number
    hold_s?: number
    takeover_m?: number | null
    final_error_m: number
    precision?: {
      passed?: boolean
      hold_s?: number
      corrected?: boolean
      final_base?: [number, number, number]
      elapsed_s?: number
      gate_error_m?: number
      joined_insertion?: boolean
      smooth_approach?: boolean
      approach_from?: number
      start_distance_m?: number
      peak_distance_m?: number
      reverse_m?: number
      center_error_m?: number
      yaw_error_rad?: number
    }
    direction_audit?: DirectionAudit
    drive_response?: { tau_ms: number; steps: number; affected: number; min_scale: number }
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
// 60 Hz live feed. One immutable snapshot per frame; trails are accumulated here so the
// service only sends the current state. Canvas subscribers update Three.js imperatively
// without re-rendering React; small readouts useSyncExternalStore on the same feed.
let liveNow: Live | undefined
let liveLast: Live | undefined
let liveTrail: Line = []
let maneuverTrail: Line = []
let memberTrails: Line[] = []
let memberFineTrails: Line[] = []
let liveHub = new Set<() => void>()
function livePoint(v: Live): [number, number] | undefined {
  if (typeof v.x === 'number' && typeof v.y === 'number') return [v.x, v.y]
  const last = v.xy?.at(-1)
  return last ? [last[0], last[1]] : undefined
}
function appendPoint(trail: Line, p?: [number, number]) {
  if (!p) return
  const last = trail.at(-1)
  if (!last || last[0] !== p[0] || last[1] !== p[1]) trail.push(p)
}
function subscribeLive(fn: () => void) {
  liveHub.add(fn)
  return () => {
    liveHub.delete(fn)
  }
}
function pushLive(value?: Live) {
  if (!value) {
    // Keep the final frame for the viewport: after arrival the car must stay at its
    // goal instead of snapping back to the static start pose on the next re-render.
    if (liveNow) liveLast = liveNow
    liveNow = undefined
  } else {
    if (!liveNow || value.job !== liveNow.job || value.leg !== liveNow.leg) {
      liveTrail = []
      maneuverTrail = []
      memberTrails = []
      memberFineTrails = []
      liveLast = undefined
    }
    if (value.members) {
      const members = value.members.map((member, i) => {
        const xy = memberTrails[i] ??= []
        const fineTrail = memberFineTrails[i] ??= []
        if (member.stage === 'precision' || fineTrail.length) {
          if (!fineTrail.length && xy.length) fineTrail.push(xy[xy.length - 1])
          appendPoint(fineTrail, livePoint(member))
        } else appendPoint(xy, livePoint(member))
        return { ...member, xy, fineTrail }
      })
      liveNow = { ...value, members, xy: members[0]?.xy ?? [] }
    } else {
      if (value.stage === 'precision' || value.stage === 'departure') {
        if (!maneuverTrail.length) appendPoint(maneuverTrail, liveTrail.at(-1) as [number, number] | undefined)
        appendPoint(maneuverTrail, livePoint(value))
      } else appendPoint(liveTrail, livePoint(value))
      liveNow = { ...value, xy: liveTrail, fineTrail: maneuverTrail }
    }
  }
  liveHub.forEach((watch) => watch())
}
function clearLive() {
  liveNow = undefined
  liveLast = undefined
  liveTrail = []
  maneuverTrail = []
  memberTrails = []
  memberFineTrails = []
  liveHub.forEach((watch) => watch())
}
function useLive() {
  return useSyncExternalStore(subscribeLive, () => liveNow)
}
const phases: Record<string, string> = {
  checking_handoff: '检查接管路径与净距',
  initializing: '准备导航', compute_path_to_pose: '全局规划', follow_path: '路径跟踪',
  navigate_to_pose: '自主导航', settling: '停车确认', waiting: '等待通行', arrived: '到位停稳',
}
const protection = ['无干预', '停车', '减速', '按碰撞时间限速', '限制速度']

const maneuverPhases: Record<string, string> = {
  planning_approach: '检查精停路径',
  adjust: '短距退让',
  planning_exit: '已停稳，正在规划退站和下一段路线',
  offset: '调整转向空间', back: '退让', cross: '消除横偏', diagonal: '对正',
  curve: '行进中对正', straight: '直线靠近', insert: '直线入位', reverse_insert: '倒车入位',
  exit: '退出工位', turn: '转向', depart: '倒车离开', hold: '停稳确认',
}

function navigationLabel(row: Job['rows'][number]) {
  if (row.near_handoff?.passed) return '平台接管时停稳'
  if (row.near_handoff) return '接管未完成'
  return row.navigation_passed ? '导航停稳' : row.nav2_action_succeeded ? '动作成功 · 验收未通过' : '导航末帧'
}

function ArrivalSummary({ row, precision }: { row: Job['rows'][number]; precision: boolean }) {
  const nav = row.navigation_outcome!
  const fine = row.precision
  const pair = (xy: number, yaw: number) =>
    `${(xy * 1000).toFixed(5)} mm / ${(Math.abs(yaw) * 180 / Math.PI).toFixed(5)}°`
  return (
    <div className="arrivalSummary">
      <div>
        <span>{navigationLabel(row)}{(row.navigation_to_gate || row.precision?.gate_error_m != null) && ' · 中心距接管点'}{row.final_segment_sampled && ' · 路径加密'}</span>
        <b>{pair(nav.center_error_m, nav.yaw_error_rad)}</b>
      </div>
      <div>
        <span>追加精停{fine?.elapsed_s != null && ` · ${fine.elapsed_s.toFixed(2)} s`}</span>
        <b>{!fine?.final_base ? (precision ? '未进入' : '关闭') :
          !fine.passed ? '未通过' : fine.approach_from ? '短距退让后对正' : fine.smooth_approach ? '行进中对正' : fine.joined_insertion ? '已对正，直接入位' : fine.corrected ? '已修正' : '仅确认停稳'}</b>
      </div>
    </div>
  )
}

function LiveStatus() {
  const live = useLive()
  if (!live) return null
  if (live.members) return (
    <p className="mapHud" aria-label="各车实时状态">
      {live.members.map((m, i) => {
        const fine = m.stage === 'precision'
        const phase = fine ? maneuverPhases[m.phase ?? ''] : phases[m.phase ?? '']
        return <b key={i} data-stage={m.stage ?? 'navigation'}>
          <span>车 {i + 1}</span>
          {fine ? `精停 · ${phase ?? '位姿对正'}` : phase ?? '导航中'} · {m.speed.toFixed(3)} m/s
          {m.center_error_m != null && ` · ${(m.center_error_m * 1000).toFixed(3)} mm`}
          {m.yaw_error_rad != null && ` / ${(Math.abs(m.yaw_error_rad) * 180 / Math.PI).toFixed(3)}°`}
        </b>
      })}
    </p>
  )
  const [action, zone] = live.monitor ?? [-1, '']
  const turn = live.angular ?? 0
  const motion = live.speed < 0.0001
    ? Math.abs(turn) < 0.0001 ? '静止' : turn > 0 ? '原地左转' : '原地右转'
    : Math.abs(live.vy ?? 0) > Math.abs(live.vx ?? live.speed)
      ? (live.vy ?? 0) > 0 ? '左移' : '右移'
      : (live.vx ?? 0) < 0 ? '倒车' : '前进'
  const mm = live.center_error_m == null ? null : live.center_error_m * 1000
  const deg = live.yaw_error_rad == null ? null : Math.abs(live.yaw_error_rad * 180 / Math.PI)
  return (
    <p className="mapHud" data-stage={live.stage ?? 'navigation'}>
      <span>{chassis[live.model ?? ''] ?? live.model ?? '车辆'} · {motion}</span>
      <b>{live.speed.toFixed(3)} m/s · {(turn * 180 / Math.PI).toFixed(1)}°/s</b>
      {live.stage === 'precision' || live.stage === 'departure' ? <>
        <b>{live.stage === 'precision' ? '到站精停' : '退站'} · {maneuverPhases[live.phase ?? ''] ?? '位姿对正'}</b>
        <b>理想反馈 · 静态净距检查</b>
      </> : <>
        <b>{live.controller?.toUpperCase()} · {phases[live.phase ?? ''] ?? '运行中'}{live.terminal_seen && live.controller !== 'nmpc' && ' · 已进入末段'}</b>
        <b data-alert={action > 0} title={zone || 'Nav2 碰撞监控最近一次动作'}>
          防碰撞 · {action < 0 ? '未收到状态' : protection[action] ?? '未知动作'}
        </b>
      </>}
      <b>{live.stage === 'departure' ? '退站目标' : live.stage === 'precision' ? '最终目标' : live.gate ? '接管点' : '导航目标'} · 中心误差 {mm == null ? '—' : mm >= 1000 ? (mm / 1000).toFixed(3) + ' m' : mm.toFixed(3) + ' mm'}</b>
      <b>航向误差 {deg == null ? '—' : deg.toFixed(4) + '°'}</b>
    </p>
  )
}
function LiveRunMap({ clearance }: { clearance: number }) {
  const live = useLive()
  if (!live) return null
  return (
    <>
      <MapView data={live} clearance={clearance} />
      <LiveStatus />
    </>
  )
}
// A trace uses base_link. A placed start uses the chassis centre. Only the
// fallback rectangle is drawn at the envelope centre (including overhangs).
function markerFrame(center: number[], assembly?: AssemblyData, box?: number[]) {
  const [cx, cy] = center
  const [x, y] = !assembly && box ? box : center
  const place = (point: number[], yaw: number, dx: number, dy: number) => [
    point[0] + dx * Math.cos(yaw) - dy * Math.sin(yaw),
    point[1] + dx * Math.sin(yaw) + dy * Math.cos(yaw),
    yaw,
  ]
  return {
    zone: !assembly && box ? box.slice(2) : undefined,
    fromBase: (point: number[], yaw: number) => place(point, yaw, x, y),
    fromCenter: (pose: number[]) => place(pose, pose[2] ?? 0, x - cx, y - cy),
  }
}

function envelopeBox(points?: Line) {
  if (!points?.length) return
  const x = points.map(p => p[0]), y = points.map(p => p[1])
  const [left, right, bottom, top] = [Math.min(...x), Math.max(...x), Math.min(...y), Math.max(...y)]
  return [(left + right) / 2, (bottom + top) / 2, right - left, top - bottom]
}

type ViewportAssets = { key: string; scene: Scene; assemblies: AssemblyData[] }
// Only display geometry survives a workspace switch. A fresh server preview
// supplies the snapshot key, map pixels, validation and live job every time.
let lastViewport: ViewportAssets | undefined

function ProjectViewport({
  audit,
  liveJob,
  running,
  map,
  draft,
  current,
  flat,
  toggle,
  trace,
  playback,
  frame,
  clearance = 0,
}: {
  audit?: DirectionAudit
  liveJob?: string
  running: boolean
  map: ProjectMap
  draft: Props['draft']
  current: boolean
  flat: boolean
  toggle: (v: boolean) => void
  trace?: Trace
  playback?: FleetReplay
  frame: number
  clearance?: number
}) {
  const [scope, selectGrid] = useState<'global' | 'local' | ''>('global')
  const [snapshot, showGrid] = useState<{key: string; grid: CostGrid}>()
  const [gridError, setGridError] = useState(false)
  const gridKey = liveJob && !map.members && scope ? liveJob + '/' + scope : ''
  useEffect(() => {
    if (!gridKey) return
    setGridError(false)
    const controller = new AbortController()
    let version = ''
    let timer: number
    async function pollGrid() {
      try {
        const result = await api<{unchanged?: boolean; grid?: CostGrid}>(
          'planar/grid/' + gridKey + '?version=' + version, undefined, controller.signal)
        if (controller.signal.aborted || result.unchanged) return
        setGridError(false)
        version = result.grid?.version ?? ''
        showGrid(result.grid ? {key: gridKey, grid: result.grid} : undefined)
      } catch {
        if (!controller.signal.aborted) {
          showGrid(undefined)
          setGridError(true)
        }
        version = ''
      } finally {
        if (running && !controller.signal.aborted) timer = window.setTimeout(pollGrid, 150)
      }
    }
    void pollGrid()
    return () => {controller.abort(); window.clearTimeout(timer)}
  }, [gridKey, running])
  const [fullScreen, setFullScreen] = useState(false)
  const viewport = useRef<HTMLDivElement>(null)
  useEffect(() => {
    const stage = viewport.current?.closest<HTMLElement>('.navMapStage')
    if (!stage || !fullScreen) return
    // The top layer fills this tab without requiring permission to take over the display.
    stage.popover = 'auto'
    const changed = () => {
      if (!stage.matches(':popover-open')) setFullScreen(false)
    }
    stage.addEventListener('toggle', changed)
    stage.showPopover()
    return () => {
      stage.removeEventListener('toggle', changed)
      if (stage.matches(':popover-open')) stage.hidePopover()
      stage.removeAttribute('popover')
    }
  }, [fullScreen])
  const [goalFocus, inspectGoal] = useState(0)
  const [reset, home] = useState(0),
    [follow, track] = useState(true)
  const key = JSON.stringify([
    draft.source,
    draft.layout,
    draft.anchors,
    draft.model,
    draft.size,
    draft.structure,
    draft.vendor,
    map.members ? draft.fleet_plan?.profiles : null,
    current,
    current && !map.members ? map.navigation_identity?.vehicle ?? map.key : map.key,
  ])
  const [assets, setAssets] = useState<ViewportAssets | undefined>(() =>
    current && lastViewport?.key === key ? lastViewport : undefined,
  )
  const [failed, fail] = useState('')
  useEffect(() => {
    fail('')
    // Never overlay a different project's current equipment or USD on a frozen raster.
    if (!current) return
    if (lastViewport?.key === key) {
      setAssets(lastViewport)
      return
    }
    const ctrl = new AbortController()
    Promise.all([
      api<Scene>('scene/' + draft.source, draft.layout ?? null, ctrl.signal),
      Promise.all((map.members ?? [null]).map((_, i) => {
        const profile = map.members && draft.fleet_plan?.profiles?.[i]
        return api<AssemblyData>('assembly/parts', profile ? { ...draft, ...profile } : draft, ctrl.signal)
      })),
      draft.anchors
        ? api<{ ok: boolean; transform: number[] }>('registration', draft.anchors, ctrl.signal)
        : undefined,
    ])
      .then(([scene, assemblies, fit]) => {
        if (fit) scene.map_from_world = fit.ok ? fit.transform : undefined
        if (ctrl.signal.aborted) return
        const ready = { key, scene, assemblies }
        lastViewport = ready
        setAssets(ready)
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
    [loaded, map.key, map.origin, map.width, map.height, map.resolution, map.image],
  )
  const assembly = loaded?.assemblies[0]
  const positions = useMemo(() => !trace?.members ? trace?.samples.map(r => [r[1], r[2]]) ?? [] : [], [trace])
  const path = useMemo(() => positions.slice(0, frame + 1), [positions, frame])
  const tail = useMemo(() => trace?.members ? [] : afterNavigation(trace), [trace])
  const fine = trace ? tail.slice(0, Math.max(0, frame + 1 - trace.samples.length)) : []
  const base = fine.at(-1) ?? (path.length ? [...path.at(-1)!, trace?.samples[frame]?.[3] ?? 0] : null)
  const vehicle = useMemo(() => markerFrame(map.center ?? assembly?.center ?? [0, 0], assembly,
    envelopeBox(map.footprint)), [map.center, map.footprint, assembly])
  const peers = useMemo(() => map.members?.map((m, i) => {
    const parts = loaded?.assemblies[i]
    return markerFrame(m.center ?? parts?.center ?? [0, 0], parts, m.box)
  }), [map.members, loaded])
  const pose = base ? vehicle.fromBase(base, base[2] ?? 0) : vehicle.fromCenter(map.start)
  const marks: Mark[] = [
    {
      layer: 'car',
      key: 'vehicle',
      title: '',
      pose,
      color: '#0071e3',
      assembly,
      zone: vehicle.zone,
      locked: true,
    },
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
  map.direction_checks?.forEach((z, i) => {
    const [x, y, u, v] = z.bounds
    marks.push({ layer: 'zone', key: 'oneway' + i, color: '#007a70', locked: true,
      title: `单向区 ${i+1} · ${directionLabel(z)}`, pose: [(x+u)/2,(y+v)/2,0], zone: [u-x,v-y] })
  })
  const violation = audit?.violation
  if (violation) {
    const [x, y] = violation.xy
    marks.push({ layer: 'zone', key: 'directionFailure', title: `区 ${violation.zone} · 逆向起点`,
      color: '#c82333', pose: [x, y, 0], zone: [.24, .24], locked: true, bad: true })
  }
  const lines: PathLine[] = [
    { points: trace?.plan ?? [], color: '#6457b6', trace: true },
    { points: path, color: '#0671db', trace: true },
    { points: fine, color: '#d56802', trace: true },
  ]
  // Display only: select the latest real sample at this replay time. No pose integration.
  if (map.members) {
    marks.length = lines.length = 0
    const elapsed = playback?.times[frame] ?? 0
    map.members.forEach((m, i) => {
      const color = ['#0671db', '#ad3676', '#00756c', '#8850ba'][i]
      const track = playback?.tracks[i]
      const at = track && fleetFrame(track, elapsed)
      const route = track && at ? track.path.slice(0, at.index + 1) : []
      const correction = track && at?.fine
        ? track.correction.slice(0, at.index + 1 - track.navCount + (track.navCount ? 1 : 0)) : []
      const assembly = loaded?.assemblies[i]
      const marker = peers![i]
      const last = correction.at(-1) ?? route.at(-1)
      const pose = last && at?.row ? marker.fromBase(last, at.row[3]) : marker.fromCenter(m.start)
      marks.push(
        {
          layer: 'car',
          key: i ? 'vehicle' + i : 'vehicle',
          title: `车 ${i + 1}`,
          pose,
          zone: marker.zone,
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
      lines.push({ points: route, color, trace: true }, { points: correction, color: '#d56802', trace: true })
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
  map.entries?.forEach((entry, i) => {
    if (!entry) return
    const { gate } = entry
    marks.push({ layer: 'stop', key: 'gate' + i, pose: gate, title: '接管', color: '#d56802', locked: true })
    lines.push({ points: [gate, map.stops[i][1]], color: '#d56802' })
  })
  // The canvas consumes live frames imperatively, so 60 Hz updates never re-render this view.
  const liveStream = useMemo<CanvasStream>(() => {
    return {
      subscribe: subscribeLive,
      read: () => {
        const live = liveNow ?? liveLast
        if (!live || !liveJob || live.job !== liveJob) return undefined
        if (live.members && map.members) {
          const vehicles = live.members.flatMap((member, i) => {
            const point = member.fineTrail?.at(-1) ?? member.xy.at(-1)
            const pose = point && peers?.[i]?.fromBase(point, member.yaw)
            return pose ? [{ key: i ? 'vehicle' + i : 'vehicle', pose }] : []
          })
          return {
            live: !!liveNow,
            marks: vehicles,
            lines: live.members.flatMap((member, i) => [
              { index: 2 * i, points: member.xy },
              { index: 2 * i + 1, points: member.fineTrail ?? [] },
            ]),
          }
        }
        const point = live.fineTrail?.at(-1) ?? live.xy.at(-1)
        const pose = point && vehicle.fromBase(point, live.yaw)
        return {
          live: !!liveNow,
          marks: pose ? [{ key: 'vehicle', pose }] : [],
          lines: [
            { index: 0, points: live.plan },
            { index: 1, points: live.xy },
            { index: 2, points: live.fineTrail ?? [] },
          ],
        }
      },
    }
  }, [map.members, vehicle, peers, liveJob])
  // 场景工程的「精细」/「场景模型」偏好直读 localStorage（页签切换会重渲染，读到最新值）。
  const sceneFine = localStorage.getItem('mrp.sceneFine') === '1'
  const sceneModel = localStorage.getItem('mrp.sceneUsd') !== '0'
  return (
    <div className="rehearsalViewport" ref={viewport}>
      <PlanCanvas
        grid={snapshot?.key === gridKey ? snapshot.grid : undefined}
        scene={scene}
        matrix={scene.map_from_world}
        flat={flat}
        fine={sceneFine}
        marks={marks}
        lines={lines}
        active={playback?.selected ? 'vehicle' + playback.selected : 'vehicle'}
        tool="preview"
        equipment={noop}
        pick={noop}
        hover={noop}
        commit={noop}
        face={noop}
        place={noop}
        focus={0}
        goalFocus={goalFocus}
        follow={follow}
        reset={reset}
        stream={trace ? undefined : liveStream}
        layers={{
          map: true,
          solids: true,
          usd: sceneModel && !!loaded,
          labels: true,
          envelope: true,
          stop: true,
        }}
        clearance={clearance}
      />
      {current && failed && <small role="alert">{failed}</small>}
      <div className="viewportTools" role="group" aria-label="地图视图">
        {!current && <strong>历史回放 · 冻结地图与包络</strong>}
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
        {!map.members && current && !trace && (
          <div className="segment" role="group" aria-label="代价地图">
            {(['global', 'local'] as const).map((kind) => (
              <button key={kind} aria-pressed={scope === kind}
                title="再次点击隐藏代价地图" onClick={() => selectGrid(scope === kind ? '' : kind)}>
                {kind === 'global' ? '全局代价' : '局部代价'}
              </button>
            ))}
          </div>
        )}
        <button aria-pressed={follow} onClick={() => {
          inspectGoal(0)
          track(!follow)
        }}>
          <LocateFixed size={14} />{playback ? `跟随车 ${playback.selected + 1}` : '跟随车辆'}
        </button>
        <button
          onClick={() => {
            track(false)
            inspectGoal(0)
            home(reset + 1)
          }}
        >
          <Scan size={14} />全景
        </button>
        {!map.members && (
          <button title="放大终点，检查车身位置和姿态" onClick={() => {
            track(false)
            inspectGoal((n) => n + 1)
          }}><Focus size={14} />终点</button>
        )}
        {'showPopover' in HTMLElement.prototype && (
          <button aria-pressed={fullScreen} title="放大地图，按 Esc 返回" onClick={() => setFullScreen(!fullScreen)}>
            {fullScreen ? <Minimize2 size={14} /> : <Maximize2 size={14} />}{fullScreen ? '退出全屏' : '全屏'}
          </button>
        )}
      </div>
      {!map.members && current && !trace && scope && <div className="gridSource" role="status">
        <strong>{scope === 'global' ? '全局代价' : '局部代价'}</strong>
        {!gridKey ? '预演启动后接收' : gridError ? '读取失败' : snapshot?.key !== gridKey ?
          (running ? '等待 Nav2 发布' : '无栅格记录') : <>
            {running ? '实时' : '末帧'} · {snapshot.grid.cells?.join(' × ') ?? '—'} 格
            {snapshot.grid.resolution != null && ` · ${Number((snapshot.grid.resolution * 1000).toFixed(3))} mm/格`}
          </>}
      </div>}
    </div>
  )
}
/** 凸多边形沿外法线等距外扩 margin（m），用于显示静态净距外扩轮廓 */
function offsetPolygon(poly: Line, margin: number): Line {
  if (poly.length < 3 || margin <= 0) return poly
  let area = 0
  for (let i = 0; i < poly.length; i++) {
    const [x1, y1] = poly[i],
      [x2, y2] = poly[(i + 1) % poly.length]
    area += x1 * y2 - x2 * y1
  }
  const sign = area >= 0 ? 1 : -1
  const lines = poly.map((p, i) => {
    const [x1, y1] = p,
      [x2, y2] = poly[(i + 1) % poly.length]
    const dx = x2 - x1,
      dy = y2 - y1,
      len = Math.hypot(dx, dy) || 1
    const nx = (sign * dy) / len,
      ny = (-sign * dx) / len
    return { px: x1 + nx * margin, py: y1 + ny * margin, dx, dy }
  })
  return lines.map((cur, i) => {
    const prev = lines[(i - 1 + lines.length) % lines.length]
    const denom = prev.dx * cur.dy - prev.dy * cur.dx
    if (Math.abs(denom) < 1e-9) return [cur.px, cur.py]
    const t = ((cur.px - prev.px) * cur.dy - (cur.py - prev.py) * cur.dx) / denom
    return [prev.px + t * prev.dx, prev.py + t * prev.dy]
  })
}
function MapView({ data, fine, clearance = 0 }: { data: Live; fine?: Line; clearance?: number }) {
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
            {data.footprint && clearance > 0 && (
              <polygon
                points={points(offsetPolygon(data.footprint, clearance))}
                fill="#e08b2a16"
                stroke="#c76b0c"
                strokeWidth=".012"
                strokeDasharray=".05 .03"
              />
            )}
            {data.footprint && (
              <polygon points={points(data.footprint)} fill="#2679e52b" stroke="#1961b8" strokeWidth=".015" />
            )}
            <path d="M.1 0 L-.08 -.07 L-.08 .07 Z" fill="#193553" />
          </g>
        )}
      </svg>
      <small>
        {data.xy.length > 0 &&
          `虚线：规划 · 蓝色：导航 · 橙色：精停 · 蓝色实线：车体轮廓 · 琥珀虚线：外扩 ${(clearance * 1000).toFixed(0)} mm 静态净距`}
      </small>
    </>
  )
}
const speedSeries = [
  { col: 6, label: '控制器', color: '#824db7' },
  { col: 8, label: '平滑器', color: '#da7310' },
  { col: 4, label: '车体', color: '#0671db' },
]
function SpeedPlot({
  samples,
  frame,
  seek,
  splitTime,
}: {
  samples: Line
  frame: number
  seek: (n: number) => void
  splitTime?: number
}) {
  const [hidden, toggle] = useState<number[]>([])
  const { paths, limit, duration } = useMemo(() => {
    const duration = Math.max(0.001, samples.at(-1)?.[0] ?? 0)
    const limit = samples.reduce(
      (m, row) => Math.max(m, Math.abs(row[4]), Math.abs(row[6] ?? 0), Math.abs(row[8] ?? 0)),
      0.01,
    )
    const paths = speedSeries.map(({ col }) =>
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
  const splitX = splitTime != null && splitTime > 0 ? (600 * splitTime) / duration : null
  return (
    <div className="speedPlot">
      <div className="speedLegend">
        <span className="speedPlotTitle">速度跟踪曲线</span>
        {speedSeries.map(({ col, label, color }) => (
          <button
            type="button"
            key={col}
            className={`speedLegendItem${hidden.includes(col) ? ' muted' : ''}`}
            aria-pressed={!hidden.includes(col)}
            title={`点击显示/隐藏${label}速度`}
            onClick={() => toggle(hidden.includes(col) ? hidden.filter((c) => c !== col) : [...hidden, col])}
          >
            <i style={{ background: color }} />
            {label}
            <b>{Number.isFinite(row[col]) ? row[col].toFixed(3) : '—'}</b>
          </button>
        ))}
        <small>±{limit.toFixed(2)} m/s · 点击定位</small>
      </div>
      <div className="speedChart">
        <span className="speedAxisTop">+{limit.toFixed(2)}</span>
        <span className="speedAxisMid">0</span>
        <span className="speedAxisBottom">−{limit.toFixed(2)}</span>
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
          {splitX != null && splitX < 600 && (
            <line x1={splitX} x2={splitX} y1="4" y2="106" stroke="#d56802" strokeWidth="1" strokeDasharray="4 3" opacity=".65" />
          )}
          {paths.map((d, i) =>
            hidden.includes(speedSeries[i].col) ? null : (
              <path
                key={i}
                d={d}
                fill="none"
                stroke={speedSeries[i].color}
                strokeWidth={1.9 - i * 0.3}
                strokeLinejoin="round"
                strokeLinecap="round"
              />
            ),
          )}
          <line x1={x} x2={x} y1="4" y2="106" stroke="#172d44" strokeWidth="1" opacity=".55" />
          {speedSeries.map(({ col, color }) =>
            hidden.includes(col) || !Number.isFinite(row[col]) ? null : (
              <circle
                key={col}
                cx={x}
                cy={55 - (50 * row[col]) / limit}
                r="3.4"
                fill="#fff"
                stroke={color}
                strokeWidth="1.8"
              />
            ),
          )}
        </svg>
      </div>
      <div className="speedTicks">
        <span>0 s</span>
        <span>{(duration / 2).toFixed(2)} s</span>
        <span>{duration.toFixed(2)} s</span>
      </div>
    </div>
  )
}

function FleetReplayStatus({ playback, frame }: { playback: FleetReplay; frame: number }) {
  const elapsed = playback.times[frame]
  return (
    <p className="mapHud" aria-label="各车回放状态">
      {playback.tracks.map((track, i) => {
        const { row, fine, ended } = fleetFrame(track, elapsed)
        return <b key={i} data-stage={fine ? 'precision' : 'navigation'}>
          <span>车 {i + 1}</span>
          {!row ? '等待首帧' : <>{fine ? '到站精停' : '导航'} · {ended ? '记录结束' : `${Math.hypot(row[4], row[13] ?? 0).toFixed(3)} m/s`}</>}
        </b>
      })}
    </p>
  )
}

function Replay({
  trace,
  playback,
  map,
  frame,
  seek,
  onClose,
  clearance = 0,
}: {
  trace: Trace
  playback?: FleetReplay
  map?: ProjectMap
  frame: number
  seek: (n: number) => void
  onClose?: () => void
  clearance?: number
}) {
  const [playing, setPlaying] = useState(false)
  const [rate, setRate] = useState(1)
  const track = playback?.tracks[playback.selected]
  const samples = track?.samples ?? trace.samples
  const n = track?.navCount ?? trace.samples.length
  const fine = useMemo(() => playback ? [] : afterNavigation(trace), [trace, playback])
  const total = Math.max(1, playback?.times.length ?? (n + fine.length))
  const frameRef = useRef(frame),
    emitted = useRef(-1)
  frameRef.current = frame
  useEffect(() => {
    if (!playing) return
    if (frameRef.current >= total - 1) {
      setPlaying(false)
      return
    }
    // 60 Hz 回放：按显示刷新推进；长轨迹在约 12 秒内播完，短轨迹保持逐帧节奏
    const perMs = Math.max(1 / 40, total / 12000) * rate
    let cursor = frameRef.current
    let raf = 0,
      last = performance.now()
    const tick = (ts: number) => {
      const dt = Math.min(64, ts - last)
      last = ts
      if (emitted.current !== frameRef.current) cursor = frameRef.current
      cursor = Math.min(total - 1, cursor + perMs * dt)
      const next = Math.round(cursor)
      if (next !== frameRef.current) {
        emitted.current = next
        seek(next)
      }
      if (cursor >= total - 1) {
        setPlaying(false)
        return
      }
      raf = requestAnimationFrame(tick)
    }
    raf = requestAnimationFrame(tick)
    return () => cancelAnimationFrame(raf)
  }, [playing, total, rate, seek])
  const selected = track && playback && fleetFrame(track, playback.times[frame])
  const sampleIndex = selected ? Math.max(0, selected.index) : Math.min(frame, n - 1)
  const r = samples[sampleIndex]
  if (!r) return <p>没有可回放的导航帧。</p>
  const inFine = selected ? selected.fine : frame >= n
  const fineRow = inFine && !playback ? fine[frame - n] : undefined
  const steeringRows = playback && (inFine || selected?.ended) ? [] : trace.steering ?? []
  const elapsed = playback?.times[frame] ?? r[0]
  const steer = steeringRows.length
    ? steeringRows.reduce<Line[number] | undefined>((last, row) => (row[0] <= elapsed ? row : last), undefined)
    : undefined
  const steerMode = steer == null ? null : ['NMPC', '末段精调', '备用巡航接管'][steer[7]] ?? '未知'
  const deg = (v?: number) => (Number.isFinite(v) ? `${((v! * 180) / Math.PI).toFixed(1)}°` : '—')
  const navTime = n > 0 ? samples[n - 1][0] : 0
  const split = (100 * n) / total
  const navFill = (100 * Math.min(frame, n - 1)) / Math.max(1, total - 1)
  const fineFill = (100 * Math.max(0, frame - n + 1)) / Math.max(1, total - 1)
  const progress = 100 * frame / Math.max(1, total - 1)
  const timelineBg = playback ? `linear-gradient(90deg, #0671db ${progress}%, #e2e9f2 ${progress}%)`
    : `linear-gradient(90deg, transparent 0 ${split}%, #d56802 ${split}% ${split + fineFill}%, transparent ${split + fineFill}% 100%), linear-gradient(90deg, #0671db 0 ${navFill}%, #e2e9f2 ${navFill}% 100%)`
  const phase = playback
    ? `车 ${playback.selected + 1} · ${inFine ? '到站精停' : '导航'}${selected?.ended ? '末帧' : ''}`
    : inFine
      ? stationPhases[String(fineRow?.[3])] ?? '末段精停'
      : steerMode === '备用巡航接管' ? '备用巡航接管' : '导航巡航'
  const goal = trace.goal
  const dist = r[trace.columns?.indexOf('center_error_m') ?? -1]
  const yawErr =
    goal?.length >= 3 ? Math.abs(Math.atan2(Math.sin(r[3] - goal[2]), Math.cos(r[3] - goal[2]))) * 180 / Math.PI : undefined
  const jump = (delta: number) => {
    setPlaying(false)
    seek(Math.min(total - 1, Math.max(0, frame + delta)))
  }
  return (
    <div
      className="replayPanel"
      tabIndex={0}
      onKeyDown={(e) => {
        if (e.target instanceof HTMLInputElement || e.target instanceof HTMLSelectElement) return
        if (e.key === 'ArrowLeft') { e.preventDefault(); jump(e.shiftKey ? -10 : -1) }
        else if (e.key === 'ArrowRight') { e.preventDefault(); jump(e.shiftKey ? 10 : 1) }
        else if (e.key === ' ' && e.target instanceof HTMLButtonElement === false) {
          e.preventDefault()
          setPlaying(!playing)
        }
      }}
    >
      {!map && (
        <MapView
          data={{ ...trace, xy: trace.samples.slice(0, frame + 1).map((row) => [row[1], row[2]]), yaw: r[3] }}
          fine={fine.slice(0, Math.max(0, frame - n + 1))}
          clearance={clearance}
        />
      )}
      <div className="replayHeader">
        <div className="replayHeading">
          <strong>{playback ? '全队同步回放' : '轨迹回放'}</strong>
          <span className="replayPhase" data-fine={inFine || undefined}>{phase}</span>
          {(!inFine || playback) && <small className="replayTime">{elapsed.toFixed(2)} s</small>}
        </div>
        <div className="replayHeaderTools">
          <label className="replaySpeed">
            倍速
            <select value={rate} onChange={(e) => setRate(Number(e.target.value))} aria-label="回放倍速">
              {[0.5, 1, 2, 4].map((v) => (
                <option key={v} value={v}>{v}×</option>
              ))}
            </select>
          </label>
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
      <div className="replayControls">
        <div className="replayTransport">
          <button
            type="button"
            aria-label="首帧"
            title="首帧"
            disabled={frame === 0}
            onClick={() => { setPlaying(false); seek(0) }}
          >
            <SkipBack />
          </button>
          <button
            type="button"
            aria-label="上一帧"
            title="上一帧（← / Shift+← 十帧）"
            disabled={frame === 0}
            onClick={() => jump(-1)}
          >
            <ChevronLeft />
          </button>
          <button
            type="button"
            className="replayPlay"
            aria-label={playing ? '暂停' : '播放'}
            title={playing ? '暂停（空格）' : '播放（空格）'}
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
            title="下一帧（→ / Shift+→ 十帧）"
            disabled={frame >= total - 1}
            onClick={() => jump(1)}
          >
            <ChevronRight />
          </button>
          <button
            type="button"
            aria-label="末帧"
            title="末帧"
            disabled={frame >= total - 1}
            onClick={() => { setPlaying(false); seek(total - 1) }}
          >
            <SkipForward />
          </button>
        </div>
        <div className="replayTimelineWrap">
          <div className="replayPhaseBar" aria-hidden="true">
            <span style={{ flexGrow: n }} className="nav">{playback ? `全队 · ${playback.times.at(-1)?.toFixed(2)} s` : `导航 · ${navTime.toFixed(2)} s`}</span>
            {track && track.samples.length > n && <span className="fine">橙色 · 精停 {track.samples.length - n} 帧</span>}
            {fine.length > 0 && <span style={{ flexGrow: fine.length }} className="fine">{trace.departure ? '精停与退站' : '精停'} · {fine.length} 帧</span>}
          </div>
          <input
            className="replayRange"
            aria-label="回放帧"
            type="range"
            min={0}
            max={total - 1}
            value={frame}
            style={{ background: timelineBg }}
            onChange={(e) => {
              setPlaying(false)
              seek(Number(e.target.value))
            }}
          />
        </div>
        <output className="replayCount">
          {frame + 1}
          <i>/ {total}</i>
        </output>
      </div>
      {(!inFine || playback) && <div className="replayReadout">
        <span>
          <small>{playback ? `车 ${playback.selected + 1} · 采样时间` : '时间'}</small>
          <b>{r[0].toFixed(2)} s</b>
        </span>
        <span data-accent="controller">
          <small>控制器速度</small>
          <b>{Number.isFinite(r[6]) ? r[6].toFixed(3) : '—'} m/s</b>
        </span>
        <span data-accent="smooth">
          <small>平滑器速度</small>
          <b>{Number.isFinite(r[8]) ? r[8].toFixed(3) : '—'} m/s</b>
        </span>
        <span data-accent="body">
          <small>{playback ? '纵向速度' : '车体速度'}</small>
          <b>{r[4].toFixed(3)} m/s</b>
        </span>
        {playback && r[13] != null && <span>
          <small>横向速度</small>
          <b>{r[13].toFixed(3)} m/s</b>
        </span>}
        <span>
          <small>角速度</small>
          <b>{r[5].toFixed(3)} rad/s</b>
        </span>
        {dist != null && (
          <span>
            <small>{inFine ? '最终目标' : trace.entry ? '接管点' : '导航目标'} · 车身中心误差</small>
            <b>{dist < 0.001 ? `${(dist * 1e6).toFixed(0)} µm` : `${dist.toFixed(3)} m`}</b>
          </span>
        )}
        {yawErr != null && (
          <span>
            <small>航向误差</small>
            <b>{yawErr < 0.01 ? `${yawErr.toFixed(4)}°` : `${yawErr.toFixed(2)}°`}</b>
          </span>
        )}
      </div>}
      {inFine && fineRow && (
        <div className="replayFineBanner">
          <strong>{phase} · 理想位姿反馈</strong>
          <span>采样 #{frame - n + 1} / {fine.length}</span>
        </div>
      )}
      <SpeedPlot
        samples={samples}
        frame={sampleIndex}
        seek={playback ? i => seek(playback.times.indexOf(samples[i][0])) : seek}
        splitTime={navTime}
      />
      {steer && (
        <div className="steeringReadout" data-mode={steer[7]}>
          <span className="steeringMode">
            <small>舵轮模式</small>
            <b>{steerMode}</b>
          </span>
          <span>
            <small>估算舵角 1 / 2</small>
            <b>{deg(steer[1])} / {deg(steer[2])}</b>
          </span>
          <span>
            <small>目标舵角 1 / 2</small>
            <b>{deg(steer[3])} / {deg(steer[4])}</b>
          </span>
          <span>
            <small>目标轮速 1 / 2</small>
            <b>{steer[5]?.toFixed(2) ?? '—'} / {steer[6]?.toFixed(2) ?? '—'} rad/s</b>
          </span>
        </div>
      )}
    </div>
  )
}
function carLabel(id: string) {
  return id.replace(/^robot0*(\d+)$/, '车 $1')
}

type ResultRow = Job['rows'][number]
function pointAccepted(row: ResultRow) {
  return row.acceptance?.point_profile === 'point-1mm-v2' && row.acceptance.point_passed === true
}
function accepted(row: ResultRow, project?: ProjectMap) {
  return !row.failures.length && (!project || (row.acceptance?.version === 1 && (row.platform_passed === true || pointAccepted(row))))
}

function verdict(row: ResultRow, project?: ProjectMap) {
  if (!project) return '试验容差达标'
  if (row.acceptance?.version !== 1) return '历史任务达标 · 统一标准未复核'
  if (row.acceptance.point_profile === 'point-1mm-v2')
    return pointAccepted(row) ? '普通到位通过 · 1 mm / 1°' : '普通到位未通过'
  if (row.platform_passed) return row.precision?.corrected ? '平台通过 · 追加精停修正' : '平台通过'
  return row.point_comparison_passed ? '普通对照达标 · 平台未通过' : '平台未通过'
}

function FleetTraffic({ row }: { row: ResultRow }) {
  const time = (s: number) => `${s.toFixed(3)} s`
  return <section className="diagGroup">
    <h6>实际路线预约与联合避碰</h6>
    <dl>
      <div>
        <dt>联合避碰</dt>
        <dd>{row.peer_brakes == null ? '无联合制动记录' : `联合制动 ${row.peer_brakes} 次`}</dd>
      </div>
      {!row.routes?.length && <div><dt>实际路线预约</dt><dd>无预约记录</dd></div>}
      {row.routes?.map((route, i) => (
        <div key={i}>
          <dt>{route.kind === 'bay' ? '退让位' : '终点'} · {route.points} 个路径点</dt>
          <dd>
            申请 {time(route.requested_s)} · {route.granted_s == null ? '未放行'
              : `放行 ${time(route.granted_s)}（等待 ${time(route.granted_s - route.requested_s)}）`}
            {' · '}{route.released_s == null ? '未释放' : `释放 ${time(route.released_s)}`}
            <br />阻塞车辆 · {route.blockers.map(carLabel).join('、') || '无'}
          </dd>
        </div>
      ))}
    </dl>
  </section>
}

function FleetArrival({ row, enabled }: { row: ResultRow; enabled: boolean }) {
  const fine = row.precision
  const hold = enabled ? fine?.hold_s : row.hold_s
  const passed = enabled ? fine?.passed : row.navigation_passed
  const granted = row.routes?.filter(r => r.granted_s != null).length
  return <div className="fleetArrival">
    <small>
      {row.near_handoff ? navigationLabel(row) : row.navigation_passed ? '导航达标' : '导航未达标'} · {!enabled ? '精停关闭'
        : fine?.passed == null ? (row.navigation_passed ? '精停未完成' : '精停未启动')
        : fine.passed ? (fine.corrected ? '精停达标 · 已修正' : '精停达标 · 仅确认停稳') : '精停未达标'}
      {enabled && fine?.elapsed_s != null && ` · 精停用时 ${fine.elapsed_s.toFixed(2)} s`}
      {passed && hold != null && ` · 停稳 ${hold.toFixed(2)} s`}
    </small>
    {(row.routes || row.peer_brakes != null) && <small>
      {row.routes && (row.routes.length ? `实际路线预约 ${granted}/${row.routes.length} 放行` : '无路线预约记录')}
      {row.routes && row.peer_brakes != null && ' · '}
      {row.peer_brakes != null && `联合制动 ${row.peer_brakes} 次`}
    </small>}
  </div>
}

function noPlannedPath(row: Job['rows'][number]) {
  // Older snapshots have no path count. A failed planning action without
  // an endpoint cannot yield a measured parking error.
  if (row.navigation_passed || row.precision?.passed != null) return false
  return row.path_points === 0 || (row.path_points == null && row.planner_endpoint_error_m == null &&
    row.failures.some(f => /^compute_path_(to_pose|through_poses):/.test(f)))
}

function failureHint(text: string) {
  if (text.startsWith('退站前规划失败')) return '本站精停完成，下一段规划未通过，车辆留在本站'
  if (text.startsWith('实际退站出口')) return text
  if (text.startsWith('单向区')) return text
  if (/Simulator missed heartbeat/.test(text)) {
    const gap = text.match(/heartbeat: ([\d.]+) ms/)
    return gap ? `二维仿真步进间隔 ${gap[1]} ms，超过 250 ms` : '二维仿真步进间隔超过 250 ms'
  }
  if (/static clearance/i.test(text)) return '未满足项目静态净距'
  const conflict = /blocked (peer braking|relative) sweep: (robot\d+) \/ (robot\d+)/.exec(text)
  if (conflict) return `${carLabel(conflict[2])}与${carLabel(conflict[3])}${conflict[1] === 'relative' ? '运动范围冲突' : '制动空间不足'}，车队保护停止`
  const peer = /^Fleet stopped: (robot\d+):/.exec(text)
  if (peer) return `${carLabel(peer[1])} 失败，本车联停`
  if (text.startsWith('Fleet stopped: ')) return '车队保护停止，请查看技术详情'
  if (text === 'Navigation success not confirmed') return '导航验收未确认'
  if (text === 'settled pose outside tolerance') return '停稳位姿超出导航到达容差'
  if (text === 'Heading outside requested navigation tolerance') return '航向误差超出导航到达容差'
  if (text === 'Centre outside requested navigation tolerance') return '车身中心误差超出导航到达容差'
  const timeout = /^(follow_path|compute_path_to_pose|navigate_to_pose): timeout after ([\d.]+) s/.exec(text)
  if (timeout) return `${phases[timeout[1]]}等待超时（${timeout[2]} s）`
  if (text.startsWith("follow_path: {'cmd_vel_nav'")) return '路径跟踪等待超时'
  if (text.startsWith('Traffic reservation timeout')) return '等待通行许可超时'
  if (text.startsWith('实际路线') || text.startsWith('联合制动')) return text
  const parked = /actual route blocked by parked (robot\d+)/.exec(text)
  if (parked) return `已停稳的${carLabel(parked[1])}阻塞实际路线`
  if (text === 'precision no clear approach') return '精停候选动作均无法满足静态净距，已在动作前停止'
  const final = text.match(/outside ([\d.]+ mm) \/ ([\d.]+) degree target/i)
  if (final) return `车身中心误差超过 ${final[1]} 或航向误差超过 ${final[2]}°`
  if (/outside configured tolerance/i.test(text)) return '导航停稳后的中心或航向超出本次配置的容差'
  if (/Final centre|precision outside center band/i.test(text)) return '到位误差超过 0.01 mm 或 0.01°'
  if (/^compute_path_(to_pose|through_poses): (205|305)\b/.test(text))
    return '规划器无法从起点出发。请先检查起点净距。Smac Hybrid 在第一步无路可走时也会返回此码，靠站后请检查是否已退站。'
  if (/^compute_path_(to_pose|through_poses): (206|306)\b/.test(text))
    return '规划器判定目标被占用。请核对目标朝向、外扩后包络和全局代价地图。'
  if (/^compute_path_through_poses: 307\b/.test(text) || /^(compute_path_to_pose|navigate_to_pose): 207\b/.test(text))
    return '全局规划达到搜索上限（207）。Smac 也会在迭代次数耗尽时报此错误。请核对进场方向和转弯空间。'
  if (/^compute_path_through_poses: 308\b/.test(text) || /^(compute_path_to_pose|navigate_to_pose): 208\b/.test(text))
    return '规划器未找到有效路径（208）。可用键盘试驾核对车身包络和转弯空间。'
  return /^(follow_path|navigate_to_pose): 105 /.test(text)
    ? '跟踪无进展（105）'
    : /^(follow_path|navigate_to_pose): 104 /.test(text)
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
  precisionSlot,
  onPrecisionLock,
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
  precisionSlot?: HTMLElement | null
  onPrecisionLock?: (locked: boolean) => void
  memberIndex?: number
  scope?: 'one' | 'fleet'
  setScope?: (scope: 'one' | 'fleet') => void
  previewResult?: ReturnType<typeof useNavigationPreview>
  configPanel?: ReactNode
}) {
  const staticClearance = Math.max(0, source.static_clearance_m ?? template.clearance)
  const [stress, setStress] = useState(false)
  const [tab, openTab] = useState('检查与结果')
  const [expanded, expand] = useState(false)
  const [manual, setManual] = useState(false)
  const [sampling, setSampling] = useState(false)
  const [dockSize, resizeDock] = useState(34)
  const fleet = source.mode === 'fleet' ? source.fleet_plan : null
  const isolated = useMemo(() => isolatedJob(source, memberIndex), [source, memberIndex])
  const canIsolate = !!isolated
  const d = scope === 'one' && isolated ? isolated : source
  const singleRun = d !== source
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
      preview ? 120 : 0,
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
    [history, list] = useState<HistoryItem[]>([]),
    [snapshot, showSnapshot] = useState<Job>(),
    [past, view] = useState(''),
    [error, warn] = useState(''),
    [busy, wait] = useState(false),
    [replayData, plot] = useState<{ trace: Trace; playback?: FleetReplay }>()
  const { trace, playback } = replayData ?? {}
  const active = job?.state === 'running' || job?.state === 'stopping'
  const panel = useRef<HTMLDivElement>(null)
  const replayRequest = useRef(0)
  const records = history.filter(j => !!j.project_key === projectMode)
  const currentJob = job?.spec && !!job.project === projectMode && (!projectMode || job.project?.key === map?.key)
    ? job : undefined
  const selected = records.find(j => j.id === past) ??
    (!currentJob && projectMode && map ? records.find(j => j.project_key === map.key) : undefined)
  const snapshotId = selected?.id
  const shown = snapshotId ? (snapshot?.id === snapshotId ? snapshot : undefined) : currentJob
  useEffect(() => {
    if (!visible || !snapshotId || snapshot?.id === snapshotId) return
    const request = new AbortController()
    readSnapshot(snapshotId, request.signal)
      .then(item => {
        if (!request.signal.aborted) showSnapshot(item)
      })
      .catch(e => {
        if (!request.signal.aborted) {
          warn(message(e))
          view('')
          list(items => items.filter(item => item.id !== snapshotId))
        }
      })
    return () => request.abort()
  }, [visible, snapshotId, snapshot?.id])
  useEffect(() => {
    replayRequest.current++
    plot(undefined)
  }, [shown?.id])
  const loadedJob = useRef({ state: '', id: '' })
  useEffect(() => {
    if (!visible || busy) return
    const c = new AbortController()
    let timer = 0
    let { state: lastState, id: lastId } = loadedJob.current
    let cachedPlan: { version: string; points: Line } | undefined
    async function poll() {
      const started = performance.now()
      try {
        const light = await api<{ state: string; id?: string; live?: Live; planned?: number }>(
          cachedPlan ? 'planar/live?plan_version=' + cachedPlan.version : 'planar/live',
          undefined,
          c.signal,
        )
        if (c.signal.aborted) return
        const running = light.state === 'running' || light.state === 'stopping'
        if (light.id !== lastId && running) clearLive()
        if (light.live?.plan_version) {
          if (light.live.plan) cachedPlan = { version: light.live.plan_version, points: light.live.plan }
          else if (light.live.plan_version === cachedPlan?.version) light.live.plan = cachedPlan.points
          else { cachedPlan = undefined; return }
        }
        if (running) pushLive(light.live)
        else if (light.state === 'idle') clearLive()
        else if (light.state !== 'finished') pushLive(undefined)
        if (light.state !== lastState || (light.id ?? '') !== lastId) {
          const full = await api<Job | { state: 'idle' }>('planar', undefined, c.signal)
          if (c.signal.aborted) return
          set('spec' in full ? full : undefined)
          if ('spec' in full && running) pushLive(full.live)
          if ('spec' in full && full.state === 'finished') {
            // Restore the recorded paths, including positions skipped by browser polling.
            // Separate the two traces so a correction never looks like Nav2 travel.
            const end = full.live
            if (end?.members && full.project?.members && full.rows.length) {
              // One trace response contains every car, including corrections missed by live polling.
              const record = await api<Trace>(`planar/trace/${full.id}/0`, undefined, c.signal).catch(() => undefined)
              if (c.signal.aborted) return
              const members = end.members.map((member, i) => {
                const peer = record?.members?.[i]
                const track = peer && fleetTrack(peer)
                const previous = liveNow?.members?.[i]
                const xy = track?.path ?? previous?.xy ?? []
                const fineTrail = track?.correction ?? previous?.fineTrail ?? []
                const final = full.rows[i]?.precision?.final_base ?? peer?.precision?.final_base
                if (final) appendPoint(fineTrail, [final[0], final[1]])
                else if (!track) appendPoint(fineTrail.length ? fineTrail : xy, livePoint(member))
                return { ...member, xy, fineTrail, yaw: final?.[2] ?? track?.samples.at(-1)?.[3] ?? member.yaw }
              })
              liveNow = { ...end, members }
            } else if (end && !end.members && full.project && full.rows.length) {
              const i = full.rows.length - 1
              const record = await api<Trace>(`planar/trace/${full.id}/${i}`, undefined, c.signal).catch(() => undefined)
              if (c.signal.aborted) return
              const fine = full.rows[i].precision
              const last = record?.departure?.final_base ?? fine?.final_base
              const [x, y, yaw] = last ?? record?.samples.at(-1)?.slice(1, 4) ?? [end.x, end.y, end.yaw]
              const xy = record?.samples.map((s) => [s[1], s[2]]) ?? liveNow?.xy ?? []
              const fineTrail = afterNavigation(record).map((s) => [s[0], s[1]])
              if (last) fineTrail.push(last.slice(0, 2))
              liveNow = { ...end, x, y, yaw: yaw ?? end.yaw, xy, fineTrail, plan: record?.plan ?? end.plan,
                center_error_m: fine?.center_error_m ?? end.center_error_m,
                yaw_error_rad: fine?.yaw_error_rad ?? end.yaw_error_rad }
            }
            pushLive(undefined)
          }
          // Commit only after loading the corresponding summary. A failed
          // request must retry even if the lightweight status stays the same.
          lastState = full.state
          lastId = 'spec' in full ? full.id : ''
          loadedJob.current = { state: lastState, id: lastId }
        }
      } catch (e) {
        if (!c.signal.aborted) warn(message(e))
      } finally {
        if (!c.signal.aborted) {
          const elapsed = performance.now() - started
          const moving = lastState === 'running' || lastState === 'stopping'
          timer = window.setTimeout(poll, moving ? Math.max(0, 1000 / 60 - elapsed) : 2000)
        }
      }
    }
    void poll()
    return () => {
      c.abort()
      clearTimeout(timer)
    }
  }, [busy, visible])
  const loadedHistory = useRef<string | undefined>(undefined)
  useEffect(() => {
    const key = job?.id ?? ''
    if (active) loadedHistory.current = undefined
    if (!visible || active || loadedHistory.current === key) return
    const c = new AbortController()
    api<HistoryItem[]>('planar/history?compact=true', undefined, c.signal)
      .then(items => {
        if (c.signal.aborted) return
        loadedHistory.current = key
        list(items)
      })
      .catch(e => { if (!c.signal.aborted) warn(message(e)) })
    return () => c.abort()
  }, [active, job?.id, visible])
  async function run(stop: boolean) {
    replayRequest.current++
    loadedJob.current = { state: '', id: '' }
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
  const acceptedCount = shown?.rows.filter(r => accepted(r, shown.project)).length ?? 0
  const resultFailed = !!shown && (acceptedCount < shown.rows.length ||
    (shown.state === 'finished' && acceptedCount !== shown.planned))
  const priorOnly = !!shown?.project && shown.rows.some(r => !r.failures.length && r.acceptance?.version !== 1)
  const comparisonOnly = !!shown?.project && shown.rows.length === 1 && shown.rows[0].point_comparison_passed && !shown.rows[0].acceptance?.point_profile && !acceptedCount
  const loadingPast = !!past && !!snapshotId && !shown
  const routeMap = loadingPast ? undefined : shown?.project ?? map
  const historical = loadingPast || (!!shown?.project && (!!past || shown.project.key !== map?.key))
  const review = previewResult?.data?.review
  const warnings = previewResult?.data?.safety?.warnings ?? []
  const alerts = review ? warnings.length + review.changes.length + Object.keys(review.inactive).length : 0
  const inputError = (fresh && preview?.error) || previewResult?.error
  const preflight = map?.preflight ?? []
  const preflightErrors = preflight.filter((item) => item.status === 'error')
  const preflightWarnings = preflight.filter((item) => item.status === 'warning')
  const ready = !!map && !inputError && !preflightErrors.length && !!previewResult?.data
  const legPrecision = routeMap?.stops.map((_, i) => routeMap.precision_stop ??
    (!!routeMap.station_flags?.[i] || !!routeMap.entries?.[i])) ?? []
  const wholeFleet = historical ? !!routeMap?.members : !!fleet && !singleRun
  const mixedPrecision = !wholeFleet && legPrecision.includes(true) && legPrecision.includes(false)
  const precisionOn = wholeFleet
    ? routeMap?.precision_stop ?? routeMap?.members?.[0]?.precision_stop ?? (!historical && !!fleet?.precision_stop)
    : historical ? (routeMap?.precision_stop ?? shown?.spec.precision ?? legPrecision.some(Boolean))
      : (d.precision_stop ?? routeMap?.precision_stop ?? legPrecision.some(Boolean))
  const precisionText = mixedPrecision ? '分段' : precisionOn ? '开启' : '关闭'
  // The inspector belongs to the current draft, even when a different run is open.
  const switchOn = fleet ? !!fleet.precision_stop : precisionOn
  const switchLabel = fleet ? '全队精停' : '到站精停'
  const precisionLocked = Boolean(active || busy || historical || sampling || singleRun)
  useEffect(() => onPrecisionLock?.(precisionLocked), [onPrecisionLock, precisionLocked])
  const precisionReason = historical ? '历史回放为只读快照' : precisionLocked ? '正在运行' :
    wholeFleet ? '仅影响全队预演。每辆车在获准的路线上独立接管、精停并停稳，然后释放预约。' :
    '开启后，导航停稳再低速对正。机台工位和自由点巡回会检查切入和退站空间。'
  const activeRows = shown?.rows.length ?? 0
  const directionBlocked = !active && shown?.rows.some(r => r.direction_audit?.violation)
  const runStatus = active
    ? `运行中 · ${activeRows}/${shown?.planned ?? '—'} ${wholeFleet ? '辆' : '段'}`
    : historical
      ? ''
      : !map && !inputError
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
                  : directionBlocked ? '单向区拦截' : shown?.state === 'finished' ? (priorOnly ? '历史未复核' : resultFailed ? '上次未通过' : '上次通过') : '已就绪'
  const runStatusTone = active
    ? 'running'
    : historical
      ? 'idle'
      : !map || inputError || previewResult?.error || !previewResult?.data || preflightErrors.length || busy || directionBlocked || resultFailed
        ? 'wait'
        : 'ready'
  const activeModel = routeMap?.model ?? shown?.spec.model ?? model
  const activeController =
    routeMap?.settings?.navigation.controller ?? shown?.spec.controller ?? d.controller
  const activeTuning = routeMap?.settings?.nav_tuning
  const activeTerminal =
    routeMap?.terminal ||
    Number(routeMap?.settings?.controllers?.FollowPath?.terminal_range ?? 0) > 0 ||
    terminalOn(activeController, activeTuning)
  const activeDocking = dockingLabel(activeModel, activeController, activeTerminal, activeTuning)
  const runHeader = (
    <div ref={panel} className="runHeader">
      {projectMode && d.mode === 'single' && !historical && !active && <button type="button" disabled={busy || sampling || d.missing_start} title={d.missing_start ? '请先在场景中放置起点' : '只检查尺寸、车身包络与静态净距'} onClick={() => setManual(true)}>键盘试驾</button>}
      {visible && projectMode && !fleet && d.mode === 'single' && !historical && !active && !d.route && (d.single_goal || !d.stops?.length) &&
        <RandomGoal draft={d} edit={edit} busy={busy} sampling={sampling} setSampling={setSampling} />}
      {manual && visible && !active && <ManualDrive draft={d} close={() => setManual(false)} />}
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
      {precisionSlot && !singleRun && (fleet ? supportsFleetPrecision(source) : !wholeFleet) && createPortal(
        <label className={`runPrecision${switchOn ? ' is-on' : ''}`} title={precisionReason}>
          <span>{switchLabel}</span>
          <input type="checkbox" aria-label={switchLabel} checked={switchOn} disabled={precisionLocked}
            ref={node => { if (node) node.indeterminate = !fleet && mixedPrecision }}
            onChange={e => {
              const enabled = e.target.checked
              if (fleet) edit({ fleet_plan: { ...fleet, precision_stop: enabled } })
              else edit({ precision_stop: enabled, hybrid_approach: null,
                ...(enabled ? { link_grid_goal: false } : { align_before_goal: false, straighten_pivot: false, entry_mm: null }) })
              view('')
              plot(undefined)
            }} />
          <em>{fleet ? (switchOn ? '开启' : '关闭') : precisionText}</em>
        </label>, precisionSlot)}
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
                ? `按当前策略（${precisionText}${wholeFleet ? '全队精停' : '到站精停'}）启动项目预演`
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
    (r) => r.plugins_matched !== false && (r.readback_status ?? r.navigation_readback?.status) === 'matched',
  ).length
  const outcome =
    shown?.state === 'finished'
      ? priorOnly ? '历史未复核' : comparisonOnly ? '仅对照达标'
        : rows.length === shown.planned && !resultFailed ? '通过' : '未通过'
      : shown && names[shown.state]
  const modelNav = routeMap?.settings?.navigation
  const isWaiting = (r: Job['rows'][number], i: number) =>
    !!shown?.project?.members?.[i] &&
    !r.navigation_passed && !r.traffic?.length && !r.routes?.some(route => route.granted_s != null) &&
    (!!r.routes?.length || r.failures.some((f) => f.startsWith('Fleet stopped:') || f.startsWith('Traffic reservation timeout')))
  const measurement = (r: ResultRow, i: number) => {
    if (isWaiting(r, i) || noPlannedPath(r) || r.direction_audit?.violation?.stage === 'plan') return
    if (r.precision?.center_error_m != null) return r.precision
    const member = shown?.project?.members?.[i]
    // An interrupted correction has no measured final pose. Keep the handoff in diagnostics.
    if (member && (member.precision_stop ?? precisionOn) && r.navigation_passed) return
    return r.navigation_to_gate ? r.destination_at_handoff : r.navigation_outcome
  }
  const measured = rows.map(measurement)
  const positions = measured.flatMap((m) => (m?.center_error_m == null ? [] : [m.center_error_m * 1000]))
  const angles = measured.flatMap((m) =>
    m?.yaw_error_rad == null ? [] : [(Math.abs(m.yaw_error_rad) * 180) / Math.PI],
  )
  const direction = trace ? trace.direction_audit : !active ? rows.at(-1)?.direction_audit : undefined
  const violation = direction?.violation
  const firstFailure = rows
    .flatMap((r) => r.failures)
    .find((f) => !f.startsWith('Fleet stopped:') && f !== 'Navigation success not confirmed')
  async function replay(index: number) {
    if (!shown) return
    const token = ++replayRequest.current
    try {
      const data = await api<Trace>(`planar/trace/${shown.id}/${index}`)
      if (token !== replayRequest.current) return
      const playback = data.members ? fleetReplay(data.members, index) : undefined
      const count = playback?.times.length ?? (data.samples.length + afterNavigation(data).length)
      seek(Math.max(0, count - 1))
      plot({ trace: data, playback })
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
                  audit={direction}
                  liveJob={!historical && !trace && job?.project?.key === routeMap.key ? job?.id : undefined}
                  running={active}
                  map={routeMap}
                  draft={d}
                  current={!historical}
                  flat={flat}
                  toggle={toggleFlat!}
                  trace={trace}
                  playback={playback}
                  frame={frame}
                  clearance={staticClearance}
                />
                {violation && <div role="alert" className="directionViolation">
                  <b>单向区 {violation.zone} · {violation.stage === 'plan' ? '规划逆向，未跟踪' : '车身中心逆向，已中止'}</b>
                  <span>违规起点 ({violation.xy.map(v => v.toFixed(3)).join(', ')}) m · {violation.stage === 'plan' ? '规划' : '实际'}逆向 {(violation.against_m * 1000).toFixed(2)} mm</span>
                </div>}
                {playback && <FleetReplayStatus playback={playback} frame={frame} />}
                {!trace && !historical && job?.project?.key === routeMap.key && <LiveStatus />}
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
      <div className={projectMode ? 'navDock' : undefined} data-expanded={expanded || undefined}
        style={projectMode && !expanded ? { height: `${dockSize}%` } : undefined}>
        {projectMode && (
          <div className="dockBar">
            {!expanded && <div className="dockDivider" role="separator" aria-label="调整结果区高度"
              aria-orientation="horizontal" aria-valuemin={20} aria-valuemax={70} aria-valuenow={dockSize}
              aria-valuetext={`结果区占 ${dockSize}%`} tabIndex={0} title="拖动或按上下方向键调整高度，双击还原"
              onDoubleClick={() => resizeDock(34)}
              onPointerDown={e => e.currentTarget.setPointerCapture(e.pointerId)}
              onPointerMove={e => {
                if (!e.currentTarget.hasPointerCapture(e.pointerId)) return
                const box = e.currentTarget.closest('.runCanvas')?.getBoundingClientRect()
                if (box) resizeDock(Math.max(20, Math.min(70, Math.round((box.bottom - e.clientY) / box.height * 100))))
              }}
              onKeyDown={e => {
                if (!['ArrowUp', 'ArrowDown', 'Home', 'End'].includes(e.key)) return
                e.preventDefault()
                resizeDock(e.key === 'Home' ? 20 : e.key === 'End' ? 70 : Math.min(70, Math.max(20, dockSize + (e.key === 'ArrowUp' ? 5 : -5))))
              }} />}
            {['检查与结果', '任务路线', '参数核对', '历史记录', '回放'].map((label) => {
              const unavailable = label === '回放' && !trace && rows.length === 0
              return (
                <button
                  key={label}
                  aria-pressed={tab === label}
                  disabled={unavailable}
                  title={
                    unavailable
                      ? '当前没有可回放的轨迹'
                      : label === '回放' && !trace
                        ? '载入最近一段轨迹并回放'
                        : undefined
                  }
                  onClick={() => {
                    if (label === '回放') {
                      if (trace) {
                        openTab('回放')
                      } else if (rows.length > 0) {
                        void replay(0)
                      }
                      return
                    }
                    if (tab === label) return
                    replayRequest.current++
                    if (tab === '回放') plot(undefined)
                    openTab(label)
                  }}
                >
                  {label}
                  {label === '参数核对' && alerts > 0 && <b>{alerts}</b>}
                </button>
              )
            })}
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
            <Replay
              frame={frame}
              seek={seek}
              trace={trace}
              playback={playback}
              map={routeMap}
              clearance={staticClearance}
              onClose={() => plot(undefined)}
            />
          )}
          {projectMode && historical && tab !== '回放' && (
            <p className="pastNotice">
              {loadingPast ? '正在载入历史批次' : '历史回放'} · {(snapshotId ?? shown?.id)?.slice(0, 8)}
              {shown?.project && shown.project.key !== map?.key && ' · 与当前草稿不同'}。右侧只编辑当前车辆。
            </p>
          )}
          {projectMode && routeMap?.local_grid_risk && !historical && <div className="runEntryNote">
            局部栅格已手动设为 {Math.round(routeMap.local_grid_risk.cell_m * 1000)} mm，比地图粗。清除局部代价地图中的覆盖值可恢复跟随地图。
          </div>}
          {projectMode &&
            tab === '任务路线' &&
            (routeMap ? (
              <>
                {routeMap.members ? (
                  <>
                    <p>
                      全队精停{precisionText} · {arrivalLabel(routeMap)}。
                      {precisionOn && '各车导航达标后独立精停。'}
                      各车按实际规划路线申请通行，获准后出发。联合避碰持续检查车辆间距和制动空间。
                    </p>
                    {routeMap.auto_channel && <p className="checkCaption">
                      自动通道预约 · {routeMap.auto_channel.cycles.length
                        ? `检测到 ${routeMap.auto_channel.cycles.length} 个等待环。依次退让，停稳后放行，按相反顺序恢复。`
                        : '收到各车实际规划路径后确定通行顺序。'}
                      统一运行结果须在正式验收判据下复核。
                    </p>}
                    {Object.entries(routeMap.reservations ?? {}).map(
                      ([id, rule]) =>
                        rule.after.length > 0 && (
                          <small key={id}>
                            预设顺序 · {carLabel(id)} {rule.bay_after?.length
                              ? `等${rule.bay_after.map(t => carLabel(t.split(':')[0])).join('、')}在退让位停稳后，` : ''}
                            {rule.bay && `前往退让位 (${rule.bay.slice(0, 2).join(', ')})，`}
                            等待{' '}
                            {rule.after
                              .map((t) => {
                                const [peer, event] = t.split(':')
                                return (
                                  carLabel(peer) +
                                  (event === 'clear' ? ' 在退让位停稳' : ' 到达终点并释放预约')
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
                        {dockingLabel(m.model, m.controller, !!m.terminal)} · Nav2 参考点 ≤ {m.goal_mm} mm
                        {m.goal_yaw_rad != null && ` / ${+(m.goal_yaw_rad * 180 / Math.PI).toFixed(6)}°`}
                        {' · '}精停{(m.precision_stop ?? precisionOn) ? '开启' : '关闭'}
                        <p>
                          起点 {poseText(m.start)} → 终点 {poseText(routeMap.stops[i][1])}
                        </p>
                        {rows[i] && <FleetTraffic row={rows[i]} />}
                      </div>
                    ))}
                  </>
                ) : (
                  <>
                    <div className="routeHead">
                      <div className="routeHeadTitle">
                        <span className="routeChassisBadge">{chassis[routeMap.model] ?? routeMap.model}</span>
                        <strong>
                          {routeMap.settings
                            ? `${plannerLabel(routeMap.settings.navigation.planner, routeMap.model, routeMap.settings.navigation.controller)} / ${controllerLabel(routeMap.settings.navigation.controller)}`
                            : '项目策略'}
                        </strong>
                        {activeTerminal && <small>精确对接 · {activeDocking}</small>}
                      </div>
                      <div className="routeHeadMeta">
                        <span title="Nav2 控制器结束导航的门槛（按底盘参考点）；最终验收按车身中心另行核对">
                          {handoffLabel(routeMap)}
                        </span>
                        <span data-on={precisionOn || undefined}>到站精停 {precisionText}</span>
                        {routeMap?.link_grid_goal && <span data-on>平台补线 · Smac 2D</span>}
                        {routeMap?.controller_turn && <span data-on>平台选择进场朝向 · Graceful 原地转向</span>}
                      </div>
                    </div>
                    <div
                      className="strategyChain"
                      data-segments={activeTerminal ? 3 : 2}
                      aria-label="策略链路"
                    >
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
                      {activeTerminal && (
                        <>
                          <i>→</i>
                          <span data-on>
                            <small>精确对接</small>
                            <b>{activeDocking}</b>
                          </span>
                        </>
                      )}
                    </div>
                    <div className="routeLegs" aria-label="路线">
                      <span className="routeLegsTitle">路线</span>
                      <span className="runStop">
                        <small>起点</small>
                        <b>{poseText(routeMap.start)}</b>
                      </span>
                      {routeMap.stops.map(([name, pose], i) => (
                        <span className="runStopWrap" key={i}>
                          <i aria-hidden="true">→</i>
                          <span className="runStop">
                            <small>{name}{mixedPrecision && (legPrecision[i] ? ' · 精停' : ' · 直达')}</small>
                            <b>{poseText(pose)}</b>
                          </span>
                        </span>
                      ))}
                    </div>
                    {routeMap.study && (
                      <details className="routeStudy">
                        <summary>
                          运行参数 · {routeMap.study.controller.v_linear_max} m/s · {routeMap.study.hz} Hz ·
                          不横移
                        </summary>
                        <p>
                          原生 Nav2 控制器。在规划路径末段长度足够时，补一个距终点{' '}
                          {+(routeMap.study.sample_gap_m * 1000).toFixed(6)} mm
                          的采样点，保持目标不变。{precisionOn ? '导航达标后再单独验收精停。' : '不追加精停。'}仅二维理想里程计实验。
                        </p>
                        <pre>{JSON.stringify({ ...routeMap.settings, ...routeMap.study }, null, 2)}</pre>
                      </details>
                    )}
                  </>
                )}
                {routeMap.initial_turn_conflicts && <p className="runEntryNote">
                  起点原地转向受限。按 1° 间隔检查左右各 10°，
                  {[routeMap.initial_turn_conflicts.clockwise && `顺时针 ${routeMap.initial_turn_conflicts.clockwise}°`,
                    routeMap.initial_turn_conflicts.counterclockwise && `逆时针 ${routeMap.initial_turn_conflicts.counterclockwise}°`]
                    .filter(Boolean).join('、')} 时检测到静态净距不足。可用键盘试驾检查沿当前车头方向驶离的空间。
                </p>}
                {routeMap.hybrid_approach === 'handoff' && <p className="runEntryNote">导航请求交接容差为 15 mm / 1.43°，实际路径末端阈值见参数核对。近点接管另验，最终按原目标验收。</p>}
                {routeMap.point_alignment === 'clear' && <p className="runEntryNote">目标处有整圈转向空间，直接导航至目标。</p>}
                {routeMap.point_alignment === 'unavailable' && <p className="runEntryNote">未找到符合净距的轴向接管点，仍导航至原目标。请留意末段转向空间。</p>}
                {routeMap.entries?.map((e, i) => !e ? null : e.strategy === 'corridor-v1' || e.strategy === 'turn-v1' ? (
                  <p className="runEntryNote" key={i}>
                    {e.strategy === 'turn-v1' ? '按可转角度进场' : '通道进场'} · 以 {(e.gate[2]*180/Math.PI).toFixed(1)}° 朝向规划至橙色接管点，
                    可直行净空 {Math.round((e.span_m ?? 0)*1000)} mm。平台精停再对正原目标，按原目标验收。
                  </p>
                ) : e.strategy === 'point_axis' ? (
                  <p className="runEntryNote" key={i}>
                    {routeMap.point_alignment?.startsWith('auto-axis-') ? '终点净距余量小于交接范围' : '提前对正'} · 橙色接管点距目标 {Math.round(Math.abs(e.back_m) * 1000)} mm，沿目标方向{e.back_m < 0 ? '倒车' : '前进'}入位。
                    入位使用理想位姿与静态净距检查，最终按原目标验收。
                  </p>
                ) : (
                  <p className="runEntryNote" key={i}>
                    {routeMap.stops[i][0]} · 期望后退 {e.preferred_mm} mm → 接管点纵向{' '}
                    {Math.round(e.back_m * 1000)} mm · 横移 {Math.round(e.lateral_m * 1000)}{' '}
                    mm。橙色标记为接管中心，{routeMap?.continuous ? '连续任务在中间站包含退站、转向和离开。' : '预演至切入停稳，不含退出。'}
                  </p>
                ))}
                {projectMode && (
                  <details className="runLimits" open>
                    <summary>仿真假设与扰动{(historical ? routeMap?.disturbance : stress) || routeMap?.drive_rise_ms ? ' · 已开启' : ''}</summary>
                    <p>
                      占据地图与理想定位。导航阶段按 Nav2 停止判据核对底盘参考点。
                      {routeMap.members ? '开启全队精停后，部分组合的导航交接容差会变化。各车最终验收标准保持不变。' : <>
                        最终按{arrivalLabel(routeMap)} 验收，连续停稳至少 0.5 秒。
                        {precisionOn ? '导航停稳后追加低速对正并验收。' : '导航停稳后直接验收。'}
                      </>}
                    </p>
                    {((historical && !!routeMap?.drive_rise_ms) || (!historical && source.mode === 'single')) && <>
                      <label>导航驱动建速时间常数
                        <select disabled={active || busy || historical}
                          value={historical ? routeMap?.drive_rise_ms ?? 0 : d.drive_rise_ms ?? 0}
                          onChange={e => { edit({ drive_rise_ms: Number(e.target.value) }); view(''); plot(undefined) }}>
                          {[...new Set([0, 40, 80, 150, 250, (historical ? routeMap : d)?.drive_rise_ms ?? 0])].map(ms =>
                            <option key={ms} value={ms}>{ms ? `${ms} ms` : '关闭'}</option>)}
                        </select>
                      </label>
                      <p>只模拟导航阶段驱动指令上升变慢，制动和停车指令不延迟。定位仍为真值，追加精停和退站保持原模型。</p>
                    </>}
                    {projectMode && (
                      <label>
                        <input
                          type="checkbox"
                          disabled={active || busy || historical}
                          checked={historical ? !!routeMap?.disturbance : stress}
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
                        {h.disturbance ? '压力 · ' : ''}
                        {h.id.slice(0, 8)} ·{' '}
                        {h.fleet
                          ? `${h.planned} 辆车`
                          : `${chassis[h.model] ?? h.model} / ${controllerLabel(h.controller)}`}{' '}
                        · 轨迹 {h.count}/{h.planned}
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
                        {routeMap?.members
                          ? `实际路线预约 · 联合避碰 · ${precisionOn ? '各车独立精停后释放预约' : '各车导航直达'}`
                          : routeMap?.point_alignment?.startsWith('auto-axis-') && routeMap.entries?.[0]
                            ? `接管点距目标 ${Math.round(routeMap.entries[0].back_m * 1000)} mm · 对正后直行入位`
                          : activeTerminal
                            ? `精确对接 · ${activeDocking}`
                            : precisionOn && routeMap
                              ? handoffLabel(routeMap) + ' · ' + arrivalLabel(routeMap)
                              : routeMap
                                ? `${precisionOn ? '' : '导航直达，精停关闭 · '}${handoffLabel(routeMap)}${routeMap.arrival_profile ? '。' + arrivalLabel(routeMap) + '。' : ''}`
                                : activeController === 'graceful' ? 'Graceful · 末段按需采样' : '导航直达'}
                      </small>
                    </div>
                    <span className={`runModeChip${precisionOn ? ' on' : ''}`}>
                      {wholeFleet ? '全队精停' : '到站精停'} {precisionText}
                    </span>
                    <button type="button" onClick={() => openTab('参数核对')}>
                      核对参数 →
                    </button>
                  </div>
                  {!historical && !singleRun && template.site && fleet && supportsFleetPrecision(source) && !fleet.standby && (
                    <p className="checkCaption">
                      <label>
                        <input type="checkbox" checked={fleet.auto} disabled={precisionLocked}
                          onChange={e => {
                            edit({ fleet_plan: { ...fleet, auto: e.target.checked } })
                            view('')
                            plot(undefined)
                          }} /> 自动通道预约
                      </label>
                      {fleet.auto
                        ? ' · 与车队设置同步。互锁时使用已配置的退让位，放行顺序见「任务路线」。二维预演不可正式签收。'
                        : ' · 与「场景与任务」中的「自动分析通道」同步。'}
                    </p>
                  )}
                  {historical && routeMap?.auto_channel && <p className="checkCaption">自动通道预约 · 二维预演不可正式签收。</p>}
                  {!historical && preflight.length > 0 && (preflightErrors.length > 0 || preflightWarnings.length > 0) && (
                    <div className="preflightBox" data-tone={preflightErrors.length ? 'error' : 'warning'} role="status">
                      {[...preflightErrors, ...preflightWarnings].map((item) => (
                        <p key={`${item.label}-${item.status}`}>{item.message}</p>
                      ))}
                    </div>
                  )}
                  {precisionOn && routeMap?.near_handoff_mm && <p className="checkCaption">
                    优先由 Nav2 到位。末段距导航目标 {routeMap.near_handoff_mm} mm 内低速且进展不足时，平台可在跟踪失败前申请接管。确认停稳、净距和修正路径后才启动精停，仍按原终点验收。
                  </p>}
                  {!!routeMap?.direction_checks?.length && <p className="checkCaption">
                    单车方向检查 · {routeMap.direction_checks.map((z, i) => `区 ${i+1} ${directionLabel(z)}`).join(' · ')} · {routeMap.direction_detour ? '规划逆向时尝试绕行' : '逆向中止，不自动绕行'}
                    {direction?.original_violation && <span> · 原路径在区 {direction.original_violation.zone} 逆向，已试 {direction.attempts?.length ?? 0} 条绕行路径，{direction.rerouted ? '已采用合法绕行路径' : '未找到合法绕行路径'}</span>}
                    {direction && !direction.failure && <span> · 规划 {direction.samples.plan} 点 / 车身中心 {direction.samples.motion} 点</span>}
                  </p>}
                  {!historical && inputError && <RunAlert text={inputError} />}
                  {active && job?.project?.key !== map?.key && (
                    <p role="alert">另一个配置正在运行，当前项目尚未启动。</p>
                  )}
                  {shown?.error && <RunAlert text={shown.error} />}
                  {!wholeFleet && rows.length === 1 && measured[0] && rows[0].navigation_outcome && !active && (
                    <ArrivalSummary row={rows[0]} precision={precisionOn} />
                  )}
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
                        <div data-tone={inputError ? 'warn' : active ? 'run' : undefined}>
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
                              ? `> ${routeMap.static_clearance_m * 1000} mm`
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
                    <div
                      data-tone={
                        resultFailed || !!shown?.error
                          ? 'fail'
                          : rows.length || shown
                            ? 'pass'
                            : undefined
                      }
                    >
                      <span>平台验收</span>
                      <strong data-failed={resultFailed || !!shown?.error || undefined}>
                        {outcome || '未运行'}
                      </strong>
                    </div>
                  </div>
                  {firstFailure && <p role="alert">{failureHint(firstFailure)}{directionBlocked ? '' : rows.length === 1 && noPlannedPath(rows[0])
                    ? ' · 未生成路径，未测量停车误差' : ' · 失败时显示末帧误差'}
                  {precisionOn && rows.length === 1 && rows[0].precision?.passed == null && ' · 追加精停未启动'}</p>}
                  {shown?.project && !shown.error && !firstFailure && (
                    <p className="checkCaption">
                      {shown.state === 'finished' &&
                        `${historical ? '批次' : '最近记录'} ${shown.id.slice(0, 8)} · `}
                      {shown.project.members
                        ? `全队 · ${shown.planned} 辆车`
                        : `${plannerLabel(shown.spec.planner, shown.spec.model, shown.spec.controller)} / ${controllerLabel(shown.spec.controller)}`}{' '}
                      · 轨迹 {rows.length}/{shown.planned} · {priorOnly ? '历史未复核' : `通过 ${acceptedCount}/${shown.planned}`}
                      {shown.project.disturbance && ' · 雷达压力测试'}
                      {shown.project.study &&
                        ` · 已补采样 ${rows.filter((r) => r.final_segment_sampled).length}/${rows.length} 段`}
                    </p>
                  )}
                  {!shown && !inputError && (
                    <p className="checkCaption">
                      {singleRun ? `仅车 ${memberIndex + 1} · ` : ''}
                      {routeMap?.members
                        ? `${routeMap.members.length} 辆车 · 共享地图`
                        : modelNav &&
                          `${plannerLabel(modelNav.planner, routeMap!.model, modelNav.controller)} / ${controllerLabel(modelNav.controller)}`}{' '}
                      {!routeMap?.members && activeTerminal && `· 精确对接 ${activeDocking}`} · {arrivalLabel(routeMap)}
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
                                (priorOnly ? ' · 历史未复核' : ` · 通过 ${acceptedCount}/${shown.planned}`)}
                            </h3>
                            <p>
                              {shown.project?.members
                                ? '多车预演 · 实际路线预约与联合避碰'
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
                          clearance={staticClearance}
                          onClose={() => plot(undefined)}
                        />
                      ) : (
                        !projectMode && <LiveRunMap clearance={staticClearance} />
                      )}
                    </>
                  )}
                  {rows.length > 0 && (
                    <>
                    {projectMode && (
                      <div className="resultsHeader">
                        <div className="resultsTitle">
                          <span className="runResultDot" aria-hidden="true" />
                          <strong>{shown.project?.members ? '多车到位' : '轨迹验收'}</strong>
                          <small>
                            {priorOnly ? '历史未复核' : `${acceptedCount}/${shown.planned} ${shown.project?.members ? '辆' : '段'}通过`} ·
                            {arrivalLabel(shown.project)}
                          </small>
                        </div>
                        <span className={`verdictBadge ${resultFailed ? 'fail' : 'pass'}`}>
                          {outcome || '未运行'}
                        </span>
                      </div>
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
                          const member = shown.project?.members?.[i]
                          const controller = member?.controller ?? shown.spec.controller
                          const planner = member?.planner ?? shown.spec.planner
                          const nmpc = controller === 'nmpc' || r.controller_plugin === 'mrp_terminal::NmpcController'
                          const terminal = nmpc || member?.terminal || (!member && shown.project?.terminal) ||
                            r.controller_plugin?.startsWith('mrp_terminal::') || r.navigation_outcome?.terminal_active
                          const modes = r.steering_modes
                          const waiting = isWaiting(r, i)
                          const measured = measurement(r, i)
                          return (
                            <tr key={i} className={r.failures.length ? 'runFailed' : 'runPassed'}>
                              <td>
                                <button
                                  type="button"
                                  className="runTraceBtn"
                                  title={member ? '同步回放全队，查看本车速度和误差' : '回放该段轨迹（不会重新运行）'}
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
                                    className={accepted(r, shown.project) ? 'verdictBadge pass' : 'verdictBadge fail'}
                                  >
                                    {r.failures.length
                                      ? waiting
                                        ? '等待通行 · 未出发'
                                        : r.direction_audit?.violation?.stage === 'plan' ? '方向拦截 · 未跟踪' : '未通过'
                                      : verdict(r, shown.project)}
                                  </span>
                                  {!r.failures.length && !pointAccepted(r) && r.acceptance?.reason && <small>{r.acceptance.reason}</small>}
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
                                {member && <FleetArrival row={r} enabled={member.precision_stop ?? precisionOn} />}
                                {r.point_stop_comparison && (
                                  <p>连续停稳 0.5 秒后，车身中心误差为 {+(r.point_stop_comparison.center_error_m * 1000).toFixed(5)} mm，航向误差为 {+(r.point_stop_comparison.yaw_error_rad * 180 / Math.PI).toFixed(5)}°。
                                    本次未通过导航容差检查
                                    {r.point_stop_comparison.requested_xy_m != null && r.point_stop_comparison.requested_yaw_rad != null &&
                                      <>（设置为 {+(r.point_stop_comparison.requested_xy_m * 1000).toFixed(5)} mm / {+(r.point_stop_comparison.requested_yaw_rad * 180 / Math.PI).toFixed(5)}°）</>}。
                                  </p>
                                )}
                                {r.blocked_final_turn && (
                                  <small role="note">
                                    末帧原地转向空间不足。保持底盘参考点不动，顺时针转
                                    {r.blocked_final_turn.clockwise_deg.toFixed(1)}°、逆时针转
                                    {r.blocked_final_turn.counterclockwise_deg.toFixed(1)}° 时都检测到
                                    {(r.blocked_final_turn.clearance_m * 1000).toFixed(0)} mm 静态外扩冲突。
                                    可用键盘试驾，尝试在进入窄区前对正车头。
                                  </small>
                                )}
                                {r.precision?.center_error_m != null && r.navigation_outcome && (
                                  <small>
                                    导航结束 · {r.precision.gate_error_m != null ? '中心距接管点' : '车身中心'} {(r.navigation_outcome.center_error_m * 1000).toFixed(5)} mm /{' '}
                                    {((Math.abs(r.navigation_outcome.yaw_error_rad) * 180) / Math.PI).toFixed(
                                      5,
                                    )}
                                    °
                                  </small>
                                )}
                                {r.near_handoff ? <small>
                                  {r.near_handoff.reason === 'overshoot' ? '越过末端后误差持续增大' : '末段低速且进展不足'}，距导航目标 {(r.near_handoff.distance_m*1000).toFixed(1)} mm 时申请接管。
                                  {r.near_handoff.cancel_confirmed ? 'Nav2 已确认取消跟踪。' : '未确认取消跟踪。'}
                                  {r.near_handoff.passed ? '平台接管，单独验收精停结果。' : '接管未通过。'}
                                </small> : !r.navigation_passed && measured && <small>{r.nav2_action_succeeded ? 'Nav2 动作成功，未通过后续验收。' : '导航失败，误差为末帧值。'}</small>}
                                <Diagnostics key={shown.id + '-' + i} failures={r.failures.length}>
                                  {() => <div className="diagBody">
                                    {r.failures.length > 0 && (
                                      <section className="diagGroup diagFail">
                                        <h6>失败原因 · 技术原文</h6>
                                        {r.failures.map((f, k) => (
                                          <code key={k}>{f}</code>
                                        ))}
                                      </section>
                                    )}
                                    <section className="diagGroup">
                                      <h6>位姿验收</h6>
                                      <dl>
                                        <div>
                                          <dt>{!r.navigation_passed && !r.precision?.final_base && measured ? '末帧中心误差' : '最终中心误差'}</dt>
                                          <dd>{measured?.center_error_m == null ? '未测量' : `${(measured.center_error_m * 1000).toFixed(5)} mm`}</dd>
                                        </div>
                                        <div>
                                          <dt>{!r.navigation_passed && !r.precision?.final_base && measured ? '末帧航向误差' : '最终航向误差'}</dt>
                                          <dd>{measured?.yaw_error_rad == null ? '未测量' : `${((Math.abs(measured.yaw_error_rad) * 180) / Math.PI).toFixed(5)}°`}</dd>
                                        </div>
                                        {r.direction_audit?.original_violation && <>
                                          <dt>单向区绕行</dt>
                                          <dd>原路径在区 {r.direction_audit.original_violation.zone} 逆向 · 尝试 {r.direction_audit.attempts?.length ?? 0} 次 · {r.direction_audit.rerouted ? '已改道' : '未采用'}</dd>
                                        </>}
                                        {r.drive_response && <>
                                          <dt>导航驱动建速</dt>
                                          <dd>{r.drive_response.tau_ms} ms · 实际影响 {r.drive_response.affected} / {r.drive_response.steps} 步</dd>
                                        </>}
                                        {r.direction_audit?.violation && (
                                          <div>
                                            <dt>方向拦截</dt>
                                            <dd>区 {r.direction_audit.violation.zone} · {r.direction_audit.violation.stage === 'plan' ? '规划路径，未跟踪' : '车身中心轨迹'} · ({r.direction_audit.violation.xy.map(v => v.toFixed(3)).join(', ')}) m</dd>
                                          </div>
                                        )}
                                        {(measured || (member && r.navigation_passed)) && r.navigation_outcome && (
                                          <div>
                                            <dt>{navigationLabel(r)} · {r.navigation_to_gate || r.precision?.gate_error_m != null ? '中心距接管点' : '车身中心'}</dt>
                                            <dd>
                                              {(r.navigation_outcome.center_error_m * 1000).toFixed(5)} mm /{' '}
                                              {((Math.abs(r.navigation_outcome.yaw_error_rad) * 180) / Math.PI).toFixed(5)}°
                                            </dd>
                                          </div>
                                        )}
                                        {r.precision?.start_distance_m != null && r.precision.peak_distance_m != null && (
                                          <div>
                                            <dt>精停过程 · 中心距最终目标</dt>
                                            <dd>
                                              {r.precision.smooth_approach && '行进中对正 · '}
                                              接管时 {(r.precision.start_distance_m * 1000).toFixed(2)} mm
                                              {' · '}最远 {(r.precision.peak_distance_m * 1000).toFixed(2)} mm
                                              {r.precision.reverse_m != null && r.precision.reverse_m > .00001 &&
                                                ` · 倒行 ${(r.precision.reverse_m * 1000).toFixed(2)} mm`}
                                            </dd>
                                          </div>
                                        )}
                                        {r.precision?.center_error_m != null && (
                                          <div>
                                            <dt>单独精停验收</dt>
                                            <dd>
                                              {(r.precision.center_error_m * 1000).toFixed(5)} mm /{' '}
                                              {((Math.abs(r.precision.yaw_error_rad ?? 0) * 180) / Math.PI).toFixed(5)}°
                                              {r.precision.passed != null && (r.precision.passed ? ' · 达标' : ' · 未达标')}
                                              {r.precision.elapsed_s != null && ` · ${r.precision.elapsed_s.toFixed(2)} s（含停稳）`}
                                            </dd>
                                          </div>
                                        )}
                                        {r.pivot_chord && <div>
                                          <dt>接管点前短折线</dt>
                                          <dd>{r.pivot_chord.length_m == null ? '未拉直' : `平台拉直 · ${(r.pivot_chord.length_m * 1000).toFixed(2)} mm`}</dd>
                                        </div>}
                                        {r.approach_run_in_m != null && <div>
                                          <dt>末段转向空间不足</dt>
                                          <dd>平台调整进场路径 · 沿目标方向直行 {(r.approach_run_in_m * 1000).toFixed(1)} mm · 目标位姿不变</dd>
                                        </div>}
                                        {r.navigation_guard && <div>
                                          <dt>导航制动与转向扫掠</dt>
                                          <dd>检查 {r.navigation_guard.checks} 步
                                            {r.navigation_guard.limited > 0
                                              ? ` · 干预 ${r.navigation_guard.limited} 步，其中制动 ${r.navigation_guard.brakes} 步`
                                              : ' · 未限速'}
                                            {!!r.navigation_guard.held && ` · 保持静止 ${r.navigation_guard.held} 步`}
                                            {!!r.navigation_guard.pivot_steps && ` · 停止平移并保留转向 ${r.navigation_guard.pivot_steps} 步`}
                                            {!!r.navigation_guard.axis_steps && ` · 沿安全方向保留单轴速度 ${r.navigation_guard.axis_steps} 步`}
                                            {r.navigation_guard.blocked && ' · 无安全制动空间，预演中止'}
                                          </dd>
                                        </div>}
                                        {r.controller_turn && <div>
                                          <dt>规划末端朝向 → 控制目标朝向</dt>
                                          <dd>{(r.controller_turn.endpoint[2]*180/Math.PI).toFixed(2)}° → {r.controller_turn.control_yaw_rad == null ? '未发送' : (r.controller_turn.control_yaw_rad*180/Math.PI).toFixed(2)+'°'}</dd>
                                        </div>}
                                        {r.grid_link && <div>
                                          <dt>平台补线 · Smac 2D</dt>
                                          <dd>{r.grid_link.length_m == null ? '未接入跟踪路径' : (r.grid_link.length_m * 1000).toFixed(2) + ' mm'}</dd>
                                        </div>}
                                        {r.planner_endpoint_error_m != null && (
                                          <div>
                                            <dt>原始规划终点 · {r.planner_endpoint_center_error_m == null ? '底盘参考点' : '车身中心'}</dt>
                                            <dd>{(1000 * (r.planner_endpoint_center_error_m ?? r.planner_endpoint_error_m)).toFixed(4)} mm
                                              {r.planner_endpoint_yaw_error_rad != null &&
                                                ` / ${(Math.abs(r.planner_endpoint_yaw_error_rad) * 180 / Math.PI).toFixed(4)}°`}
                                            </dd>
                                          </div>
                                        )}
                                      </dl>
                                    </section>
                                    <section className="diagGroup">
                                      <GridAudit title="局部" values={r.local_costmap_readback} />
                                      <GridAudit title="全局" values={r.global_costmap_readback} />
                                      <small>足迹填充是 Nav2 节点参数，项目静态净距另由完整车体包络检查。</small>
                                      <h6>控制器与参数读回</h6>
                                      {r.longest_step && r.longest_step.gap_ms > 0 && (
                                        <p>最长步进间隔 {r.longest_step.gap_ms.toFixed(1)} ms · 第 {r.longest_step.step} 步 · 线程执行 {r.longest_step.thread_cpu_ms.toFixed(1)} ms
                                          {r.longest_step.runnable_wait_ms != null && <> · 等待 CPU 调度 {r.longest_step.runnable_wait_ms.toFixed(1)} ms</>}
                                          {r.longest_step.stages_ms && <><br />{Object.entries(r.longest_step.stages_ms).map(([key, ms]) =>
                                            `${({motion:'运动积分',live:'画面数据',footprint:'净距检查',odometry:'里程计',scan:'扫描与预判',between_steps:'步间等待与其他回调'} as Record<string,string>)[key] ?? key} ${ms.toFixed(1)} ms`
                                          ).join(' · ')}</>}
                                        </p>
                                      )}
                                      {r.axis_critic && <p>巡航使用平台轨迹评分插件</p>}
                                      {r.straight_plan && <div>
                                        <b>直道巡航 · 路径中间 50% · {r.straight_plan.distance_m.toFixed(2)} m</b>
                                        <p>车头朝前且偏角 ≤ 5° 的里程占比 {(100*r.straight_plan.forward_within_5deg).toFixed(1)}%</p>
                                        {r.straight_plan.against_path_m != null && r.straight_plan.reverse_m != null &&
                                          <p>逆路径方向位移 {r.straight_plan.against_path_m.toFixed(3)} m · 车体倒行里程 {r.straight_plan.reverse_m.toFixed(3)} m</p>}
                                        <p>第 95 百分位 · 车头偏角 {r.straight_plan.heading_p95_deg.toFixed(2)}° · 行进方向偏角 {r.straight_plan.course_p95_deg.toFixed(2)}° · 车身中心横偏 {r.straight_plan.cross_track_p95_mm.toFixed(1)} mm</p>
                                        <small>参照规划直线，统计速度 ≥ 0.05 m/s 的朝向与行进方向。仅作诊断，不改变停车验收。</small>
                                      </div>}
                                      {!!r.speed_limited_steps && <p>弯道或障碍预判限速介入 {r.speed_limited_steps} 个仿真步</p>}
                                      {shown.id && <RuntimeInventory key={shown.id + '-' + i} job={shown.id} index={i} />}
                                      <dl>
                                        <div>
                                          <dt>规划器</dt>
                                          <dd className="diagMono">{r.planner_plugin ?? '未读回'}</dd>
                                        </div>
                                        <div>
                                          <dt>控制器</dt>
                                          <dd className="diagMono">{r.controller_plugin ?? '未读回'}</dd>
                                        </div>
                                        {r.cruise_plugin && (
                                          <div>
                                            <dt>{nmpc ? '备用巡航' : '巡航控制'}</dt>
                                            <dd className="diagMono">{r.cruise_plugin}</dd>
                                          </div>
                                        )}
                                        {r.maneuver_plugin && (
                                          <div>
                                            <dt>Maneuver</dt>
                                            <dd className="diagMono">{r.maneuver_plugin}</dd>
                                          </div>
                                        )}
                                        <div>
                                          <dt>读回比对</dt>
                                          <dd data-tone={r.plugins_matched === false ? 'fail' : r.plugins_matched ? 'ok' : undefined}>
                                            {r.plugins_matched === false
                                              ? '不一致'
                                              : r.plugins_matched
                                                ? `已核对${r.readback_checked == null ? '' : ' ' + r.readback_checked + ' 个'}字段一致`
                                                : '未读回'}
                                            {r.readback_missing?.map((key) => <small key={key}>未读回 {key}</small>)}
                                            {Object.keys(r.readback_differences ?? {}).map((key) => <small key={key}>值不符 {key}</small>)}
                                          </dd>
                                        </div>
                                        {!waiting && r.native_target_passed != null && (
                                          <div>
                                            <dt>Nav2 动作</dt>
                                            <dd>{r.near_handoff?.cancel_confirmed ? '已确认取消' : r.nav2_action_succeeded == null ? '未记录' : r.nav2_action_succeeded ? '成功' : '未成功'}</dd>
                                          </div>
                                        )}
                                        {!waiting && r.native_target_passed != null && (
                                          <div>
                                            <dt>末段控制</dt>
                                            <dd>
                                              {r.plugins_matched === false
                                                ? '运行时插件未核实'
                                                : terminal
                                                  ? `平台${nmpc ? ' NMPC' : '末段插件'} · ${r.navigation_outcome?.terminal_active ? '已介入' : '未确认介入'}${r.precision?.passed != null ? ' · 另有追加精停' : ''}`
                                                  : r.precision?.passed != null
                                                    ? `追加精停 · ${r.near_handoff?.passed ? '平台主动接管' : r.navigation_passed ? '导航交接成功' : '导航未确认'} · ${r.precision.corrected ? '已执行修正' : '仅停稳确认'}`
                                                    : `${r.approach_run_in_m ? 'Nav2 + 进场改线' : r.pivot_chord?.length_m != null ? 'Nav2 + 接管前拉直' : r.grid_link ? 'Nav2 + 平台补线' : r.axis_critic ? 'Nav2 + 平台轨迹评分' : r.navigation_guard?.limited || r.speed_limited_steps ? 'Nav2 + 平台限速' : r.final_segment_sampled ? 'Nav2 + 路径加密' : planner === 'lattice' ? 'State Lattice' : 'Nav2 直达'} · ${r.navigation_passed ? '导航达标' : '导航未达标'}`}
                                            </dd>
                                          </div>
                                        )}
                                        {r.heading_correction && <div>
                                          <dt>末端航向修正</dt>
                                          <dd>规划 {(r.heading_correction.planner_yaw_rad * 180 / Math.PI).toFixed(3)}° → 跟踪 {(r.heading_correction.control_yaw_rad * 180 / Math.PI).toFixed(3)}°</dd>
                                        </div>}
                                        {nmpc && !waiting && (
                                          <div>
                                            <dt>NMPC 模式分布</dt>
                                            <dd>
                                              {modes && modes.nmpc + modes.fine + modes.fallback > 0
                                                ? `NMPC ${modes.nmpc} 帧 · 精调 ${modes.fine} 帧 · 备用接管 ${modes.takeovers} 次（${modes.fallback} 帧）`
                                                : '缺少舵轮模式回报'}
                                            </dd>
                                          </div>
                                        )}
                                      </dl>
                                    </section>
                                    <section className="diagGroup">
                                      <h6>运行过程</h6>
                                      <dl>
                                        <div>
                                          <dt>运行时长</dt>
                                          <dd>{r.elapsed_s != null ? `${r.elapsed_s.toFixed(2)} s` : '—'}</dd>
                                        </div>
                                        <div>
                                          <dt>目标步进</dt>
                                          <dd>
                                            {r.feedback_period_s
                                              ? `${(1 / r.feedback_period_s).toFixed(0)} Hz · ${(r.feedback_period_s * 1000).toFixed(1)} ms`
                                              : '—'}
                                            {r.low_rtf && ' · 低算力模式'}
                                          </dd>
                                          <dt>已记录采样</dt>
                                          <dd>
                                            {r.measured_hz != null && r.max_sample_gap_ms != null
                                              ? `平均 ${r.measured_hz.toFixed(1)} Hz · 最大间隔 ${r.max_sample_gap_ms.toFixed(1)} ms`
                                              : '—'}
                                          </dd>
                                        </div>
                                        <div>
                                          <dt>最高车速</dt>
                                          <dd>{r.peak_speed_mps != null ? `${r.peak_speed_mps.toFixed(3)} m/s` : '—'}
                                            {r.peak_lateral_mps != null && ` · 横向峰值 ${r.peak_lateral_mps.toFixed(3)} m/s`}
                                          </dd>
                                        </div>
                                        {r.coast_m != null && (
                                          <div>
                                            <dt>到位后滑行</dt>
                                            <dd>{r.coast_m.toFixed(5)} m</dd>
                                          </div>
                                        )}
                                        {r.used_preplan && <><dt>本段路径</dt><dd>已核对上一站出口，沿预规划路径跟踪</dd></>}
                                        {r.planned_next && <><dt>退站前规划</dt><dd>至 {r.planned_next.label} · {r.planned_next.points} 个路径点</dd></>}
                                        {r.corridor && <div><dt>下一段车身扫掠</dt><dd>
                                          {r.corridor.rejected ? '未找到安全路径，留在本站' : r.corridor.rerouted
                                            ? `已绕开受限路段，目标不变 · 原路径 ${r.corridor.original_points} 点，绕行 ${r.corridor.candidate_points} 点`
                                            : '原路径中段通过检查'}
                                        </dd></div>}
                                        {r.departure && (
                                          <div>
                                            <dt>退站与转向</dt>
                                            <dd>{r.departure.passed ? '已离站' : '离站失败'} · 累计倒退 {r.departure.reverse_m.toFixed(3)} m · {r.departure.elapsed_s.toFixed(2)} s</dd>
                                          </div>
                                        )}
                                        {r.travel_changes && (
                                          <div>
                                            <dt>旧版控制器切换记录</dt>
                                            <dd>
                                              {r.travel_changes
                                                .map((change) => `${change.seconds.toFixed(2)} s ${change.controller}（${travelReasons[change.reason] ?? change.reason}）`)
                                                .join(' → ') || '无切换'}
                                            </dd>
                                          </div>
                                        )}
                                        {r.progress && (
                                          <>
                                            <div>
                                              <dt>进展要求</dt>
                                              <dd>{r.progress.allowance_s} s 内底盘平移超过 {r.progress.radius_m * 1000} mm，原地旋转不计入</dd>
                                            </div>
                                            <div>
                                              <dt>末尾 {r.progress.duration_s.toFixed(2)} s</dt>
                                              <dd>相对时段起点最大位移 {(r.progress.displacement_m * 1000).toFixed(2)} mm · 累计转动 {r.progress.rotation_deg.toFixed(1)}°</dd>
                                            </div>
                                            <div>
                                              <dt>同期防碰撞干预</dt>
                                              <dd>{r.progress.intervention_s == null ? '未收到状态' : r.progress.intervention_s.toFixed(2) + ' s'}</dd>
                                            </div>
                                            <div>
                                              <dt>纵向速度绝对峰值 · mm/s</dt>
                                              <dd>{r.progress.peaks.map((v, i) => ['导航', '平滑', '防碰撞输出', '车身'][i] + ' ' + (v == null ? '—' : (v * 1000).toFixed(1))).join(' · ')}</dd>
                                            </div>
                                          </>
                                        )}
                                        {r.observation && (
                                          <div>
                                            <dt>末帧诊断</dt>
                                            <dd>
                                              {(
                                                {
                                                  'controller near zero at last sample': '末帧控制器接近零',
                                                  'output stale or missing': '末帧输出缺失或过期',
                                                  'smoother near zero at last sample': '末帧平滑器接近零',
                                                  'output near zero at last sample': '末帧防碰撞输出接近零',
                                                  'vehicle near zero at last sample': '末帧车身纵向速度和角速度接近零',
                                                  'moving at last sample': '末帧仍在运动',
                                                  'nav stale or missing': '末帧导航指令缺失或过期',
                                                  'smooth stale or missing': '末帧平滑指令缺失或过期',
                                                } as Record<string, string>
                                              )[r.observation] ?? r.observation}
                                            </dd>
                                          </div>
                                        )}
                                      </dl>
                                    </section>
                                    {member && <FleetTraffic row={r} />}
                                    {(r.scan_stats || (r.monitor_events?.length ?? 0) > 0 || (r.traffic?.length ?? 0) > 0 || r.peer_beams != null || r.precision?.gate_error_m != null) && (
                                      <section className="diagGroup">
                                        <h6>雷达、保护与交通</h6>
                                        <dl>
                                          {r.scan_stats && (
                                            <div>
                                              <dt>雷达消息</dt>
                                              <dd>
                                                发布 {r.scan_stats.published} / 输入 {r.scan_stats.input} · 丢弃 {r.scan_stats.dropped}
                                              </dd>
                                            </div>
                                          )}
                                          {r.monitor_events && r.monitor_events.length > 0 && (
                                            <div>
                                              <dt>防碰撞干预记录</dt>
                                              <dd>
                                                {r.monitor_events.length} 次事件：
                                                {r.monitor_events
                                                  .slice(0, 4)
                                                  .map((e) => `${e.seconds.toFixed(2)} s ${protection[e.action] ?? '未知动作'} ${e.polygon}`)
                                                  .join(' · ')}
                                                {r.monitor_events.length > 4 ? ` … +${r.monitor_events.length - 4}` : ''}
                                              </dd>
                                            </div>
                                          )}
                                          {r.peer_beams != null && (
                                            <div>
                                              <dt>其他车辆回波</dt>
                                              <dd>{r.peer_beams} 束（扰动前）</dd>
                                            </div>
                                          )}
                                          {r.traffic && r.traffic.length > 0 && (
                                            <div>
                                              <dt>交通事件</dt>
                                              <dd>
                                                {r.traffic
                                                  .map((t) => `${t.event === 'clear' ? '退让停稳' : t.event === 'start' ? '获准通行' : '到达停稳'} ${t.seconds.toFixed(2)} s`)
                                                  .join(' → ')}
                                              </dd>
                                            </div>
                                          )}
                                          {r.precision?.gate_error_m != null && (
                                            <div>
                                              <dt>接管目标</dt>
                                              <dd>导航到接管点后，精停按最终目标验收。</dd>
                                            </div>
                                          )}
                                        </dl>
                                      </section>
                                    )}
                                  </div>}
                                </Diagnostics>
                              </td>
                            </tr>
                          )
                        })}
                      </tbody>
                    </table>
                    </>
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
          tell(`运行中 · ${running.rows.length}/${running.planned} ${running.project.members ? '辆' : '段'}，请等待结果`)
          timer = window.setTimeout(() => check(key), 1500)
          return
        }
        let last = running
        if (running.project?.key !== key) {
          const items = await api<HistoryItem[]>('planar/history?compact=true', undefined, c.signal)
          const match = items.find(item => item.project_key === key)
          if (!match) return tell('最近批次没有与当前输入一致的记录。')
          last = await readSnapshot(match.id, c.signal)
          if (last.project?.key !== key) return tell('批次输入已变化，请重新核对。')
        }
        const ok =
          last.state === 'finished' &&
          last.rows.length === last.planned &&
          last.rows.every(r => accepted(r, last.project))
        if (last.project && last.rows.length === 1 && !ok && !last.rows[0].failures.length) {
          return tell(verdict(last.rows[0], last.project))
        }
        if (last.project?.members) {
          const passed = last.rows.filter(r => accepted(r, last.project)).length
          return tell(`${last.id.slice(0, 8)} · 全队精停${last.project.precision_stop ? '开启' : '关闭'} · 多车到位 ${passed}/${last.planned} 辆通过 · ${ok ? '仅代表二维预演' : '未通过或未完成，建议返回检查'}`)
        }
        tell(
          `${last.id.slice(0, 8)} · ${ok ? `任务判据通过 · ${last.project ? '按本次精停设置验收' : '试验容差达标'} ${last.rows.filter(r => accepted(r, last.project)).length}/${last.planned}，仅代表二维预演` : '未通过或未完成，建议返回检查'} · ${last.rows.length}/${last.planned} 段`,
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
