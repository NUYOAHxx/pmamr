export type Block = { x: number; y: number; w: number; h: number; yaw: number }
export type Layout = {
  grid_mm?: 10 | 25
  front_gap_mm?: number | null
  opening_deg: number
  aisle_mm: number
  machine_spacing_mm: number
  offsets: number[][]
  blocks: Block[]
}
export type Pair = { prim: string; world: number[]; map_xy: number[] }
export type Route = { ids: string[]; cycles: number; return_home: boolean }
export type Stop = {
  interface?: { source:string; offset_x_mm:number; offset_y_mm:number; normal_mm:number; tangent_mm:number; yaw_deg:number; gap_error_mm:number } | null
  goal_center_map?: number[] | null
  id: string
  face?: string | null
  gap_mm: number
  machine_root?: string | null
  station_map?: number[] | null
  side?: string
}
export type Scene = Grid & {
  map_only?: boolean
  map_from_world?: number[]
  floor: number
  defaults: Layout | null
  solids: (Block & { group: string; name: string; round_tip: boolean })[]
  faces: { id: string; machine_root: string; station_map: number[]; gap_mm: number }[]
  roots: string[]
  anchors: { prim: string; map_xy: number[] }[]
}
export type Dock = { target: Stop; center: number[]; gate: number[] | null }
export type StructureGroup = 'body' | 'drive' | 'caster' | 'deck' | 'load' | 'sensors'
export type StructureSpec = {
  size: number[]
  controls: Record<
    string,
    {
      group: StructureGroup
      label: string
      value: number | boolean
      low: number
      high: number
      step: number
      linked: number | null
    }
  >
}
export type VendorAsset = {
  digest: string
  format: 'glb' | 'stl' | 'usd' | 'usda' | 'usdc' | 'usdz' | 'urdf'
  bundle?: boolean
  units: 'm' | 'mm'
  rotation: number
}
export type VehicleProfile = Pick<
  Draft,
  | 'design_physics'
  | 'vehicle_source'
  | 'robot_plan'
  | 'model'
  | 'size'
  | 'speed'
  | 'structure'
  | 'vendor'
  | 'planner'
  | 'controller'
  | 'motion'
  | 'nav_tuning'
>
export const standardSize = [840, 510, 612]
export type RobotPlan = {
  physical?: boolean
  joints?: Record<string, { name: string; sign: number }>
  body?: string
  key: string
  name: string
  rotation: number
  drive: boolean
  duration: string
  rows: string[][]
}
export type DirectionZone = { axis: 'x' | 'y'; sign: -1 | 1; bounds: number[] }
export function directionLabel(zone: DirectionZone) {
  return zone.axis === 'x' ? zone.sign === 1 ? '→ +X' : '← −X' : zone.sign === 1 ? '↑ +Y' : '↓ −Y'
}
export type Draft = {
  direction_checks?: DirectionZone[]
  direction_detour?: boolean
  drive_rise_ms?: number
  link_grid_goal?: boolean
  align_before_goal?: boolean
  straighten_pivot?: boolean
  hybrid_approach?: 'handoff' | 'corridor' | 'turn' | 'reserve' | null
  missing_start?: boolean
  missing_goal?: boolean
  keepouts?: number[][]
  design_physics?: Record<string, number> | null
  vehicle_source?: 'design' | 'supplier'
  robot_plan?: RobotPlan | null
  mode?: 'single' | 'matrix' | 'fleet'
  motion?: Record<string, number>
  nav_tuning?: Record<string, number>
  matrix_plan?: {
    sensor_layouts?: Record<string, boolean> | null
    sweep?: {key: string; values: number[]} | null
    secondary?: {key: string; values: number[]} | null
    models?: string[] | null
    planners?: string[] | null
    controllers?: string[] | null
    loads?: boolean
    all: boolean
    nav: boolean
    axes: number[][]
  } | null
  single_goal?: boolean
  route?: Route | null
  fleet_plan?: {
    precision_stop?: boolean
    missing_starts?: number[]
    missing_goals?: number[]
    supply?: boolean
    receipt_source?: 'simulated' | 'operator'
    standby?: string | null
    dispatch?: 'async' | 'rounds'
    routes?: (Route | null)[] | null
    profiles?: VehicleProfile[] | null
    jobs: number[][]
    bays?: number[][]
    zones: { kind: string; bounds: number[] }[]
    auto: boolean
    park_finished?: boolean
  } | null
  vendor?: {
    maker: string
    product: string
    physics?: Record<string, number> | null
    revision?: string
    defaults?: string[]
    asset?: VendorAsset | null
  } | null
  name: string
  source: string
  model: string
  size: number[]
  speed: number
  structure?: { model: string; values: Record<string, number | boolean> } | null
  start: number[]
  goal: number[]
  planner: string
  controller: string
  layout?: Layout | null
  anchors?: Pair[] | null
  stops?: Stop[]
  station_repeats?: number
  entry_mm?: number | null
  precision_stop?: boolean | null
  static_clearance_m?: number | null
}
export type Project = { id: string; revision: number; draft: Draft }
export type NavField = {
  kind: string
  binding: string
  effect: string
  label: string
  group: string
  owner: string | null
  source: string
  unit: string
  bounds: [number, number]
  step: number
  sweep: boolean
}
export type StrategyOption = {
  planner: string
  controller: string
  name: string
  role: 'recommended' | 'baseline' | 'alternative' | 'experimental'
  note: string
  docking?: string
  default?: boolean
  point_default?: boolean
  precision_stop?: boolean
  nav_tuning?: Record<string, number>
  evidence?: {
    basis: string
    on?: { passed: number; total: number; detail: string }
    off?: { passed: number; total: number; detail: string }
    passed?: number
    total?: number
    detail?: string
  }
}
export type Template = {
  site?: boolean
  map_only?: boolean
  new_project?: Draft | null
  new_fleet?: Draft['fleet_plan']
  slice?: { name:string; origin:number[]; width:number; height:number; unit:number; up:string; objects:number; triangles:number; config:{geometry:'collision'|'combined'; grid_mm:number; floor_m:number; bottom_m:number; top_m:number}; free:number; occupied:number; unknown:number; bounds_used:string[] } | null
  nav_fields: Record<string, NavField>
  base_strategies: Record<string, Pick<Draft, 'planner' | 'controller' | 'nav_tuning'>>
  strategy_catalog?: Record<string, StrategyOption[]>
  point_strategies?: Record<string, StrategyOption[]>
  station_strategies?: Record<string, StrategyOption[]>
  native_target: Record<string, number>
  native_rpp_turn: Record<string, number>
  native_rpp_straight: Record<string, number>
  direct_approach?: Record<string, Record<string, number>>
  nav_limits?: Record<string, [number, number]>
  profiles?: Record<string, { dwb_samples: number[]; [key: string]: number | number[] }>
  name: string
  draft: Draft
  original: string
  physics_defaults: Record<string, number>
  usd: string
  synthetic: boolean
  clearance: number
  structures: Record<string, StructureSpec>
}
export type Setup = {
  api_version?: number
  trash?: Project[]
  projects: Project[]
  templates: Template[]
  warnings: string[]
  paths?: {
    home: string
    runs: string
    courses: string[]
    history: string[]
    usd: string[]
    robots: string[]
    launcher?: string | null
  }
}
export type Grid = {
  key: string
  width: number
  height: number
  resolution: number
  origin: number[]
  png: string
}
export type Check = {
  controller_speed: number
  estimated_stop_m: number
  safety_warnings: string[]
  safety_limits: Record<string, number>
  stations: Dock[]
  envelope_width_mm: number
  envelope_length_mm: number
  envelope_height_mm: number
  spin_diameter_mm: number
  stopping_m: number
  wheels: number
}
export type Station = {
  path: string
  socket_ok: boolean
  online: boolean
  reason: string
  packages: string[]
  display?: boolean
  rviz?: boolean
  rviz_control?: boolean
}
export type Prepared = { skipped?: number; id: string; path: string; usd: string }
export type Run = { source: number; id: string; kind: string; status: string; mtime: number }
export type SupplyEvent = { label: string; stamp_ns: number; source: string }
export type RecordData = Run & {
  sensor_layouts?: {variant:string;label:string;height_mm:number;roof_blocked_deg:number|'';directions:Record<string,number>}[]
  diagnosis?: import('./Diagnosis').Diagnostic
  physics?: Record<string, number>
  supply?: SupplyEvent[]
  corridors?: { target: string; variant: string; upper: number; required: number; review: boolean }[]
  maxima?: { model: string; variant: string; dimensions_mm: number[]; load: string }[]
  coverage?: { model: string; load: string; screened: number; total: number; rejected: number }[]
  preferences?: Record<string, NonNullable<RecordData['ranking']>>
  policy?: string
  ranking?: {
    score?: number
    clearance?: number | null
    variant: string
    model: string
    size: number[]
    load: string
    nav: string
    count: number
    seconds: number
    error: number
    yaw: number
  }[]

  metrics: Record<string, string | number>
  counts: Record<string, number>
  total: number
  rows: Record<string, string | number>[]
  path: string
}
export const models: Record<string, string> = {
  differential: '差速轮',
  mecanum: '麦克纳姆轮',
  orthogonal_omni: '正交全向轮',
  dual_steer: '双舵轮',
  carter: 'Carter',
}
export const labels: Record<string, string> = {
  single: '单车单点',
  screen: '地图预筛',
  batch: '批量试验',
  fleet: '车队',
  mission: '巡回任务',
  physics: '动力学',
  supplier: '厂商模型',
  prepared: '已准备',
  screened: '预筛可行',
  failed: '失败',
  invalid: '无效',
  passed: '验收通过',
  pending: '待确认',
  halted: '已中止',
  recorded: '已记录',
  rejected: '预检拒绝',
  running: '执行中',
  unknown: '未知',
  partial: '部分完成',
  incomplete: '未完成',
}
export const errors: Record<string, string> = {
  'caster swivel sweep exceeds body clearance': '脚轮回转空间超出车身，请减小脚轮外径、拖距或轴距。',
  'caster fork needs 40 mm above the tyre': '脚轮上方不足 40 mm，请减小脚轮直径或增大驱动轮径。',
  'vehicle dimensions, scan mount or speed limits are invalid':
    '请检查扫描平面是否位于车身高度以内，速度是否满足底盘要求。',
  'expected positive load dimensions and cargo centre above deck': '载荷中心必须位于车身投影内，请调整偏移。',
  'insufficient space for this review cabinet or mounting pattern': '机柜或安装孔空间不足，请增大车身尺寸。',
  'insufficient inboard drive space; check wheel positions and frame':
    '驱动电机安装空间不足，请调整轮距或车架尺寸。',
  'Official Carter requires its own asset and dimensional review':
    'Carter 需使用官方资产评审。切换到自研底盘可编辑三维结构。',
  'use unique alphanumeric ids': '工位编号不能重复。请用汉字、英文、数字或下划线开头，编号中也可以有短横线。',
  'invalid station side, gap or yaw': '请检查停靠车面和净距，车头朝向应在 ±180° 内。',
  'entry requires an independent front station': '自动切入要求全部工位采用车头正面停靠。',
  'Method Not Allowed': '当前服务不支持此操作。请检查服务版本并刷新页面。',
  'goal vehicle footprint is not map-free': '目标位置的车辆包络或净距与障碍物冲突。请移开目标点或调整朝向。',
  'start vehicle footprint is not map-free': '起点空间不足，请把车辆移到空闲区域。',
  'formal trial needs a navigation leg': '起点和目标太近，请拉开距离后再试。',
  'choose a shorter absolute run path for the Unix socket':
    '共享目录路径过长，请联系管理员缩短试验目录路径。',
}
export async function request(url: string, body?: unknown, signal?: AbortSignal) {
  const r = await fetch('/api/' + url, {
    method: body === undefined ? 'GET' : 'POST',
    signal,
    headers: { 'X-MRP-Studio': '1', 'Content-Type': 'application/json' },
    body: JSON.stringify(body),
  })
  if (!r.ok) {
    const msg = (await r.json().catch(() => ({}))).detail
    if (Array.isArray(msg))
      throw Error('请检查输入：' + msg.map((i) => i.loc.at(-1) + ' · ' + i.msg).join('；'))
    if (typeof msg === 'string') {
      for (const [prefix, hint] of Object.entries({
        'caster swivel sweep conflicts with ': '脚轮回转空间与以下部件相交，请调整轮位或拖距：',
        'wheel travel envelopes overlap: ': '轮组运动包络相交，请调整安装间距：',
        'invalid motor or joint geometry: ': '请检查轮径与车身高度、关节尺寸：',
        'part outside envelope: ': '零件超出整车包络，请调整相关尺寸：',
        'overlapping packaging volumes: ': '以下部件安装空间重叠：',
      }))
        if (msg.startsWith(prefix)) throw Error(hint + msg.slice(prefix.length))
      const station = msg.match(/^([\w-]+)：(.+)$/)
      if (station && errors[station[2]]) throw Error(`${station[1]}：${errors[station[2]]}`)
    }
    throw Error(errors[msg] || msg || `服务返回 ${r.status}，请检查服务日志。`)
  }
  return r
}
export async function api<T>(url: string, body?: unknown, signal?: AbortSignal): Promise<T> {
  return (await request(url, body, signal)).json()
}
export const message = (err: unknown) => (err instanceof Error ? err.message : String(err))
export function download(blob: Blob, filename: string) {
  const link = document.createElement('a')
  link.href = URL.createObjectURL(blob)
  link.download = filename
  link.click()
  setTimeout(() => URL.revokeObjectURL(link.href), 5000)
}

// 统一验收口径的单点档文案：数值来自后端 payload（arrival_limits(profile)），
// 旧记录按冻结的版本解释，未标记的精停任务按严格标准。
export function pointArrivalText(arrival_mm?: number, arrival_yaw_rad?: number, profile?: string | null): string {
  const fallback = profile === 'point-3mm-v1' ? 3 : profile === 'point-1mm-v2' ? 1 : 0.01
  const xy = arrival_mm ?? fallback
  const deg = arrival_yaw_rad != null ? +(arrival_yaw_rad * 180 / Math.PI).toFixed(2) : fallback
  return `${+xy.toFixed(3)} mm / ${deg}°`
}
