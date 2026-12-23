import { useEffect, useRef, useState } from 'react'
import {
  CarFront,
  ChevronRight,
  EyeOff,
  Flag,
  Layers,
  LockKeyhole,
  SquareDashed,
  Search,
  SquareParking,
  TriangleAlert,
  Wrench,
  PanelLeft,
  PanelRight,
  MapPin,
  Focus,
  RotateCcw,
  Ruler,
  MousePointer2,
  Plus,
  Trash2,
} from 'lucide-react'
import { api, message, models, type Draft, type Project, type Scene, type VehicleProfile } from './api'
import { snapshot } from './Advanced'
import { Numeric, type Props } from './Workspace'
import PlanCanvas, { type Mark, type PathLine } from './PlanCanvas'
import type { AssemblyData } from './VehicleStage'
import './engineering.css'

const objectLayers = {
  car: '起点车辆',
  goal: '临时终点',
  stop: '停靠工位',
  zone: '交通区',
  bay: '退让位',
}
const objectIcons = {
  car: CarFront,
  goal: Flag,
  stop: MapPin,
  zone: SquareDashed,
  bay: SquareParking,
}
const dimensions = ([w, h]: number[]) => `${w.toFixed(2)} × ${h.toFixed(2)} m`
const layerNames = {
  map: '地图底图',
  solids: '墙体与设备',
  usd: '现场 USD（3D）',
  ...objectLayers,
  labels: '对象标签',
  envelope: '包络与转弯范围',
  paths: '任务连线',
}
type Layer = keyof typeof layerNames
const layerKeys = Object.keys(layerNames) as Layer[]
const defaultLayers = Object.fromEntries(layerKeys.map((key) => [key, true])) as Record<Layer, boolean>

type Review = {
  unused: Record<string, string[]>
  centers: Record<string, number[]>
  points: [string, number[]][]
  notes: string[]
}
const colors = [
  '#0071e3',
  '#0058b0',
  '#9d4d81',
  '#bf4800',
  '#4b9ef9',
  '#0085a5',
  '#d70015',
  '#6e6e73',
  '#71259c',
]
const kinds: Record<string, string> = {
  junction: '交叉口',
  lane_x: '横向通道',
  lane_y: '纵向通道',
  keep: '禁行区',
}
const setAt = <T,>(list: T[], i: number, v: T) => list.map((a, k) => (k === i ? v : a))
const toPose = (p: number[]) => p.map((v) => +v.toFixed(5))
const geometry = (v: VehicleProfile) => JSON.stringify([v.model, v.size, v.structure, v.speed, v.motion])
export default function Engineering({
  draft: d,
  edit,
  template,
  projects,
  scene,
  matrix,

  initial,
  carIndex: idx,
  selectCar: choose,
  flat,
  toggleFlat: toggle,
  addingCar,
  equipment,
  moveEquipment,
  stopPanel,
}: Props & {
  projects: Project[]
  scene: Scene
  matrix?: number[]
  initial: string
  carIndex: number
  selectCar: (i: number) => void
  flat: boolean
  toggleFlat: (v: boolean) => void
  addingCar: boolean
  equipment: React.ReactNode
  moveEquipment: (name: string, x: number, y: number) => void
  stopPanel: (idx: number, choose: (i: number) => void, center?: number[]) => React.ReactNode
}) {
  const [tool, useTool] = useState(addingCar ? 'vehicle' : 'select'),
    [active, select] = useState(initial)
  const [repeatPlacement, repeat] = useState(false)
  const [library, chooseModel] = useState(0),
    [kind, zoneType] = useState('keep'),
    [focus, locate] = useState(0),
    [reset, home] = useState(0)
  const [layers, setLayers] = useState(defaultLayers),
    [layersOpen, showLayers] = useState(false),
    [measurement, measure] = useState<number[][]>([])
  const [review, show] = useState<Review[]>([]),
    [issue, fail] = useState(''),
    [loading, wait] = useState(true),
    [error, warn] = useState('')
  const [shapes, load] = useState<Record<string, AssemblyData>>({}),
    [loadError, reject] = useState('')
  const editor = useRef<HTMLDivElement>(null)
  const [query, setQuery] = useState('')
  const tree = useRef<HTMLDivElement>(null)
  const [compact, setCompact] = useState(true)
  const [treeOpen, setTreeOpen] = useState(true)
  const [propertiesOpen, setPropertiesOpen] = useState(true)
  const [panel, setPanel] = useState<'objects' | 'properties' | null>(addingCar ? 'properties' : null)
  const showTree = compact ? panel === 'objects' : treeOpen
  const showProperties = compact ? panel === 'properties' : propertiesOpen
  useEffect(() => {
    const observer = new ResizeObserver(([entry]) => {
      if (entry.contentRect.width > 0) setCompact(entry.contentRect.width < 900)
    })
    observer.observe(editor.current!)
    return () => observer.disconnect()
  }, [])
  useEffect(() => {
    const list = tree.current
    const row = list?.querySelector<HTMLButtonElement>('button[aria-pressed="true"]')
    if (!showTree || !list || !row) return
    const group = row.closest('details')
    if (group) group.open = true
    const bounds = list.getBoundingClientRect()
    const item = row.getBoundingClientRect()
    if (item.top < bounds.top || item.bottom > bounds.bottom)
      list.scrollTop += item.top - bounds.top - (bounds.height - item.height) / 2
  }, [active, showTree, query])
  const inspector = useRef<HTMLElement>(null)
  useEffect(() => {
    if (inspector.current) inspector.current.scrollTop = 0
  }, [active, tool])
  const plan = d.fleet_plan ?? { jobs: [], zones: [], auto: false, dispatch: 'async' as const }
  const fleet = d.mode === 'fleet',
    members = !!(fleet && plan.jobs.length)
  const profiles = plan.profiles ?? plan.jobs.map(() => snapshot(d)),
    routes = plan.routes ?? plan.jobs.map(() => null)
  const displayed = members ? profiles : [snapshot(d)],
    car = Math.min(idx, displayed.length - 1)
  const bays = plan.bays ?? []
  const stops = d.stops ?? [],
    keep = d.keepouts ?? [],
    areas = [...plan.zones, ...keep.map((bounds) => ({ kind: 'keep', bounds }))]
  const libraryRows = [
    { name: '当前车辆设计', profile: snapshot(d) },
    ...projects.flatMap((p) =>
      [snapshot(p.draft), ...(p.draft.fleet_plan?.profiles ?? [])]
        .map((v, i) => ({
          name: p.draft.name + (i ? ' · 车 ' + i : ''),
          profile: snapshot({
            ...p.draft,
            vehicle_source: 'design',
            robot_plan: null,
            design_physics: null,
            ...v,
          }),
          source: p.draft.source,
        }))
        .filter((r) => r.profile.model !== 'original' || r.source === d.source),
    ),
  ]
  const source = libraryRows[library] ?? libraryRows[0]
  const title = (v: VehicleProfile) =>
    v.vehicle_source === 'supplier'
      ? v.robot_plan?.name || '待选厂商车'
      : v.vendor?.product || models[v.model === 'original' ? template.original : v.model]
  const keys = displayed.map(geometry)
  useEffect(() => {
    const c = new AbortController()
    reject('')
    Promise.all(
      [...new Set(keys)].map(
        async (key) =>
          [
            key,
            await api<AssemblyData>('assembly/parts', { ...d, ...displayed[keys.indexOf(key)] }, c.signal),
          ] as const,
      ),
    )
      .then((data) => {
        if (!c.signal.aborted) load(Object.fromEntries(data))
      })
      .catch((e) => {
        if (!c.signal.aborted) reject(message(e))
      })
    return () => c.abort()
  }, [keys.join('|'), d.source])
  useEffect(() => {
    const c = new AbortController()
    wait(true)
    fail('')
    const id = setTimeout(
      () =>
        api<Review[]>('layout-review', d, c.signal)
          .then((rows) => {
            if (!c.signal.aborted) show(rows)
          })
          .catch((e) => {
            if (!c.signal.aborted) {
              fail(message(e))
              show([])
            }
          })
          .finally(() => {
            if (!c.signal.aborted) wait(false)
          }),
      140,
    )
    return () => {
      clearTimeout(id)
      c.abort()
    }
  }, [d])
  useEffect(() => {
    const escape = (e: KeyboardEvent) => {
      if (e.key === 'Escape' && editor.current?.offsetWidth) {
        useTool('select')
        warn('')
      }
    }
    window.addEventListener('keydown', escape)
    return () => window.removeEventListener('keydown', escape)
  }, [])
  const row = (i: number) => (members ? plan.jobs[i] : [...d.start, ...d.goal, 1])
  const route = (i: number) => (members ? routes[i] : d.mode !== 'matrix' ? d.route : null)
  const resetStops = !members && !!stops.length && (!d.single_goal || d.mode === 'matrix') && !route(0)
  const marks: Mark[] = [],
    lines: PathLine[] = []
  const openProperties = () => (compact ? setPanel('properties') : setPropertiesOpen(true))
  const pick = (key: string) => {
    if (key === 'traffic' || key === 'stations' || key === 'equipment') openProperties()
    select(key)
    useTool('select')
    warn('')
    if (/^(car|goal)/.test(key)) choose(+key.replace(/\D/g, ''))
  }
  const startTool = (s: string) => {
    useTool(tool === s ? 'select' : s)
    warn('')
  }
  const vehicleKey = (i: number) => 'car' + i
  displayed.forEach((v, i) => {
    const pose = row(i).slice(0, 3),
      color = colors[i],
      r = review[i],
      assembly = shapes[keys[i]]
    marks.push({
      pose,
      layer: 'car',
      key: vehicleKey(i),
      color,
      title: members ? '车 ' + (i + 1) : '起点',
      assembly,
      bad: r?.notes.some((n) => n.startsWith('起点')),
    })
    if (!route(i) && !resetStops)
      marks.push({
        layer: 'goal',
        key: 'goal' + i,
        pose: row(i).slice(3, 6),
        title: members ? '临时终点 ' + (i + 1) : '临时终点',
        color,
        assembly: i === car ? assembly : undefined,
        bad: r?.notes.some((n) => n.startsWith('目标') || n.startsWith('最终')),
      })
    if (layers.paths && r?.points.length) {
      const coords = r.points.map((p) => p[1])
      if (resetStops) coords.forEach((pt) => lines.push({ points: [pose, pt], color }))
      else
        lines.push({
          points: [
            pose,
            ...coords,
            ...((route(i)?.cycles ?? 1) > 1 && !route(i)?.return_home ? [coords[0]] : []),
          ],
          color,
        })
    }
  })
  stops.forEach((s, i) => {
    const pose =
      s.goal_center_map ??
      review[car]?.centers[s.id] ??
      s.station_map ??
      scene.faces.find((f) => f.id === s.face)?.station_map
    if (!pose) return
    const order = route(car)
      ?.ids.map((id, k) => (id === s.id ? k + 1 : 0))
      .filter(Boolean)
    marks.push({
      layer: 'stop',
      key: 'stop' + i,
      pose,
      title: (order?.length ? order.join('/') + ' · ' : '') + s.id,
      color: '#a14a00',
      locked: !s.goal_center_map,
      bad: !!review[car]?.unused[s.id] || review[car]?.notes.some((n) => n.startsWith(s.id + ' ·')),
    })
    if (active === 'stop' + i)
      marks.push({
        layer: 'stop',
        key: 'ghost',
        title: '',
        pose,
        color: colors[car],
        assembly: shapes[keys[car]],
        ghost: true,
      })
  })
  areas.forEach(({ kind, bounds: [x, y, u, v] }, i) =>
    marks.push({
      layer: 'zone',
      key: 'zone' + i,
      title: kinds[kind] + ' ' + (kind === 'keep' ? i - plan.zones.length + 1 : i + 1),
      color: kind === 'keep' ? '#d70015' : '#0071e3',
      pose: [(x + u) / 2, (y + v) / 2, 0],
      zone: [u - x, v - y],
    }),
  )
  if (members)
    bays.forEach((pose, i) =>
      marks.push({
        layer: 'bay',
        key: 'bay' + i,
        title: '退让位 ' + (i + 1),
        color: '#713da2',
        pose,
        bad: review.some((r) => r.notes.some((n) => n.startsWith('退让位 ' + (i + 1) + ' ·'))),
      }),
    )
  if (measurement.length) lines.push({ points: measurement, color: '#2d2d2f' })
  const selected =
      marks.find((m) => m.key === active) ?? marks.find((m) => m.key === 'car' + car) ?? marks[0],
    index = +selected.key.replace(/\D/g, ''),
    zone = selected.zone ? areas[index] : undefined,
    stop = selected.key.startsWith('stop') ? stops[index] : undefined
  // Undoing an insertion can invalidate the selected object and its placement tool.
  useEffect(() => {
    if (!['stations', 'equipment', 'traffic'].includes(active) && selected.key !== active) {
      select(selected.key)
      useTool('select')
      warn('')
    }
  }, [active, selected.key])
  const fleetEdit = (args: Partial<NonNullable<Draft['fleet_plan']>>) =>
    edit({ fleet_plan: { ...plan, profiles, routes, ...args } })
  function updateArea(i: number, bounds: number[]) {
    if (bounds[0] >= bounds[2] || bounds[1] >= bounds[3]) return warn('最大坐标须大于最小坐标')
    if (i < plan.zones.length) fleetEdit({ zones: setAt(plan.zones, i, { ...plan.zones[i], bounds }) })
    else edit({ keepouts: setAt(keep, i - plan.zones.length, bounds) })
  }
  function positionPatch(key: string, p: number[]): Partial<Draft> {
    const i = +key.replace(/\D/g, ''),
      point = toPose(p)
    if (key.startsWith('bay')) return { fleet_plan: { ...plan, bays: setAt(bays, i, point) } }
    if (key.startsWith('stop')) return { stops: setAt(stops, i, { ...stops[i], goal_center_map: point }) }
    const goal = key.startsWith('goal')
    if (!members) return goal ? { goal: point } : { start: point }
    const next = row(i).slice()
    next.splice(goal ? 3 : 0, 3, ...point)
    return { fleet_plan: { ...plan, profiles, routes, jobs: setAt(plan.jobs, i, next) } }
  }
  const [live, indicate] = useState('')
  const pending = useRef<AbortController | null>(null)
  useEffect(() => () => pending.current?.abort(), [])
  function hover(key?: string, p?: number[]) {
    if (!key || !p) {
      pending.current?.abort()
      pending.current = null
      indicate('')
      return
    }
    if (key.startsWith('zone') || pending.current) return
    const ctrl = new AbortController()
    pending.current = ctrl
    api<Review[]>('layout-review', { ...d, ...positionPatch(key, p) }, ctrl.signal)
      .then((r) => {
        if (!ctrl.signal.aborted)
          indicate(
            (key.startsWith('stop') ? r[car]?.unused[stops[Number(key.slice(4))]?.id]?.[0] : '') ||
              r.flatMap((item, i) => item.notes.map((n) => '车 ' + (i + 1) + ' · ' + n))[0] ||
              '当前停车空间可用',
          )
      })
      .catch(() => {})
      .finally(() => {
        if (pending.current === ctrl) pending.current = null
      })
  }
  function commit(key: string, p: number[]) {
    const i = +key.replace(/\D/g, ''),
      point = toPose(p)
    if (key.startsWith('zone')) {
      const [x, y, u, v] = areas[i].bounds,
        dx = (u - x) / 2,
        dy = (v - y) / 2
      updateArea(i, toPose([p[0] - dx, p[1] - dy, p[0] + dx, p[1] + dy]))
    } else edit(positionPatch(key, point))
  }
  function place(p: number[], end: number[], action = tool) {
    const inside = (v: number[]) =>
      v[0] >= scene.origin[0] &&
      v[0] <= scene.origin[0] + scene.width &&
      v[1] >= scene.origin[1] &&
      v[1] <= scene.origin[1] + scene.height
    if (action !== 'measure' && (!inside(p) || (action === 'zone' && !inside(end))))
      return warn('请在地图边界内放置对象')
    const [x, y] = toPose(p)
    if (action === 'vehicle' || !end.length) {
      if (plan.supply || plan.jobs.length >= 9) return warn('补料任务固定两辆车，普通车队最多九辆车')
      if (
        !fleet &&
        plan.jobs.length &&
        !confirm('已有车队。将切回车队并追加一辆车，单车方案保持不变。继续？')
      )
        return
      const first = !plan.jobs.length
      const jobs = first ? [[...d.start, ...d.goal, 1]] : plan.jobs
      const next = jobs.length
      edit({
        mode: 'fleet',
        fleet_plan: {
          ...plan,
          jobs: [...jobs, [x, y, 0, ...d.goal, 1]],
          profiles: [...(first ? [snapshot(d)] : profiles), source.profile],
          routes: [...(first ? [d.route ?? null] : routes), null],
        },
      })
      pick('car' + next)
      useTool('goal')
    } else if (action === 'bay' && members) {
      if (bays.length >= 16) return warn('最多放置 16 个退让位')
      fleetEdit({ bays: [...bays, [x, y, 0]] })
      pick('bay' + bays.length)
    } else if (action === 'stop') {
      warn('')
      if (stops.length >= 24) return warn('最多设置 24 个工位')
      if (d.entry_mm && !confirm('自由点不支持机台切入，添加后会清除切入距离，继续吗？')) return
      let n = 1
      while (stops.some((s) => s.id === 'S' + n)) n++
      edit({
        stops: [...stops, { id: 'S' + n, goal_center_map: [x, y, p[2] ?? 0], gap_mm: 120, side: 'front' }],
        entry_mm: null,
      })
      if (!repeatPlacement || active !== 'stations' || stops.length >= 23) pick('stop' + stops.length)
    } else if (action === 'goal' || action === 'start') {
      const key = action === 'goal' ? 'goal' + car : 'car' + car
      commit(key, [x, y, row(car)[action === 'goal' ? 5 : 2]])
      pick(key)
    } else if (action === 'measure') {
      measure([p, end])
      useTool('select')
    } else if (action === 'zone') {
      const [u, v] = toPose(end),
        bounds = [Math.min(x, u), Math.min(y, v), Math.max(x, u), Math.max(y, v)]
      if (Math.min(Math.abs(x - u), Math.abs(y - v)) < 0.05) return warn('按住鼠标拖出矩形，边长至少 5 cm')
      if ((kind === 'keep' ? keep : plan.zones).length >= 32) return warn('同类区域最多 32 个')
      if (kind === 'keep') {
        edit({ keepouts: [...keep, bounds] })
        pick('zone' + areas.length)
      } else {
        fleetEdit({ zones: [...plan.zones, { kind, bounds }] })
        pick('zone' + plan.zones.length)
      }
    }
  }
  function face(id: string) {
    const existing = stops.findIndex((v) => v.face === id)
    if (existing >= 0)
      return repeatPlacement ? warn('这个机台面已有工位，请选择其他停靠面。') : pick('stop' + existing)
    warn('')
    if (stops.length >= 24) return warn('最多设置 24 个工位')
    let name = id
    while (stops.some((v) => v.id === name)) name += 'A'
    edit({
      stops: [
        ...stops,
        { id: name, face: id, side: 'front', gap_mm: Math.max(120, template.clearance * 1000 + 20) },
      ],
    })
    if (!repeatPlacement || active !== 'stations' || stops.length >= 23) pick('stop' + stops.length)
  }
  const hiddenHint =
    tool === 'face' && (!layers.stop || (scene.defaults && !layers.solids))
      ? '请在图层中显示停靠工位和设备，再选择停靠面。'
      : tool === 'select' && active === 'equipment' && !layers.solids
        ? '墙体与设备已隐藏，请在图层中显示后再拖动设备。'
        : tool === 'select' && active === selected.key && !layers[selected.layer]
          ? `所选对象所在的「${objectLayers[selected.layer]}」图层已隐藏。`
          : ''
  const hints: Record<string, string> = {
    bay: '在通道旁的空地点击放置。全队共用，请留出驶入和重新汇入的空间。',
    face: '点击黄色停靠面绑定机台。停车中心根据车辆外廓和净距计算。',
    select:
      active === 'traffic'
        ? '选择区域类型后，在画布上拖出矩形。'
        : selected.zone
          ? '拖动区域调整位置，在属性中精确设置边界。'
          : selected.locked
            ? '机台工位随停靠面定位，可在属性中调整绑定和净距。'
            : '拖动所选对象调整位置，橙色手柄调整朝向。',
    vehicle: fleet
      ? `点击地面放置车 ${plan.jobs.length + 1}。已保留前一辆车的起点，放置后再设置它的临时终点。`
      : '点击地面添加车辆。首次添加保留原起点车辆，自动切换多车任务。',
    stop: '点击地面创建自由工位。按 Esc 取消。',
    start: '点击地面更新所选车起点。',
    goal:
      '点击地面设置' + (members ? '车 ' + (car + 1) : '本车') + ' 的临时终点，或取消后去任务设计选择工位。',
    zone: kinds[kind] + ' · 在地面按住并拖出矩形，松开完成。',
    measure: '在地面按住并拖动，测量平面距离。',
  }
  const notes = review.flatMap((r, i) => r.notes.map((text) => ({ i, text })))
  const search = query.trim().toLowerCase()
  const available = layerKeys.filter((key) =>
    key === 'usd' ? !scene.defaults : key !== 'solids' || scene.solids.length > 0,
  )
  const hidden = available.filter((key) => !layers[key]).length
  const toggleLayer = (key: Layer) => setLayers((prev) => ({ ...prev, [key]: !prev[key] }))
  const objects = marks.filter((m) => !m.ghost)
  function description(m: Mark) {
    const i = Number(m.key.slice(m.layer.length))
    switch (m.layer) {
      case 'car':
      case 'goal':
        return title(displayed[i])
      case 'stop':
        return m.locked ? `机台 · ${stops[i].face || stops[i].machine_root || '表面工位'}` : '自由工位'
      case 'zone':
        return dimensions(m.zone!)
      case 'bay':
        return '车队共用'
    }
  }
  const groups = (Object.keys(objectLayers) as Mark['layer'][])
    .map((prefix) => ({
      name: objectLayers[prefix],
      prefix,
      Icon: objectIcons[prefix],
      items: objects
        .filter((m) => m.layer === prefix)
        .map((m) => ({ ...m, detail: description(m) }))
        .filter((m) => {
          const text = [
            objectLayers[prefix],
            m.title,
            m.key,
            m.detail,
            m.bad && '请检查',
            !layers[prefix] && '已隐藏',
          ]
          return text.filter(Boolean).join(' ').toLowerCase().includes(search)
        }),
    }))
    .filter((group) => group.items.length)
  const matches = groups.reduce((sum, group) => sum + group.items.length, 0)
  const SelectedIcon = objectIcons[selected.layer]
  const currentRoute = route(car)
  const vehicle = displayed[car]
  return (
    <div ref={editor} className="engineering">
      <div className="planBar">
        <button
          aria-expanded={showTree}
          aria-controls="planObjects"
          className={showTree ? 'on' : ''}
          onClick={() => (compact ? setPanel(showTree ? null : 'objects') : setTreeOpen(!treeOpen))}
        >
          <PanelLeft />
          对象
        </button>
        <button
          aria-expanded={showProperties}
          aria-controls="planProperties"
          className={showProperties ? 'on' : ''}
          onClick={() =>
            compact ? setPanel(showProperties ? null : 'properties') : setPropertiesOpen(!propertiesOpen)
          }
        >
          <PanelRight />
          属性
        </button>
        <button
          aria-expanded={layersOpen}
          aria-controls="planLayers"
          className={layersOpen || hidden ? 'on' : ''}
          onClick={() => showLayers(!layersOpen)}
        >
          <Layers />
          图层{hidden ? ` · 已隐藏 ${hidden}` : ''}
        </button>
        {!!plan.jobs.length && (
          <button
            onClick={() => {
              edit({ mode: fleet ? 'single' : 'fleet' })
              pick('car0')
            }}
          >
            {fleet ? '查看单车方案' : '返回车队 · ' + plan.jobs.length + ' 辆'}
          </button>
        )}
        <div className="segment">
          {['三维', '二维地图'].map((n, i) => (
            <button
              key={n}
              aria-pressed={flat === !!i}
              className={flat === !!i ? 'selected' : ''}
              onClick={() => toggle(!!i)}
            >
              {n}
            </button>
          ))}
        </div>
        <button
          title="选择和拖动"
          className={tool === 'select' && !['traffic', 'stations', 'equipment'].includes(active) ? 'on' : ''}
          onClick={() => pick(active === selected.key ? active : 'car' + car)}
        >
          <MousePointer2 />
          选择
        </button>

        <button className={active === 'stations' ? 'on' : ''} onClick={() => pick('stations')}>
          <MapPin />
          添加工位
        </button>
        <button
          disabled={!!plan.supply || plan.jobs.length >= 9}
          className={tool === 'vehicle' ? 'on' : ''}
          onClick={() => {
            openProperties()
            select('car' + car)
            startTool('vehicle')
          }}
        >
          <Plus />
          添加车辆
        </button>
        <button className={active === 'traffic' ? 'on' : ''} onClick={() => pick('traffic')}>
          交通规则
        </button>
        <button className={tool === 'measure' ? 'on' : ''} onClick={() => startTool('measure')}>
          <Ruler />
          测距
        </button>
        <button title="定位所选对象" onClick={() => locate(focus + 1)}>
          <Focus />
        </button>
        <button title="恢复全景" onClick={() => home(reset + 1)}>
          <RotateCcw />
        </button>
      </div>
      <section className="planLayers card" id="planLayers" aria-label="场景图层" hidden={!layersOpen}>
        {available.map((key) => (
          <label key={key}>
            <input type="checkbox" checked={layers[key]} onChange={() => toggleLayer(key)} />
            {layerNames[key]}
          </label>
        ))}
        <button disabled={!hidden} onClick={() => setLayers(defaultLayers)}>
          全部显示
        </button>
        <small>仅影响画布显示和拾取，底图中的轮廓随底图显隐。隐藏对象仍参与校验。</small>
      </section>
      <div className="planGrid" data-compact={compact}>
        {fleet && plan.jobs.length < 2 && (
          <section className="fleetStart" role="status">
            <div>
              <strong>还差 {2 - plan.jobs.length} 辆车，才能开始多车测试</strong>
              <small>
                {plan.jobs.length
                  ? '已保留车 1 的起点、车型和导航配置。下一步在画布中选择第 2 辆车的起点。'
                  : '多车任务至少需要两辆车。请先在画布上放置车辆。'}
              </small>
            </div>
            <button
              className="primary"
              onClick={() => {
                openProperties()
                select('car' + car)
                startTool('vehicle')
              }}
            >
              <Plus />
              放置车 {plan.jobs.length + 1}
            </button>
          </section>
        )}
        <section id="planObjects" hidden={!showTree} className="objectTree card" aria-label="场景对象">
          <div className="objectHeading">
            <h3>场景对象</h3>
            <span aria-live="polite">
              {search ? `${matches} / ` : ''}
              {objects.length}
            </span>
          </div>
          <div className="objectSearch">
            <Search aria-hidden="true" />
            <input
              type="search"
              value={query}
              onChange={(e) => setQuery(e.target.value)}
              aria-label="搜索场景对象"
              placeholder="名称、类型或车型"
            />
          </div>
          <div className="objectGroups" ref={tree}>
            {!groups.length && (
              <div className="objectEmpty">
                {search ? '没有匹配的对象' : '暂无对象'}
                {search && <button onClick={() => setQuery('')}>清除搜索</button>}
              </div>
            )}
            {groups.map(({ name, prefix, items, Icon }) => (
              <details open key={prefix + (search ? '-search' : '')} className="objectGroup">
                <summary>
                  <ChevronRight aria-hidden="true" />
                  {name}
                  {!layers[prefix] && <EyeOff aria-label="已隐藏" />}
                  <span>{items.length}</span>
                </summary>
                <div className="objectItems">
                  {items.map((m) => (
                    <button
                      key={m.key}
                      aria-pressed={active === m.key}
                      title={`${m.title} · ${m.detail}${m.bad ? ' · 请检查' : ''}`}
                      onClick={() => {
                        pick(m.key)
                        openProperties()
                        locate((n) => n + 1)
                      }}
                    >
                      <Icon style={{ color: m.color }} aria-hidden="true" />
                      <span>
                        {m.title}
                        <small>{m.detail}</small>
                      </span>
                      {m.bad ? (
                        <TriangleAlert aria-label="请检查" />
                      ) : (
                        m.locked && <LockKeyhole aria-label="绑定机台" />
                      )}
                    </button>
                  ))}
                </div>
              </details>
            ))}
          </div>
          {equipment && (
            <button
              className="fixtureEdit"
              aria-pressed={active === 'equipment'}
              onClick={() => pick(active === 'equipment' ? 'car' + car : 'equipment')}
            >
              <Wrench />
              {active === 'equipment' ? '结束设备编辑' : '编辑示例场景设备'}
            </button>
          )}
        </section>
        <div className="stageCard card">
          <div className="planHint">
            {error ||
              live ||
              hiddenHint ||
              (tool === 'select' && active === 'stations'
                ? '在属性中选择自由工位或机台面，再到画布上放置。'
                : tool === 'select' && active === 'equipment'
                  ? '设备编辑已开启。选择车辆或结束编辑即可重新锁定设备。'
                  : hints[tool])}{' '}
            {tool !== 'select' && (
              <button onClick={() => startTool(tool)}>
                {repeatPlacement && ['stop', 'face'].includes(tool) ? '完成放置' : '取消'}
              </button>
            )}
          </div>

          <PlanCanvas
            {...{
              scene,
              matrix,
              flat,
              marks: marks.filter((m) => layers[m.layer]),
              lines,
              active: ['equipment', 'stations', 'traffic'].includes(active) ? active : selected.key,
              tool,
              pick: (key) => {
                setQuery('')
                pick(key)
              },

              equipment: (name, x, y) => {
                pick('equipment')
                moveEquipment(name, x, y)
              },
              face,
              hover,
              commit,
              place,
              focus,
              layers,
              reset,
            }}
          />
          <div className="planFoot">
            <label>
              <input type="checkbox" checked={layers.envelope} onChange={() => toggleLayer('envelope')} />
              包络与转弯范围
            </label>
            <label>
              <input type="checkbox" checked={layers.paths} onChange={() => toggleLayer('paths')} />
              任务连线
            </label>
            <small>虚线表示到站顺序，不代表导航路径</small>
            {!!measurement.length && (
              <button onClick={() => measure([])}>
                距离{' '}
                {Math.hypot(
                  measurement[0][0] - measurement[1][0],
                  measurement[0][1] - measurement[1][1],
                ).toFixed(3)}{' '}
                m ×
              </button>
            )}
          </div>
          <div className={'layoutStatus ' + (issue || error || loadError || notes.length ? 'bad' : '')}>
            {error ||
              issue ||
              loadError ||
              (loading
                ? '正在核对停车空间…'
                : notes.length
                  ? notes.length + ' 项空间提示'
                  : '起点与目标静态检查通过')}
            {!loading &&
              notes.map(({ i, text }, k) => (
                <button key={k} onClick={() => pick('car' + i)}>
                  车 {i + 1} · {text}
                </button>
              ))}
          </div>
        </div>
        <section
          id="planProperties"
          hidden={!showProperties}
          ref={inspector}
          className="planInspector card"
          aria-label="属性检查器"
        >
          {tool === 'vehicle' ? (
            <h3>添加车辆</h3>
          ) : (
            active === selected.key && (
              <div className="propertyHeading">
                <SelectedIcon style={{ color: selected.color }} aria-hidden="true" />
                <div>
                  <small>{objectLayers[selected.layer]}</small>
                  <h3>{selected.title}</h3>
                </div>
                {!layers[selected.layer] && (
                  <button onClick={() => toggleLayer(selected.layer)}>显示图层</button>
                )}
              </div>
            )
          )}
          {(active.startsWith('car') || tool === 'vehicle') && (
            <details open={tool === 'vehicle'}>
              <summary>{members && tool !== 'vehicle' ? '车辆库 · 添加或替换' : '车辆库'}</summary>{' '}
              <label>
                车辆库
                <select value={library} onChange={(e) => chooseModel(+e.target.value)}>
                  {libraryRows.map((r, i) => (
                    <option key={i} value={i}>
                      {r.name} · {title(r.profile)}
                    </option>
                  ))}
                </select>
              </label>
              <button
                draggable
                onDragStart={(e) => e.dataTransfer.setData('text/plain', 'mrp-car')}
                disabled={!!plan.supply || plan.jobs.length >= 9}
                onClick={() => useTool('vehicle')}
              >
                {tool === 'vehicle' ? '请在画布点击起点' : '拖入画布或点击添加'} · {title(source.profile)}
              </button>
              {members && tool !== 'vehicle' && (
                <button
                  onClick={() => {
                    if (confirm('用车辆库所选车型及导航配置替换本车，保留路线和起点？'))
                      fleetEdit({
                        profiles: setAt(profiles, car, source.profile),
                      })
                  }}
                >
                  应用所选车型
                </button>
              )}
            </details>
          )}
          {tool === 'vehicle' ? (
            <small>在画布上点选新车起点，再设置临时终点。</small>
          ) : active === 'traffic' ? (
            <>
              <h3>划定通行区域</h3>
              <small>禁行区对所有车辆生效。交叉口、通道和退让位用于多车调度。</small>
              <div className="areaTools">
                {['keep', 'junction', 'lane_x', 'lane_y'].map((k) => (
                  <button
                    key={k}
                    aria-pressed={tool === 'zone' && kind === k}
                    onClick={() => {
                      zoneType(k)
                      useTool('zone')
                    }}
                  >
                    {kinds[k]}
                  </button>
                ))}
              </div>
              {members && (
                <button
                  disabled={bays.length >= 16}
                  className={tool === 'bay' ? 'primary' : ''}
                  onClick={() => startTool('bay')}
                >
                  添加退让位
                </button>
              )}
              <small>选好区域类型后在画布拖出矩形。点已有区域可调整边界或删除。</small>
            </>
          ) : active === 'equipment' ? (
            <>
              <h3>设备布局</h3>
              <button onClick={() => pick('car' + car)}>
                <LockKeyhole />
                结束布局编辑并锁定设备
              </button>
              {equipment}
            </>
          ) : active === 'stations' ? (
            <>
              <h3>添加工位 · {stops.length} / 24</h3>
              <label className="toggle">
                <input type="checkbox" checked={repeatPlacement} onChange={(e) => repeat(e.target.checked)} />
                连续放置多个工位
              </label>
              {repeatPlacement && (
                <small>选好类型后连续点选，按 Esc 完成。选中工位即可修改名称和朝向。</small>
              )}
              <button
                disabled={stops.length >= 24}
                className={tool === 'stop' ? 'primary' : ''}
                onClick={() => startTool('stop')}
              >
                自由工位 · 在地面选点
              </button>
              {!!scene.faces.length && (
                <button
                  disabled={stops.length >= 24}
                  className={tool === 'face' ? 'primary' : ''}
                  onClick={() => startTool('face')}
                >
                  机台面 · 点选黄色标记
                </button>
              )}
              {stopPanel(-1, (i) => pick(i < 0 ? 'stations' : 'stop' + i))}
            </>
          ) : (
            <>
              {zone ? (
                <>
                  {zone.kind !== 'keep' && (
                    <label>
                      交通区类型
                      <select
                        value={zone.kind}
                        onChange={(e) =>
                          fleetEdit({
                            zones: setAt(plan.zones, index, { ...plan.zones[index], kind: e.target.value }),
                          })
                        }
                      >
                        {Object.entries(kinds)
                          .filter(([k]) => k !== 'keep')
                          .map(([k, v]) => (
                            <option value={k} key={k}>
                              {v}
                            </option>
                          ))}
                      </select>
                    </label>
                  )}
                  <div className="propertySection">
                    区域边界 <span>{description(selected)}</span>
                  </div>
                  <div className="boundsRow">
                    {zone.bounds.map((n, k) => (
                      <Numeric
                        key={selected.key + k}
                        value={n}
                        label={['最小 X', '最小 Y', '最大 X', '最大 Y'][k] + ' (m)'}
                        step={0.05}
                        set={(v) => updateArea(index, setAt(zone.bounds, k, v))}
                      />
                    ))}
                  </div>
                  <small>
                    {zone.kind === 'keep'
                      ? '全部导航试验使用禁行地图，原始地图保持不变。'
                      : '仅多车任务启用通行协调，通道允许同向跟车。'}
                  </small>
                  <button
                    onClick={() => {
                      if (index < plan.zones.length)
                        fleetEdit({ zones: plan.zones.filter((_, k) => k !== index) })
                      else edit({ keepouts: keep.filter((_, k) => k !== index - plan.zones.length) })
                      pick('car' + car)
                    }}
                  >
                    <Trash2 />
                    移除区域
                  </button>
                </>
              ) : (
                <>
                  {!selected.locked && (
                    <>
                      <div className="propertySection">地图位姿</div>
                      <div className="poseRow">
                        {selected.pose.map((v, k) => (
                          <Numeric
                            key={selected.key + k}
                            label={['X (m)', 'Y (m)', '航向 (°)'][k]}
                            value={k === 2 ? (v * 180) / Math.PI : v}
                            step={k === 2 ? 1 : 0.01}
                            set={(n) =>
                              commit(
                                selected.key,
                                setAt(
                                  selected.pose,
                                  k,
                                  k === 2
                                    ? Math.atan2(Math.sin((n * Math.PI) / 180), Math.cos((n * Math.PI) / 180))
                                    : n,
                                ),
                              )
                            }
                          />
                        ))}
                      </div>
                    </>
                  )}
                  {selected.key.startsWith('bay') ? (
                    <>
                      <small>
                        车队共用 ·
                        持续阻塞时由导航驶入。请放在主通道外，避开出入口和工位。可拖动圆点调整停车朝向。
                      </small>
                      <button
                        onClick={() => {
                          fleetEdit({ bays: bays.filter((_, k) => k !== index) })
                          pick('car' + car)
                        }}
                      >
                        移除退让位
                      </button>
                    </>
                  ) : stop ? (
                    <>
                      {members && (
                        <small>当前按车 {car + 1} 预览。修改工位会同步更新使用它的所有路线。</small>
                      )}
                      {review[car]?.unused[stop.id]?.map((note) => (
                        <div key={note} className="layoutStatus bad">
                          {note}（未加入本车任务）
                        </div>
                      ))}
                      {selected.locked && (
                        <>
                          <div className="propertySection">计算停车中心</div>
                          <small>
                            {!loading && review[car]?.centers[stop.id]
                              ? review[car].centers[stop.id]
                                  .map((v, k) =>
                                    k === 2
                                      ? `${((v * 180) / Math.PI).toFixed(1)}°`
                                      : `${'XY'[k]} ${v.toFixed(3)} m`,
                                  )
                                  .join(' · ')
                              : '停车中心随车身包络及机台净距更新。'}
                          </small>
                        </>
                      )}
                      {members && (
                        <label>
                          预览停车包络
                          <select value={car} onChange={(e) => choose(+e.target.value)}>
                            {displayed.map((v, i) => (
                              <option key={i} value={i}>
                                车 {i + 1} · {title(v)}
                              </option>
                            ))}
                          </select>
                        </label>
                      )}

                      {stopPanel(
                        index,
                        (i) => pick(i < 0 ? 'stations' : 'stop' + i),
                        loading ? undefined : review[car]?.centers[stop.id],
                      )}
                    </>
                  ) : (
                    <>
                      <dl className="propertyFacts">
                        <dt>车型</dt>
                        <dd>{title(vehicle)}</dd>
                        <dt>尺寸</dt>
                        <dd>{vehicle.size.join(' × ')} mm</dd>
                        <dt>导航</dt>
                        <dd>
                          {vehicle.planner.toUpperCase()} / {vehicle.controller.toUpperCase()}
                        </dd>
                        <dt>任务</dt>
                        <dd>
                          {currentRoute
                            ? `${currentRoute.ids.length} 站 · ${currentRoute.cycles} 轮${currentRoute.return_home ? ' · 返航' : ''}`
                            : resetStops
                              ? `${stops.length} 站 · 独立复位`
                              : '临时终点'}
                        </dd>
                      </dl>
                      {selected.key.startsWith('car') && (
                        <button onClick={() => startTool('start')}>点选起点</button>
                      )}

                      {selected.key.startsWith('goal') && (
                        <>
                          <small>临时终点只供本车单次使用。需要复用时可存为工位，在任务设计中选用。</small>
                          <button onClick={() => place(selected.pose, selected.pose, 'stop')}>
                            另存为工位
                          </button>
                        </>
                      )}
                      {!route(car) && !resetStops && (
                        <button onClick={() => startTool('goal')}>移动临时终点</button>
                      )}
                      {!members && (
                        <button
                          onClick={() => {
                            const key = selected.key.startsWith('goal') ? 'goal' : 'start'
                            edit({ [key]: template.draft[key] })
                          }}
                        >
                          恢复模板{selected.key.startsWith('goal') ? '临时终点' : '起点'}
                        </button>
                      )}
                      {members && selected.key.startsWith('car') && (
                        <>
                          <button
                            disabled={plan.supply || plan.jobs.length <= 1}
                            title={
                              plan.jobs.length <= 1
                                ? '多车任务至少保留一辆车，可改用工具栏中的「查看单车方案」'
                                : undefined
                            }
                            onClick={() => {
                              if (!confirm('移除本车和对应任务？')) return
                              const omit = <T,>(a: T[]) => a.filter((_, i) => i !== car)
                              fleetEdit({
                                jobs: omit(plan.jobs),
                                profiles: omit(profiles),
                                routes: omit(routes),
                              })
                              pick('car0')
                            }}
                          >
                            移除本车
                          </button>
                        </>
                      )}
                    </>
                  )}
                </>
              )}
            </>
          )}{' '}
        </section>
      </div>
    </div>
  )
}
