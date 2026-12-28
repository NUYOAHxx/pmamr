import { createPicker } from './usdPicking'
import { useLayoutEffect, useEffect, useMemo, useRef, useState } from 'react'
import * as T from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { sceneFrame, resizeCanvas } from './sceneFrame'
import { Box, Crosshair, FolderOpen, RefreshCw, Scan } from 'lucide-react'
import { api, request, message, type Template } from './api'
import './usd.css'
import { dispose, vehicle, transform } from './Overlay'
import type { AssemblyData } from './VehicleStage'
import type { Props } from './Workspace'
import type { Scene as GridScene, VehicleProfile } from './api'
import { snapshot } from './Advanced'
type Design = {
  project: Props
  binding?: { matrix?: number[]; grid: GridScene }
  issue?: string
  carIndex?: number
  selectCar?: (i: number) => void
}
const geometry = (v: VehicleProfile) =>
  JSON.stringify([
    v.model,
    v.size,
    v.structure,
    v.speed,
    v.motion,
    v.design_physics,
    v.vendor,
    v.robot_plan?.key,
    v.vehicle_source,
  ])
type Placement = {
  key: string
  pose: number[]
  floor: number
  model?: AssemblyData
  mode: string
  active: boolean
  show?: boolean
  margin: number
  commit: (p: number[], path: string) => void
  pick?: () => void
}
const moving = (mode: string) => mode === '放置起点' || mode === '调整朝向'

type Slice = [number, number]
type Shape = {
  kind: string
  size?: number
  radius?: number
  height?: number
  width?: number
  length?: number
  axis?: string
  points?: Slice
  indices?: Slice
  bounds?: [number, number, number, number, number, number]
  index16?: boolean
}
type Item = { path: string; geometry: number; color: number[]; matrices: Slice }
type Stage = {
  region?: [number, number, number]
  overview?: boolean
  file: string
  unit: number
  up: string
  layers: number
  bytes?: number
  prims: number
  hidden: number
  count: number
  issues: number
  warnings: Record<string, number>
  objects: Item[]
  geometries: Shape[]
  anchors: Record<string, number[]>
}
type Asset = { key: string; name: string; folder: string }
type Scene = { data: ArrayBuffer; index: Stage }
const volume = (n: number) =>
  n >= 1024 ** 3 ? (n / 1024 ** 3).toFixed(2) + ' GB' : Math.max(1, Math.round(n / 1024 ** 2)) + ' MB'
type Controls = {
  center: () => number[]
  place: (list: Placement[]) => void
  focus: (key?: string) => void
  select: (i: number, zoom?: boolean) => void
  frame: (top: boolean) => void
  isolate: (i: number) => void
  wire: (on: boolean) => void
  setEditable: (on: boolean) => void
}
function shape(s: Shape, data: ArrayBuffer) {
  let g: T.BufferGeometry
  switch (s.kind) {
    case 'Mesh': {
      g = new T.BufferGeometry()
      const [p, n] = s.points!,
        [i, m] = s.indices!
      if (s.bounds) {
        g.setAttribute('position', new T.BufferAttribute(new Int16Array(data, p, n), 3, true))
        g.userData.bounds = s.bounds
      } else {
        g.setAttribute('position', new T.BufferAttribute(new Float32Array(data, p, n), 3))
      }
      g.setIndex(
        new T.BufferAttribute(s.index16 ? new Uint16Array(data, i, m) : new Uint32Array(data, i, m), 1),
      )
      g.computeVertexNormals()
      return g
    }
    case 'Cube':
      return new T.BoxGeometry(s.size, s.size, s.size)
    case 'Sphere':
      return new T.SphereGeometry(s.radius, 28, 16)
    case 'Capsule':
      g = new T.CapsuleGeometry(s.radius, s.height, 8, 24)
      break
    case 'Cone':
      g = new T.ConeGeometry(s.radius, s.height, 32)
      break
    case 'Plane':
      g = new T.PlaneGeometry(s.width, s.length).rotateX(-Math.PI / 2)
      break
    default:
      g = new T.CylinderGeometry(s.radius, s.radius, s.height, 32)
  }
  if (s.axis === 'X') g.rotateZ(-Math.PI / 2)
  else if (s.axis !== 'Y') g.rotateX(Math.PI / 2)
  return g
}

export function populate(root: T.Group, { data, index }: Scene) {
  root.scale.setScalar(index.unit)
  if (index.up === 'Y') root.rotation.x = Math.PI / 2
  const material = new T.MeshStandardMaterial({ roughness: 0.82, metalness: 0.025, side: T.DoubleSide })
  const geometries = index.geometries.map((s) => shape(s, data))
  // Quantized meshes carry local bounds [cx, cy, cz, sx, sy, sz]; fold that dequantizing
  // scale/translation into every instance matrix so vertex data stays 16-bit.
  const dequant = geometries.map((g) => {
    const b = g.userData.bounds as Shape['bounds']
    return b ? new T.Matrix4().makeScale(b[3], b[4], b[5]).setPosition(b[0], b[1], b[2]) : undefined
  })
  // Batch native USD instance proxies, point instances and repeated primitives into shared draws.
  const batches = new Map<number, number[]>(),
    draws: T.InstancedMesh[] = [],
    boxes: T.Box3[] = []
  index.objects.forEach((item, i) => {
    if (!batches.has(item.geometry)) batches.set(item.geometry, [])
    batches.get(item.geometry)!.push(i)
  })
  const mat = new T.Matrix4(),
    rgb = new T.Color()
  for (const [geo, ids] of batches) {
    const geometry = geometries[geo],
      dq = dequant[geo]
    geometry.computeBoundingBox()
    const size = ids.reduce((a, i) => a + index.objects[i].matrices[1] / 16, 0)
    const mesh = new T.InstancedMesh(geometry, material, size),
      owners = new Uint32Array(size)
    mesh.userData.owners = owners
    let n = 0
    for (const id of ids) {
      const item = index.objects[id],
        [offset, count] = item.matrices
      const values = new Float32Array(data, offset, count),
        bounds = new T.Box3(),
        tmp = new T.Box3()
      rgb.fromArray(item.color)
      for (let k = 0; k < count; k += 16) {
        mat.fromArray(values, k)
        if (dq) mat.multiply(dq)
        mesh.setMatrixAt(n, mat)
        mesh.setColorAt(n, rgb)
        owners[n++] = id
        bounds.union(tmp.copy(geometry.boundingBox!).applyMatrix4(mat))
      }
      boxes[id] = bounds
    }
    draws.push(mesh)
    root.add(mesh)
  }
  root.updateWorldMatrix(true, true)
  const total = new T.Box3()
  for (const box of boxes) total.union(box.applyMatrix4(root.matrixWorld))
  return { material, geometries, draws, boxes, total, rgb, dequant }
}
export function decode(data: ArrayBuffer): Scene {
  if (data.byteLength < 4) throw new Error('USD 数据不完整')
  const n = new DataView(data).getUint32(data.byteLength - 4, true)
  if (n > data.byteLength - 4) throw new Error('USD 索引长度无效')
  const index = JSON.parse(new TextDecoder().decode(new Uint8Array(data, data.byteLength - 4 - n, n)))
  if (index.format !== 2) throw new Error('USD 几何格式不兼容，请更新并重启 Studio 后刷新页面')
  return { data, index }
}
function viewport(
  el: HTMLDivElement,
  { data, index }: Scene,
  pick: (i: number) => void,
  locate: (v: string) => void,
  editable = true,
) {
  let canPick = editable
  const renderer = new T.WebGLRenderer({ antialias: true }),
    canvas = renderer.domElement
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2))
  renderer.setClearColor(0xf5f5f7)
  el.append(canvas)
  const scene = new T.Scene(),
    root = new T.Group(),
    camera = new T.PerspectiveCamera(38, 1, 0.01, 1000)
  camera.up.set(0, 0, 1)
  const controls = new OrbitControls(camera, canvas)
  controls.screenSpacePanning = true
  const sun = new T.DirectionalLight(0xffffff, 2.05)
  sun.position.set(-3, -4, 8)
  scene.add(root, sun, new T.HemisphereLight(0xffffff, 0xd2d2d7, 1.85))
  const { material, geometries, draws, boxes, total, rgb, dequant } = populate(root, { data, index })
  const ext = total.getSize(new T.Vector3())
  locate(
    ext
      .toArray()
      .map((v) => v.toFixed(2))
      .join(' × ') + ' m',
  )
  const helper = new T.Box3Helper(new T.Box3(), 0xbf4800)
  helper.visible = false
  scene.add(helper)
  const { render, cancel: cancelFrame } = sceneFrame(() => renderer.render(scene, camera))
  const contextLost = (e: Event) => {
    e.preventDefault()
    el.dataset.lost = '1'
  }
  const contextRestored = () => {
    delete el.dataset.lost
    render()
  }
  canvas.addEventListener('webglcontextlost', contextLost)
  canvas.addEventListener('webglcontextrestored', contextRestored)
  const resize = () => {
    const { clientWidth: w, clientHeight: h } = el
    if (!w || !h) return
    resizeCanvas(renderer, w, h)
    camera.aspect = w / h
    camera.updateProjectionMatrix()
    render()
  }
  const fit = (bounds: T.Box3, top = false) => {
    const r = Math.max(0.005, bounds.getSize(new T.Vector3()).length() / 2),
      d = r / Math.sin(T.MathUtils.degToRad(19)) / Math.min(1, camera.aspect)
    bounds.getCenter(controls.target)
    camera.position
      .set(top ? 0 : 0.65, top ? -0.0001 : -1, top ? 1 : 0.78)
      .normalize()
      .multiplyScalar(d)
      .add(controls.target)
    camera.near = Math.max(1e-5, d / 10000)
    camera.far = 10 * (ext.length() + d)
    camera.updateProjectionMatrix()
    controls.update()
    render()
  }
  let isolated = -1,
    solo: T.InstancedMesh | undefined
  const isolate = (id: number) => {
    if (solo) {
      root.remove(solo)
      solo.dispose()
      solo = undefined
    }
    isolated = id
    draws.forEach((m) => (m.visible = id < 0))
    if (id >= 0) {
      const item = index.objects[id],
        [offset, count] = item.matrices
      solo = new T.InstancedMesh(geometries[item.geometry], material, count / 16)
      solo.userData.owners = new Uint32Array(count / 16).fill(id)
      const values = new Float32Array(data, offset, count),
        dq = dequant[item.geometry],
        matrix = new T.Matrix4()
      for (let k = 0, n = 0; k < count; k += 16, n++) {
        matrix.fromArray(values, k)
        if (dq) matrix.multiply(dq)
        solo.setMatrixAt(n, matrix)
      }
      solo.setColorAt(0, rgb.fromArray(item.color))
      for (let n = 1; n < count / 16; n++) solo.setColorAt(n, rgb)
      root.add(solo)
    }
    render()
  }
  const select = (id: number, zoom = false) => {
    if (isolated >= 0 && id !== isolated) isolate(id)
    helper.visible = id >= 0
    if (id >= 0) helper.box.copy(boxes[id])
    if (zoom && id >= 0) fit(boxes[id])
    render()
  }
  const ray = new T.Raycaster(),
    down = new T.Vector2()
  const states = new Map<string, Placement>(),
    cars = new Map<string, T.Group>()
  let drag: number | undefined,
    dragged = '',
    grab: T.Vector2 | undefined
  const held = () => (dragged ? states.get(dragged) : undefined)
  const active = () => [...states.values()].find((p) => p.active)
  const owner = (hit?: T.Intersection) => {
    for (let n = hit?.object ?? null; n; n = n.parent) for (const [k, g] of cars) if (g === n) return k
    return ''
  }
  const build = (p: Placement) => {
    if (!p.model) return undefined
    const car = vehicle(p.model)
    const pivot = new T.Group()
    car.position.set(-p.model.center[0], -p.model.center[1], 0)
    pivot.add(car)
    pivot.userData.body = car
    const [x0, y0, x1, y1] = p.model.envelope
    const [cx, cy] = p.model.center
    const top = p.model.dimensions.envelope_height_mm / 1000 + 0.02
    const outline = (m: number, z: number, color: number, dash: number, gap: number) => {
      const points = [
        [x0 - m, y0 - m],
        [x1 + m, y0 - m],
        [x1 + m, y1 + m],
        [x0 - m, y1 + m],
      ].map(([x, y]) => new T.Vector3(x - cx, y - cy, z))
      const line = new T.LineLoop(
        new T.BufferGeometry().setFromPoints(points),
        new T.LineDashedMaterial({ color, dashSize: dash, gapSize: gap }),
      )
      line.computeLineDistances()
      line.renderOrder = 2
      pivot.add(line)
      return line
    }
    pivot.userData.lines = [outline(0, top, 0x0071e3, 0.05, 0.03)]
    if (p.margin > 0) pivot.userData.lines.push(outline(p.margin, top + 0.01, 0xa14a00, 0.12, 0.07))
    scene.add(pivot)
    return pivot
  }
  const place = (list: Placement[]) => {
    const keys = new Set(list.filter((p) => p.model).map((p) => p.key))
    for (const [k, g] of cars)
      if (!keys.has(k)) {
        dispose(g)
        cars.delete(k)
        states.delete(k)
      }
    material.transparent = list.some((p) => p.mode !== '浏览')
    material.opacity = material.transparent ? 0.48 : 1
    material.depthWrite = !material.transparent
    list.forEach((p) => {
      states.set(p.key, p)
      const held = cars.get(p.key)
      if (p.model && (held?.userData.model !== p.model || held?.userData.margin !== p.margin)) {
        if (held) {
          dispose(held)
          cars.delete(p.key)
        }
        const g = build(p)
        if (g) {
          g.userData.model = p.model
          g.userData.margin = p.margin
          cars.set(p.key, g)
        }
      }
      const car = cars.get(p.key)
      if (!car) return
      if (drag !== undefined && dragged === p.key) return
      car.position.set(p.pose[0], p.pose[1], p.floor)
      car.rotation.z = p.pose[2]
      car.visible = p.show ?? p.mode !== '浏览'
      for (const line of car.userData.lines as T.Object3D[]) line.visible = car.visible
    })
    render()
  }
  // Dashed envelopes are guides, not pick targets (Three's line tolerance is in metres).
  function hitVehicle() {
    const bodies = [...cars.values()].filter((car) => car.visible).map((car) => car.userData.body)
    return ray.intersectObjects(bodies, true)[0]
  }
  function cast(e: PointerEvent) {
    const r = canvas.getBoundingClientRect()
    ray.setFromCamera(
      new T.Vector2((2 * (e.clientX - r.left)) / r.width - 1, 1 - (2 * (e.clientY - r.top)) / r.height),
      camera,
    )
  }
  function move(e: PointerEvent) {
    const state = held(),
      car = dragged ? cars.get(dragged) : undefined
    if (!state || !car || drag !== e.pointerId) return
    cast(e)
    const hit = ray.ray.intersectPlane(new T.Plane(new T.Vector3(0, 0, 1), -state.floor), new T.Vector3())
    if (!hit) return
    if (state.mode === '调整朝向') car.rotation.z = Math.atan2(hit.y - car.position.y, hit.x - car.position.x)
    else if (grab) car.position.set(hit.x + grab.x, hit.y + grab.y, car.position.z)
    else car.position.copy(hit)
    render()
  }
  function begin(e: PointerEvent) {
    down.set(e.clientX, e.clientY)
    if (!e.isPrimary || e.button !== 0) return
    cast(e)
    const hit = hitVehicle()
    const state = hit ? states.get(owner(hit)) : cars.size === 1 ? active() : undefined,
      car = state ? cars.get(state.key) : undefined
    if (!state || !car || !moving(state.mode) || (!hit && state.mode !== '放置起点')) return
    if (hit) state.pick?.()
    const floor = ray.ray.intersectPlane(new T.Plane(new T.Vector3(0, 0, 1), -state.floor), new T.Vector3())
    grab =
      hit && floor && state.mode !== '调整朝向'
        ? new T.Vector2(car.position.x - floor.x, car.position.y - floor.y)
        : undefined
    drag = e.pointerId
    dragged = state.key
    e.stopImmediatePropagation()
    canvas.setPointerCapture(e.pointerId)
    move(e)
  }
  function cancel() {
    const state = held()
    drag = undefined
    dragged = ''
    grab = undefined
    if (state) place([...states.values()])
  }

  const picker = createPicker(renderer, scene, root, camera)
  const end = (e: PointerEvent) => {
    if (drag === e.pointerId && dragged) {
      const state = states.get(dragged),
        car = cars.get(dragged)
      if (state && car) {
        move(e)
        drag = undefined
        dragged = ''
        grab = undefined
        state.commit([car.position.x, car.position.y, car.rotation.z], '')
      }
      drag = undefined
      dragged = ''
      grab = undefined
      return
    }
    if (e.button !== 0 || down.distanceTo(new T.Vector2(e.clientX, e.clientY)) > 4) return
    const rect = canvas.getBoundingClientRect()
    ray.setFromCamera(
      new T.Vector2(
        ((e.clientX - rect.left) * 2) / rect.width - 1,
        1 - ((e.clientY - rect.top) * 2) / rect.height,
      ),
      camera,
    )
    const hit = canPick
      ? picker.pick(solo ? [solo] : draws, ray, e, active()?.mode === '创建工位')
      : undefined
    const body = hitVehicle()
    if (body) {
      const key = owner(body)
      if (key) states.get(key)?.pick?.()
    }
    if (hit) {
      const id = hit.id
      const state = active()
      if (state?.mode === '创建工位' && hit.normal && hit.point) {
        const normal = hit.normal
        if (Math.abs(normal.z) > 0.2) {
          window.alert('请选择近似竖直的机台停靠面')
          return
        }
        state.commit([hit.point.x, hit.point.y, Math.atan2(-normal.y, -normal.x)], index.objects[id].path)
      }
      pick(id)
      select(id)
    }
  }
  canvas.addEventListener('pointerdown', begin, true)
  canvas.addEventListener('pointermove', move)
  canvas.addEventListener('pointercancel', cancel)
  canvas.addEventListener('pointerup', end)
  const observer = new ResizeObserver(resize)
  observer.observe(el)
  controls.addEventListener('change', render)
  resize()
  const view = total.clone()
  if (index.region) {
    const [x, y, width] = index.region
    view.min.set(x - width / 2, y - width / 2, total.min.z)
    view.max.set(x + width / 2, y + width / 2, Math.min(total.max.z, total.min.z + width))
  }
  fit(view)
  return {
    center: () => controls.target.toArray(),
    place,
    focus: (key?: string) => {
      const target = key ? cars.get(key) : active() && cars.get(active()!.key)
      if (!target) return
      fit(new T.Box3().setFromObject(target).expandByScalar(0.25), true)
    },
    select,
    isolate,
    frame: (top: boolean) => fit(isolated >= 0 ? boxes[isolated] : view, top),
    wire: (on: boolean) => {
      material.wireframe = on
      render()
    },
    setEditable: (on: boolean) => {
      canPick = on
    },
    dispose: () => {
      for (const g of cars.values()) dispose(g)
      cars.clear()
      states.clear()
      observer.disconnect()
      controls.dispose()
      canvas.removeEventListener('pointerdown', begin, true)
      canvas.removeEventListener('pointermove', move)
      canvas.removeEventListener('pointercancel', cancel)
      canvas.removeEventListener('pointerup', end)
      canvas.removeEventListener('webglcontextlost', contextLost)
      canvas.removeEventListener('webglcontextrestored', contextRestored)
      geometries.forEach((g) => g.dispose())
      draws.forEach((m) => m.dispose())
      solo?.dispose()
      helper.dispose()
      material.dispose()
      picker.dispose()
      cancelFrame()
      renderer.dispose()
      renderer.forceContextLoss()
      canvas.remove()
    },
  }
}

function Inspection({
  readCenter,
  scene,
  apply,
  project,
  binding,
  issue,
  carIndex,
  selectCar,
}: Design & { scene: Scene; apply?: () => void; readCenter: { current: Controls['center'] | null } }) {
  const host = useRef<HTMLDivElement>(null),
    controls = useRef<Controls | null>(null),
    [error, warn] = useState(''),
    [extent, locate] = useState('')
  const [selection, pick] = useState(-1),
    [filter, search] = useState(''),
    [page, go] = useState(0),
    [solo, isolate] = useState(false),
    [wire, mesh] = useState(false),
    [light, setLight] = useState(false)
  const s = scene.index,
    item = s.objects[selection]
  const readonly = light
  useLayoutEffect(() => {
    try {
      pick(-1)
      go(0)
      isolate(false)
      warn('')
      const v = viewport(host.current!, scene, pick, locate, !readonly)
      v.wire(wire)
      controls.current = v
      readCenter.current = v.center
      return () => {
        readCenter.current = null
        v.dispose()
        controls.current = null
      }
    } catch (e) {
      warn('三维视口初始化失败，请检查 WebGL 2 和显存。' + message(e))
    }
  }, [scene])
  useEffect(() => {
    controls.current?.setEditable(!readonly)
  }, [readonly])
  const { draft: d, edit, template } = project
  const clearance = Math.max(0, d.static_clearance_m ?? template.clearance)
  const [mode, change] = useState('浏览'),
    [models, setModels] = useState<Record<string, AssemblyData>>({}),
    [problem, report] = useState('')
  const [local, stage] = useState([0, 0, 0]),
    [floor, level] = useState(0)
  const matrix = binding?.matrix
  const modes = matrix ? (readonly ? ['浏览'] : ['浏览', '创建工位']) : ['浏览', '放置起点', '调整朝向'],
    active = modes.includes(mode) ? mode : '浏览'
  const plan = d.fleet_plan,
    jobs = plan?.jobs ?? []
  const fleet = !!matrix && d.mode === 'fleet' && jobs.length > 0
  const displayed = useMemo(
    () => (fleet ? (plan?.profiles ?? jobs.map(() => snapshot(d))) : [snapshot(d)]),
    [fleet, plan?.profiles, jobs.length, d],
  )
  const car = Math.min(Math.max(carIndex ?? 0, 0), displayed.length - 1)
  const keys = displayed.map(geometry)
  const pose = (i: number) =>
    matrix ? transform((fleet ? jobs[i] : d.start)?.slice(0, 3) ?? d.start, matrix, true) : local
  const enabled = active !== '浏览'
  useEffect(() => {
    if (!enabled && !matrix) return
    const c = new AbortController()
    report('')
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
        if (!c.signal.aborted) setModels(Object.fromEntries(data))
      })
      .catch((e) => {
        if (!c.signal.aborted) report(message(e))
      })
    return () => c.abort()
  }, [enabled, !!matrix, fleet, keys.join('|'), d.source])
  useEffect(() => {
    const commit = (p: number[], path: string) => {
      if (!matrix) {
        stage(p)
        return
      }
      const v = transform(p, matrix)
      if (active === '创建工位') {
        const stops = d.stops ?? []
        if (stops.length >= 24) {
          report('工位数量已达到 24')
          return
        }
        const base = { gap_mm: Math.max(120, clearance * 1000 + 20), side: 'front' }
        if (template.synthetic) {
          const face = binding!.grid.faces
            .filter((f) => f.machine_root === path || path.startsWith(f.machine_root + '/'))
            .sort(
              (a, b) =>
                Math.hypot(a.station_map[0] - v[0], a.station_map[1] - v[1]) -
                Math.hypot(b.station_map[0] - v[0], b.station_map[1] - v[1]),
            )[0]
          if (!face) {
            report('请选择 FAB 机台表面')
            return
          }
          if (stops.some((s) => s.face === face.id)) {
            report('此停靠面已添加')
            return
          }
          edit({ stops: [...stops, { ...base, id: face.id, face: face.id, gap_mm: face.gap_mm }] })
        } else {
          const root = binding!.grid.roots.find((r) => path === r || path.startsWith(r + '/'))
          if (!root) {
            report('所选对象不属于已审核机台')
            return
          }
          let n = 1
          while (stops.some((s) => s.id === 'S' + n)) n++
          edit({ stops: [...stops, { ...base, id: 'S' + n, machine_root: root, station_map: v }] })
        }
        report('已添加，请复核停靠方向和净距')
        return
      }
      stage(v.map((n) => +n.toFixed(5)))
    }
    controls.current?.place(
      displayed.map((_, i) => ({
        key: 'car' + i,
        pose: pose(i),
        floor: matrix ? binding!.grid.floor : floor,
        model: models[keys[i]],
        mode: active,
        active: i === car,
        show: !!matrix || enabled,
        margin: clearance,
        pick: () => selectCar?.(i),
        commit,
      })),
    )
  })
  const matches = useMemo(
    () =>
      s.objects
        .map((v, i) => ({ v, i }))
        .filter(({ v }) => v.path.toLowerCase().includes(filter.trim().toLowerCase())),
    [filter, s],
  )
  return (
    <div className="workspace usdViewer">
      <div>
        <section className="card padded">
          <div className="usdRow">
            <div className="segment">
              {modes.map((m) => (
                <button
                  key={m}
                  className={m === active ? 'selected' : ''}
                  aria-pressed={m === active}
                  onClick={() => {
                    change(m)
                    report('')
                  }}
                >
                  {m === '放置起点' ? '试摆车辆' : m}
                </button>
              ))}
            </div>
            <label
              className="toggle usdLight"
              title="关闭三维创建工位与画布点选，只保留真实几何显示和试摆车辆"
            >
              <input
                type="checkbox"
                checked={light}
                onChange={(e) => {
                  setLight(e.target.checked)
                  if (e.target.checked) change('浏览')
                  report('')
                }}
              />
              仅展示
            </label>
            {fleet && (
              <div className="segment" aria-label="选择车辆">
                {displayed.map((_, i) => (
                  <button
                    key={i}
                    title={'选中车 ' + (i + 1)}
                    className={i === car ? 'selected' : ''}
                    onClick={() => {
                      change('浏览')
                      selectCar?.(i)
                    }}
                  >
                    车 {i + 1}
                  </button>
                ))}
              </div>
            )}
            {apply && Object.keys(s.anchors).length > 0 && (
              <button className="anchorImport" onClick={apply}>
                读取 {Object.keys(s.anchors).length} 个锚点并试算配准
              </button>
            )}
            {enabled && !matrix && (
              <label className="inline">
                地面 Z（m）
                <input
                  type="number"
                  step=".1"
                  defaultValue={floor}
                  onChange={(e) => level(+e.target.value)}
                />
              </label>
            )}
            {(enabled || matrix) && (
              <button
                className="usdFocus"
                disabled={!models[keys[car]]}
                onClick={() => controls.current?.focus()}
              >
                定位车辆
              </button>
            )}
          </div>
          <p className="usdHint">
            {readonly
              ? enabled
                ? '仅展示：可试摆车辆，坐标不写入项目。'
                : fleet
                  ? '仅展示：选车核对各车位置，改位置请回「场景与任务」画布。'
                  : '仅展示：已关闭三维创建工位与画布点选；可用右侧列表选件查看，工位与车辆位置在「场景与任务」画布调整。'
              : enabled
                ? matrix
                  ? '选取机台竖直面创建工位，坐标写入当前项目。'
                  : '独立试摆，坐标不写入项目。'
                : fleet
                  ? '选车核对各车位置，改位置请回「场景与任务」画布。'
                  : '点击对象查看 Prim 路径，也可在右侧列表搜索。'}{' '}
            {fleet && (
              <>
                {displayed.length} 辆车 · {models[keys[car]] ? '车辆几何已读取。' : '正在读取车辆几何…'}{' '}
              </>
            )}
            虚线为车体包络与静态净距 {(clearance * 1000).toFixed(0)} mm（{d.static_clearance_m != null ? '项目覆盖' : '取自场景配置'}）。
            <span className="usdPose">
              世界坐标{' '}
              {pose(car)
                .map((n) => n.toFixed(3))
                .join(' / ')}
              （m、rad）
            </span>
          </p>
          {matrix && issue && <p className="alert">{issue}</p>}
          {problem && (
            <p className="usdHint" role="alert">
              {problem}
            </p>
          )}
        </section>
        <section className="card">
          <div className="bar">
            <h3>
              <Box />
              {s.file}
            </h3>
            <div className="segment">
              <button onClick={() => controls.current?.frame(false)}>全景</button>
              <button onClick={() => controls.current?.frame(true)}>俯视</button>
              <button
                className={wire ? 'selected' : ''}
                aria-pressed={wire}
                onClick={() => {
                  mesh(!wire)
                  controls.current?.wire(!wire)
                }}
              >
                线框
              </button>
            </div>
          </div>
          <div className="usdCanvas" ref={host}>
            {error && <div className="alert">{error}</div>}
          </div>
          <div className="bar">
            <small>
              {readonly
                ? enabled
                  ? '拖动车辆试摆 · 右键平移 · 滚轮缩放'
                  : '左键旋转 · 右键平移 · 滚轮缩放 · 仅展示，点击选件已关闭'
                : enabled
                  ? active === '创建工位'
                    ? '选取表面后写入工位 · 右键平移 · 滚轮缩放'
                    : '拖动车辆试摆 · 右键平移 · 滚轮缩放'
                  : '左键旋转 · 右键平移 · 滚轮缩放 · 点击选择'}
            </small>
            <b>{extent}</b>
          </div>
          <div className="usdSelection">
            <code>{item ? item.path : '选择一个场景对象以查看对应 Prim 路径'}</code>
            <button disabled={!item} onClick={() => controls.current?.select(selection, true)}>
              <Crosshair />
              定位
            </button>
            <button
              disabled={!item}
              onClick={() => {
                controls.current?.isolate(solo ? -1 : selection)
                isolate(!solo)
                controls.current?.frame(false)
              }}
            >
              {solo ? '显示全部' : '单独查看'}
            </button>
          </div>
        </section>
        <details className="card padded readReport" open={s.issues > 0}>
          <summary>
            <h3>
              <Scan />
              场景读取报告
            </h3>
            <small>
              {s.layers} 个组合层 · {s.prims.toLocaleString()} 个 Prim · {s.count.toLocaleString()}{' '}
              {s.overview ? '个外廓' : '个可视几何实例'} · {s.hidden} 个隐藏或辅助对象
            </small>
          </summary>
          {s.region && (
            <p>
              局部范围 · 中心 ({s.region[0]}, {s.region[1]}) m · 边长 {s.region[2]}{' '}
              m。跨界对象可能超出范围，区外物体未完整加载。
            </p>
          )}
          {s.region && s.overview ? (
            <p>标准分区保留基本图元，网格以定向包围盒代替。切换局部精细后可复核真实表面。</p>
          ) : s.overview ? (
            <p>概览按文件中的预计算边界绘制，可能省略没有外廓的对象。不可用于碰撞判定。</p>
          ) : (
            <p>
              原始向上轴 {s.up} · 每单位 {s.unit} m。按默认时间和当前变体读取，显示网格表面及基础色，不还原
              MDL、纹理、动画或仿真效果。
            </p>
          )}
          {s.issues > 0 && (
            <div className="alert">
              预览不完整 · 共 {s.issues} 项读取提示。
              {Object.entries(s.warnings).map(([k, n]) => (
                <p key={k}>
                  {k} × {n}
                </p>
              ))}
            </div>
          )}
          {Object.keys(s.anchors).length > 0 && (
            <>
              <h3>USD 锚点 · 世界坐标（m）</h3>
              {Object.entries(s.anchors).map(([k, v]) => (
                <p key={k}>
                  {k}　{v.map((n) => n.toFixed(5)).join(' / ')}
                </p>
              ))}
            </>
          )}
        </details>
      </div>
      <section className="card inspector">
        <div>
          <h3>可视对象 · {matches.length}</h3>
          <input
            type="search"
            value={filter}
            placeholder="搜索名称或 Prim 路径"
            onChange={(e) => {
              search(e.target.value)
              go(0)
            }}
          />
          <div className="usdList">
            {!matches.length && (
              <p className="usdEmpty">没有匹配的对象。换个路径关键字，或清空搜索后重新选择。</p>
            )}
            {matches.slice(page * 40, page * 40 + 40).map(({ v, i }) => (
              <button
                key={i}
                title={v.path}
                className={i === selection ? 'chosen' : ''}
                onClick={() => {
                  pick(i)
                  controls.current?.select(i, true)
                }}
              >
                <strong>{v.path.split('/').at(-1)}</strong>
                <small>
                  {s.geometries[v.geometry].kind} · {v.matrices[1] / 16} 件
                </small>
              </button>
            ))}
          </div>
          <div className="bar">
            <button disabled={page === 0} onClick={() => go(page - 1)}>
              上页
            </button>
            <small>
              {page + 1} / {Math.max(1, Math.ceil(matches.length / 40))}
            </small>
            <button disabled={(page + 1) * 40 >= matches.length} onClick={() => go(page + 1)}>
              下页
            </button>
          </div>
        </div>
      </section>
    </div>
  )
}

export default function UsdView({
  asset: key,
  openFiles = false,
  chooseAsset: choose,
  template,
  transfer,
  project,
  binding,
  issue,
  carIndex,
  selectCar,
}: Design & {
  openFiles?: boolean
  asset: string
  chooseAsset: (key: string) => void
  template: Template
  transfer?: (anchors: Record<string, number[]>) => void
}) {
  const readCenter = useRef<Controls['center'] | null>(null)
  const [width, setWidth] = useState(10)
  const [coords, setCoords] = useState(['0', '0'])
  const [quality, qualityFor] = useState<{ key: string; mode: string; center?: number[]; width?: number }>({
    key,
    mode: 'auto',
  })
  const [pending, setPending] = useState(false)
  function region(mode: string, center = readCenter.current?.() ?? coords.map(Number)) {
    const xy = center.slice(0, 2).map((n) => Number(n.toFixed(4)))
    setCoords(xy.map(String))
    stop(false)
    qualityFor({ key, mode, center: xy, width })
    reload((n) => n + 1)
  }
  const detail = quality.key === key ? quality.mode : 'auto'
  const query =
    quality.key === key && quality.center
      ? `&x=${quality.center[0]}&y=${quality.center[1]}&width=${quality.width}`
      : ''
  const [stopped, stop] = useState(false)
  const [progress, setProgress] = useState('')
  const [library, list] = useState<Asset[]>([]),
    [revision, reload] = useState(0),
    [scene, load] = useState<Scene>(),
    [error, warn] = useState(''),
    [picking, pick] = useState(false)
  useEffect(() => {
    api<Asset[]>('usd')
      .then(list)
      .catch((e) => warn(message(e)))
  }, [])
  useLayoutEffect(() => {
    const ctrl = new AbortController()
    if (!query || quality.key !== key) load(undefined)
    setPending(!stopped)
    warn('')
    setProgress('')
    if (stopped) return
    const read = async () => {
      const r = await request('usd/' + key + '?detail=' + detail + query, undefined, ctrl.signal)
      const total = Number(r.headers.get('content-length') ?? 0)
      if (!r.body || !total) return r.arrayBuffer()
      const bytes = new Uint8Array(total),
        reader = r.body.getReader()
      let got = 0
      for (;;) {
        const { value, done } = await reader.read()
        if (done) break
        if (got + value.length > total) throw new Error('USD 响应长度与声明不符')
        bytes.set(value, got)
        got += value.length
        if (!ctrl.signal.aborted)
          setProgress(
            `正在读取 USD 场景… ${Math.floor((got / total) * 100)}%（${volume(got)} / ${volume(total)}）`,
          )
      }
      setProgress('')
      return got === total ? bytes.buffer : bytes.slice(0, got).buffer
    }
    read()
      .then((data) => {
        if (ctrl.signal.aborted) return
        load(decode(data))
      })
      .catch((e) => {
        if (!ctrl.signal.aborted) warn(message(e))
      })
      .finally(() => {
        if (!ctrl.signal.aborted) setPending(false)
      })
    return () => ctrl.abort()
  }, [key, revision, detail, query, stopped])
  const open = async () => {
    pick(true)
    try {
      const file = await api<Asset>('usd/pick', {})
      list((old) => [...old.filter((a) => a.key !== file.key), file])
      stop(false)
      qualityFor({ key: file.key, mode: 'auto' })
      choose(file.key)
      reload((n) => n + 1)
    } catch (e) {
      warn(message(e))
    } finally {
      pick(false)
    }
  }
  return (
    <div className="usdLibrary">
      <div className="usdTools card">
        <label className="usdQuality">
          读取方式
          <select
            value={detail}
            onChange={(e) => {
              stop(false)
              const mode = e.target.value
              if (mode === 'standard' || mode === 'local') region(mode)
              else qualityFor({ key, mode })
            }}
          >
            <option value="auto">自动 · 大场景优先概览</option>
            <option value="overview">外廓概览 · 不加载载荷层</option>
            <option value="standard">标准分区 · 基本图元与网格外廓</option>
            <option value="local">局部精细 · 真实表面</option>
            <option value="full">整场精细读取 · 包含载荷层</option>
          </select>
        </label>
        <label className="usdSource">
          场景文件
          <select
            value={key}
            onChange={(e) => {
              stop(false)
              qualityFor({ key: e.target.value, mode: 'auto' })
              choose(e.target.value)
            }}
          >
            <option value={template.draft.source}>项目源文件 · {template.usd.split('/').at(-1)}</option>
            {library.map((a) => (
              <option key={a.key} value={a.key}>
                {a.folder} / {a.name}
              </option>
            ))}
          </select>
        </label>
        <div className="usdToolActions">
          {pending && <button onClick={() => stop(true)}>取消读取</button>}
          <button className="primary" disabled={picking} onClick={open}>
            <FolderOpen />
            {picking ? '等待选择…' : '打开 USD 文件'}
          </button>
          <button
            onClick={() => {
              stop(false)
              reload(revision + 1)
            }}
          >
            <RefreshCw />
            重新读取
          </button>
        </div>
        <div className="usdRegion">
          <label>
            分区边长
            <select value={width} onChange={(e) => setWidth(+e.target.value)}>
              {[5, 10, 20, 40, 80].map((n) => (
                <option key={n} value={n}>
                  {n} m
                </option>
              ))}
            </select>
          </label>
          <button disabled={!scene || pending} onClick={() => region('standard')}>
            中心标准预览
          </button>
          <button disabled={!scene || pending} onClick={() => region('local')}>
            精读视图中心
          </button>
          <details>
            <summary>按坐标加载</summary>
            <form
              onSubmit={(e) => {
                e.preventDefault()
                region('local', coords.map(Number))
              }}
            >
              {coords.map((v, i) => (
                <label key={i}>
                  {i ? 'Y' : 'X'} (m)
                  <input
                    type="number"
                    required
                    step="any"
                    min={-1e9}
                    max={1e9}
                    value={v}
                    onChange={(e) => setCoords(coords.map((n, j) => (j === i ? e.target.value : n)))}
                  />
                </label>
              ))}
              <button disabled={pending}>局部精细</button>
            </form>
          </details>
          <small role="status">
            {pending
              ? progress || '正在组合场景…'
              : stopped
                ? '已取消读取'
                : scene?.index.region
                  ? `${scene.index.overview ? '标准分区' : '局部精细'} · 中心 (${scene.index.region.slice(0, 2).join(', ')}) m · 边长 ${scene.index.region[2]} m`
                  : '平移画面或从列表定位对象，再按视图中心加载。'}
          </small>
          {(scene?.index.region || query) && (
            <button
              onClick={() => {
                stop(false)
                qualityFor({ key, mode: 'overview' })
              }}
            >
              返回全景
            </button>
          )}
        </div>
        <small className="usdNote">
          {scene?.index.overview
            ? '外廓仅用于定位。选取真实表面可用局部精细，导入配准锚点需整场精细读取。'
            : key !== template.draft.source
              ? '正在预览其他文件，不会替换项目场景。'
              : '精细读取需要更多内存，超大场景建议先查看概览。仅可为可信文件创建工位。'}
        </small>
      </div>
      {key !== template.draft.source && (
        <button className="usdBack" onClick={() => choose(template.draft.source)}>
          切回项目源文件
        </button>
      )}
      {error && <div className="alert">{error}</div>}
      {scene ? (
        <Inspection
          key={key}
          readCenter={readCenter}
          project={project}
          issue={issue}
          carIndex={carIndex}
          selectCar={selectCar}
          binding={
            !openFiles && key === template.draft.source && !scene.index.overview && !scene.index.issues
              ? binding
              : undefined
          }
          scene={scene}
          apply={
            !openFiles &&
            key === template.draft.source &&
            !scene.index.region &&
            transfer &&
            !scene.index.overview &&
            scene.index.up === 'Z' &&
            scene.index.unit === 1 &&
            scene.index.issues === 0
              ? () => transfer(scene.index.anchors)
              : undefined
          }
        />
      ) : stopped ? (
        <section className="card padded">已取消读取。点击「重新读取」将从头加载场景。</section>
      ) : (
        !error && <section className="card padded">{progress || '正在读取 USD 场景…'}</section>
      )}
    </div>
  )
}
