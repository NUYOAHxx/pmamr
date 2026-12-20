import { useLayoutEffect, useEffect, useMemo, useRef, useState } from 'react'
import * as T from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { Box, Crosshair, FolderOpen, RefreshCw, Scan } from 'lucide-react'
import { api, request, message, type Template } from './api'
import './usd.css'
import { dispose, vehicle, transform } from './Overlay'
import type { AssemblyData } from './VehicleStage'
import type { Props } from './Workspace'
import type { Scene as GridScene } from './api'
type Design = { project: Props; binding?: { matrix?: number[]; grid: GridScene }; issue?: string }
type Placement = {
  pose: number[]
  floor: number
  model?: AssemblyData
  mode: string
  commit: (p: number[], path: string) => void
}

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
}
type Item = { path: string; geometry: number; color: number[]; matrices: Slice }
type Stage = {
  overview?: boolean
  file: string
  unit: number
  up: string
  layers: number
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
type Controls = {
  place: (p: Placement) => void
  focus: () => void
  select: (i: number, zoom?: boolean) => void
  frame: (top: boolean) => void
  isolate: (i: number) => void
  wire: (on: boolean) => void
}
function shape(s: Shape, data: ArrayBuffer) {
  let g: T.BufferGeometry
  switch (s.kind) {
    case 'Mesh': {
      g = new T.BufferGeometry()
      const [p, n] = s.points!,
        [i, m] = s.indices!
      g.setAttribute('position', new T.BufferAttribute(new Float32Array(data, p, n), 3))
      g.setIndex(new T.BufferAttribute(new Uint32Array(data, i, m), 1))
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
    const geometry = geometries[geo]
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
  return { material, geometries, draws, boxes, total, rgb }
}
export function decode(data: ArrayBuffer): Scene {
  const n = new DataView(data).getUint32(data.byteLength - 4, true)
  return {
    data,
    index: JSON.parse(new TextDecoder().decode(new Uint8Array(data, data.byteLength - 4 - n, n))),
  }
}
function viewport(
  el: HTMLDivElement,
  { data, index }: Scene,
  pick: (i: number) => void,
  locate: (v: string) => void,
) {
  const renderer = new T.WebGLRenderer({ antialias: true }),
    canvas = renderer.domElement
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2))
  renderer.setClearColor(0xdbe6eb)
  el.append(canvas)
  const scene = new T.Scene(),
    root = new T.Group(),
    camera = new T.PerspectiveCamera(38, 1, 0.01, 1000)
  camera.up.set(0, 0, 1)
  const controls = new OrbitControls(camera, canvas)
  controls.screenSpacePanning = true
  const sun = new T.DirectionalLight(0xffffff, 2.05)
  sun.position.set(-3, -4, 8)
  scene.add(root, sun, new T.HemisphereLight(0xffffff, 0xbdcfdf, 1.85))
  const { material, geometries, draws, boxes, total, rgb } = populate(root, { data, index })
  const ext = total.getSize(new T.Vector3())
  locate(
    ext
      .toArray()
      .map((v) => v.toFixed(2))
      .join(' × ') + ' m',
  )
  const helper = new T.Box3Helper(new T.Box3(), 0xff8200)
  helper.visible = false
  scene.add(helper)
  const render = () => renderer.render(scene, camera)
  const resize = () => {
    const { clientWidth: w, clientHeight: h } = el
    if (!w || !h) return
    renderer.setSize(w, h)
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
      solo.instanceMatrix.array.set(new Float32Array(data, offset, count))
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
  let state: Placement | undefined, car: T.Group | undefined, drag: number | undefined
  const place = (p: Placement) => {
    if (state?.model !== p.model) {
      if (car) dispose(car)
      car = undefined
      if (p.model) {
        car = vehicle(p.model)
        const [l, b, r, t] = p.model.envelope
        const loop = new T.LineLoop(
          new T.BufferGeometry().setFromPoints(
            [
              [l, b],
              [r, b],
              [r, t],
              [l, t],
            ].map(([x, y]) => new T.Vector3(x, y, 0.02)),
          ),
          new T.LineBasicMaterial({ color: 0xff7700 }),
        )
        car.add(loop)
        const pivot = new T.Group()
        car.position.set(-p.model.center[0], -p.model.center[1], 0)
        pivot.add(car)
        car = pivot
        scene.add(car)
      }
    }
    if (drag !== undefined && state?.mode === p.mode && state?.model === p.model) {
      state = p
      return
    }
    material.transparent = p.mode !== '浏览'
    material.opacity = material.transparent ? 0.48 : 1
    material.depthWrite = !material.transparent
    state = p
    if (car) {
      car.position.set(p.pose[0], p.pose[1], p.floor)
      car.rotation.z = p.pose[2]
      car.visible = p.mode !== '浏览'
    }
    render()
  }
  function cast(e: PointerEvent) {
    const r = canvas.getBoundingClientRect()
    ray.setFromCamera(
      new T.Vector2((2 * (e.clientX - r.left)) / r.width - 1, 1 - (2 * (e.clientY - r.top)) / r.height),
      camera,
    )
  }
  function move(e: PointerEvent) {
    if (!state || !car || drag !== e.pointerId) return
    cast(e)
    const hit = ray.ray.intersectPlane(new T.Plane(new T.Vector3(0, 0, 1), -state.floor), new T.Vector3())
    if (!hit) return
    if (state.mode === '调整朝向') car.rotation.z = Math.atan2(hit.y - car.position.y, hit.x - car.position.x)
    else car.position.copy(hit)
    render()
  }
  function begin(e: PointerEvent) {
    down.set(e.clientX, e.clientY)
    if (!state || !car || !e.isPrimary || e.button !== 0 || !['放置起点', '调整朝向'].includes(state.mode))
      return
    drag = e.pointerId
    e.stopImmediatePropagation()
    canvas.setPointerCapture(e.pointerId)
    move(e)
  }
  function cancel() {
    drag = undefined
    if (state) place(state)
  }

  const end = (e: PointerEvent) => {
    if (drag === e.pointerId && state && car) {
      move(e)
      drag = undefined
      state.commit([car.position.x, car.position.y, car.rotation.z], '')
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
    const hit = ray.intersectObjects(solo ? [solo] : draws, false)[0]
    if (hit) {
      const id = solo ? isolated : hit.object.userData.owners[hit.instanceId!]
      if (state?.mode === '创建工位') {
        const normal = hit.face?.normal.clone()
        if (normal && hit.instanceId !== undefined) {
          const m = new T.Matrix4()
          ;(hit.object as T.InstancedMesh).getMatrixAt(hit.instanceId, m)
          normal.applyNormalMatrix(new T.Matrix3().getNormalMatrix(m.premultiply(hit.object.matrixWorld)))
          if (normal.dot(ray.ray.direction) > 0) normal.negate()
          if (Math.abs(normal.z) > 0.2) {
            window.alert('请选择近似竖直的机台停靠面')
            return
          }
          state.commit([hit.point.x, hit.point.y, Math.atan2(-normal.y, -normal.x)], index.objects[id].path)
        }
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
  fit(total)
  return {
    place,
    focus: () => {
      if (car) fit(new T.Box3().setFromObject(car).expandByScalar(0.25), true)
    },
    select,
    isolate,
    frame: (top: boolean) => fit(isolated >= 0 ? boxes[isolated] : total, top),
    wire: (on: boolean) => {
      material.wireframe = on
      render()
    },
    dispose: () => {
      if (car) dispose(car)
      observer.disconnect()
      controls.dispose()
      canvas.removeEventListener('pointerdown', begin, true)
      canvas.removeEventListener('pointermove', move)
      canvas.removeEventListener('pointercancel', cancel)
      canvas.removeEventListener('pointerup', end)
      geometries.forEach((g) => g.dispose())
      draws.forEach((m) => m.dispose())
      solo?.dispose()
      helper.dispose()
      material.dispose()
      renderer.dispose()
      renderer.forceContextLoss()
      canvas.remove()
    },
  }
}

function Inspection({
  scene,
  apply,
  project,
  binding,
  issue,
}: Design & { scene: Scene; apply?: () => void }) {
  const host = useRef<HTMLDivElement>(null),
    controls = useRef<Controls | null>(null),
    [error, warn] = useState(''),
    [extent, locate] = useState('')
  const [selection, pick] = useState(-1),
    [filter, search] = useState(''),
    [page, go] = useState(0),
    [solo, isolate] = useState(false),
    [wire, mesh] = useState(false)
  const s = scene.index,
    item = s.objects[selection]
  useEffect(() => {
    try {
      const v = viewport(host.current!, scene, pick, locate)
      controls.current = v
      return () => {
        v.dispose()
        controls.current = null
      }
    } catch (e) {
      warn('三维视口初始化失败，请检查 WebGL 2 和显存。' + message(e))
    }
  }, [scene])
  const { draft: d, edit, template } = project
  const [mode, change] = useState('浏览'),
    [model, setModel] = useState<AssemblyData>(),
    [problem, report] = useState('')
  const [local, stage] = useState([0, 0, 0]),
    [floor, level] = useState(0)
  const matrix = binding?.matrix
  const pose = matrix ? transform(d.start, matrix, true) : local
  const enabled = mode !== '浏览'
  useEffect(() => {
    if (!enabled) return
    const c = new AbortController()
    report('')
    setModel(undefined)
    api<AssemblyData>('assembly/parts', d, c.signal)
      .then((a) => {
        if (!c.signal.aborted) setModel(a)
      })
      .catch((e) => {
        if (!c.signal.aborted) report(message(e))
      })
    return () => c.abort()
  }, [enabled, d.source, d.model, d.structure, d.size, d.vendor, d.speed, d.vehicle_source])
  useEffect(() => {
    controls.current?.place({
      pose,
      floor: matrix ? binding!.grid.floor : floor,
      model,
      mode,
      commit: (p, path) => {
        if (!matrix) {
          stage(p)
          return
        }
        const v = transform(p, matrix)
        if (mode === '创建工位') {
          const stops = d.stops ?? []
          if (stops.length >= 24) {
            report('工位数量已达到 24')
            return
          }
          const base = { gap_mm: Math.max(120, template.clearance * 1000 + 20), side: 'front' }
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
            let i = 1
            while (stops.some((s) => s.id === 'S' + i)) i++
            edit({ stops: [...stops, { ...base, id: 'S' + i, machine_root: root, station_map: v }] })
          }
          report('已添加，请复核停靠方向和净距')
        }
      },
    })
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
          <div className="segment">
            {(matrix ? ['浏览', '创建工位'] : ['浏览', '放置起点', '调整朝向']).map((m) => (
              <button
                key={m}
                className={m === mode ? 'selected' : ''}
                onClick={() => {
                  change(m)
                  report('')
                }}
              >
                {m === '放置起点' ? '试摆车辆' : m}
              </button>
            ))}
          </div>
          {apply && Object.keys(s.anchors).length > 0 && (
            <button className="anchorImport" onClick={apply}>
              读取 {Object.keys(s.anchors).length} 个锚点并试算配准
            </button>
          )}
          {enabled && (
            <>
              <p>
                {matrix ? '联动当前项目，修改后请保存。' : '独立试摆，坐标不写入项目。'}{' '}
                左键点选或拖动，浏览模式旋转视角。世界坐标 {pose.map((n) => n.toFixed(3)).join(' / ')}
                （m、rad）
              </p>
              {!matrix && (
                <label>
                  地面 Z（m）
                  <input
                    type="number"
                    step=".1"
                    defaultValue={floor}
                    onChange={(e) => level(+e.target.value)}
                  />
                </label>
              )}
              <button disabled={!model} onClick={() => controls.current?.focus()}>
                定位车辆
              </button>
              {matrix && issue && <p className="alert">{issue}</p>}
              {problem && <p>{problem}</p>}
            </>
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
              {enabled ? '浏览模式可旋转 · 右键平移 · 滚轮缩放' : '左键旋转 · 右键平移 · 滚轮缩放 · 点击选择'}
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
        <section className="card padded">
          <h3>
            <Scan />
            场景读取报告
          </h3>
          <p>
            {s.layers} 个组合层 · {s.prims.toLocaleString()} 个 Prim · {s.count.toLocaleString()}{' '}
            {s.overview ? '个外廓' : '个可视几何实例'} · {s.hidden} 个隐藏或辅助对象
          </p>
          {s.overview ? (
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
        </section>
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
  openFiles,
  chooseAsset: choose,
  template,
  transfer,
  project,
  binding,
  issue,
}: Design & {
  openFiles?: boolean
  asset: string
  chooseAsset: (key: string) => void
  template: Template
  transfer?: (anchors: Record<string, number[]>) => void
}) {
  const [quality, qualityFor] = useState({ key, mode: 'auto' })
  const detail = quality.key === key ? quality.mode : 'auto'
  const [stopped, stop] = useState(false)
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
    load(undefined)
    warn('')
    if (stopped) return
    request('usd/' + key + '?detail=' + detail, undefined, ctrl.signal)
      .then((r) => r.arrayBuffer())
      .then((data) => {
        if (ctrl.signal.aborted) return
        const n = new DataView(data).getUint32(data.byteLength - 4, true)
        const index: Stage = JSON.parse(
          new TextDecoder().decode(new Uint8Array(data, data.byteLength - 4 - n, n)),
        )
        load({ data, index })
      })
      .catch((e) => {
        if (!ctrl.signal.aborted) warn(message(e))
      })
    return () => ctrl.abort()
  }, [key, revision, detail, stopped])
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
      <div className="usdModes card">
        <label>
          读取方式
          <select
            value={detail}
            onChange={(e) => {
              stop(false)
              qualityFor({ key, mode: e.target.value })
            }}
          >
            <option value="auto">自动 · 大场景优先概览</option>
            <option value="overview">外廓概览 · 不加载载荷层</option>
            <option value="full">精细读取 · 包含载荷层</option>
          </select>
        </label>
        {scene?.index.overview ? (
          <small>外廓仅用于定位。需要读取锚点或选取真实表面时，请切换精细读取。</small>
        ) : (
          <small>精细读取需要更多内存，超大场景建议先查看概览。</small>
        )}
        {!scene && !error && (
          <button onClick={() => stop(!stopped)}>{stopped ? '恢复读取' : '取消读取'}</button>
        )}
      </div>
      <details
        className="fileTools"
        open={openFiles || template.synthetic || key !== template.draft.source || !!error}
      >
        <summary>查看其他 USD 文件或重新读取</summary>
        <div className="bar">
          <label>
            查看的场景文件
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
        <p>仅打开可信文件。另选文件只用于预览，不会替换项目场景。</p>
      </details>
      {key !== template.draft.source && (
        <button onClick={() => choose(template.draft.source)}>切回项目源文件</button>
      )}
      {error && <div className="alert">{error}</div>}
      {scene ? (
        <Inspection
          key={key}
          project={project}
          issue={issue}
          binding={
            key === template.draft.source && !scene.index.overview && !scene.index.issues
              ? binding
              : undefined
          }
          scene={scene}
          apply={
            key === template.draft.source &&
            transfer &&
            !scene.index.overview &&
            scene.index.up === 'Z' &&
            scene.index.unit === 1 &&
            scene.index.issues === 0
              ? () => transfer(scene.index.anchors)
              : undefined
          }
        />
      ) : (
        !error && !stopped && <section className="card padded">正在读取 USD 场景…</section>
      )}
    </div>
  )
}
