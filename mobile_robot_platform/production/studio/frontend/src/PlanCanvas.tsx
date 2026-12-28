import { useEffect, useLayoutEffect, useRef, useState } from 'react'
import * as T from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { resizeCanvas } from './sceneFrame'
import { vehicle, dispose, transform } from './Overlay'
import { request, message, type Scene } from './api'
import type { AssemblyData } from './VehicleStage'

export type Mark = {
  layer: 'car' | 'goal' | 'stop' | 'zone' | 'bay'
  key: string
  title: string
  pose: number[]
  color: string
  assembly?: AssemblyData
  zone?: number[]
  locked?: boolean
  bad?: boolean
  ghost?: boolean
}
export type PathLine = { points: number[][]; color: string; trace?: boolean }
export type CostGrid = {
  version: string
  image: string
  cells?: [number, number]
  resolution?: number
  width: number
  height: number
  origin: [number, number, number]
}
type Props = {
  grid?: CostGrid
  scene: Scene
  matrix?: number[]
  flat: boolean
  marks: Mark[]
  lines: PathLine[]
  active: string
  tool: string
  equipment: (name: string, dx: number, dy: number) => void
  pick: (id: string) => void
  hover: (id?: string, p?: number[]) => void
  commit: (id: string, p: number[]) => void
  face: (id: string) => void
  place: (p: number[], end: number[]) => void
  focus: number
  goalFocus?: number
  follow?: boolean
  layers: Record<'map' | 'solids' | 'usd' | 'labels' | 'envelope' | 'stop', boolean>
  /** 静态净距 / 外扩量（m），在包络之外再画一圈虚线 */
  clearance?: number
  reset: number
  fine: boolean
  /** 实时流：由画布直接读取并原地更新对象，避免逐帧 React 重渲染 */
  stream?: CanvasStream
}
export type CanvasStream = {
  subscribe: (fn: () => void) => () => void
  read: () =>
    | {
        live?: boolean
        marks?: { key: string; pose: number[] }[]
        lines?: { index: number; points: number[][] }[]
      }
    | undefined
}
function label(text: string, color: string) {
  const el = document.createElement('canvas'),
    ctx = el.getContext('2d')!
  el.height = 80
  el.width = Math.min(700, Math.max(108, Array.from(text).length * 34 + 42))
  ctx.fillStyle = color
  ctx.beginPath()
  ctx.roundRect(0, 0, el.width, 80, 16)
  ctx.fill()
  ctx.fillStyle = '#fff'
  ctx.font = 'bold 34px sans-serif'
  ctx.textAlign = 'center'
  ctx.textBaseline = 'middle'
  ctx.fillText(text, el.width / 2, 41, el.width - 18)
  const map = new T.CanvasTexture(el)
  map.colorSpace = T.SRGBColorSpace
  const sprite = new T.Sprite(new T.SpriteMaterial({ map, depthTest: false, depthWrite: false }))
  sprite.renderOrder = 12
  sprite.userData.aspect = el.width / 80
  return sprite
}
function line(points: number[][], color: string, dashed = false) {
  const mat = dashed
    ? new T.LineDashedMaterial({ color, dashSize: 0.16, gapSize: 0.08, depthTest: false })
    : new T.LineBasicMaterial({ color, depthTest: false })
  const obj = new T.Line(
    new T.BufferGeometry().setFromPoints(points.map((p) => new T.Vector3(p[0], p[1], p[2] ?? 0.03))),
    mat,
  )
  obj.computeLineDistances()
  obj.renderOrder = 4
  return obj
}
function cleanup(g: T.Group) {
  g.traverse((o) => {
    if (o instanceof T.Sprite) {
      o.material.map?.dispose()
      o.material.dispose()
    }
  })
  dispose(g)
}
export default function PlanCanvas(props: Props) {
  const host = useRef<HTMLDivElement>(null),
    current = useRef(props),
    setGrid = useRef<(grid?: CostGrid) => void>(() => {}),
    update = useRef(() => {}),
    center = useRef<(home: boolean) => void>(() => {}),
    focusGoal = useRef(() => {}),
    followNow = useRef(() => {})
  current.current = props
  const [error, warn] = useState('')
  const [sceneInfo, inform] = useState('')
  const [fallback, useRaster] = useState(false)
  const { scene: s, matrix, layers } = props
  const showUsd = !props.flat && !s.defaults && !s.map_only && layers.usd
  useEffect(() => {
    const el = host.current!,
      ctrl = new AbortController()
    warn('')
    inform('')
    useRaster(false)
    let renderer: T.WebGLRenderer
    try {
      renderer = new T.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' })
    } catch {
      useRaster(true)
      update.current = () => {}
      center.current = () => {}
      return
    }
    const canvas = renderer.domElement
    el.append(canvas)
    renderer.setPixelRatio(Math.min(devicePixelRatio, 1.5))
    renderer.setClearColor(0xe1ebef)
    const world = new T.Scene(),
      base = new T.Group(),
      camera = new T.OrthographicCamera(-1, 1, 1, -1, 0.01, 10000)
    const [ox, oy] = s.origin,
      w = s.width,
      h = s.height,
      x = ox + w / 2,
      y = oy + h / 2
    camera.up.set(0, 0, 1)
    let flat = current.current.flat
    const viewOffset = () => (flat ? new T.Vector3(0, -0.0001, 500) : new T.Vector3(31, -225, 400))
    const controls = new OrbitControls(camera, canvas)
    controls.enableRotate = !flat
    controls.maxPolarAngle = 1.48
    controls.minZoom = 0.25
    controls.maxZoom = 250
    controls.screenSpacePanning = false
    controls.mouseButtons.LEFT = flat ? T.MOUSE.PAN : T.MOUSE.ROTATE
    world.add(base, new T.AmbientLight(0xffffff, 1.9))
    const light = new T.DirectionalLight(0xffffff, 2)
    light.position.set(-2, -4, 9)
    world.add(light)
    let overlay = new T.Group(),
      sprites: T.Sprite[] = [],
      picks: T.Object3D[] = [],
      handles: T.Mesh[] = [],
      preview: T.Line | undefined
    let queued = 0
    // Camera, map tiles and odometry often change in the same display frame.
    const render = () => {
      if (!queued && !ctrl.signal.aborted) queued = requestAnimationFrame(draw)
    }
    const draw = () => {
      queued = 0
      if (ctrl.signal.aborted || !el.clientWidth || !el.clientHeight) return
      const unit = (camera.top - camera.bottom) / Math.max(el.clientHeight, 1) / camera.zoom
      for (const o of sprites) {
        o.scale.set(21 * unit * o.userData.aspect, 21 * unit, 1)
        const half = o.userData.goalHalfSize
        if (half && o.parent) {
          // Project the goal footprint onto screen-up so the label clears the roof at every zoom.
          const yaw = o.parent.rotation.z
          const up = camera.matrixWorld.elements
          const extent = half[0] * Math.abs(up[1] * Math.cos(yaw) + up[5] * Math.sin(yaw)) +
            half[1] * Math.abs(up[5] * Math.cos(yaw) - up[1] * Math.sin(yaw))
          o.center.set(.5, -.3 - extent / (21 * unit))
        }
      }
      for (const o of handles) o.scale.setScalar(8 * unit)
      renderer.render(world, camera)
    }
    const texture = new T.TextureLoader().load('data:image/png;base64,' + s.png, () => {
      if (!ctrl.signal.aborted) render()
    })
    texture.colorSpace = T.SRGBColorSpace
    const floor = new T.Mesh(new T.PlaneGeometry(w, h), new T.MeshBasicMaterial({ map: texture }))
    floor.position.set(x, y, -0.02)
    base.add(floor)
    // OccupancyGrid origin is the lower-left corner, not the plane center.
    const gridTexture = new T.Texture() // Reallocate GPU storage when switching grid dimensions.
    gridTexture.colorSpace = T.SRGBColorSpace
    gridTexture.magFilter = gridTexture.minFilter = T.NearestFilter
    gridTexture.generateMipmaps = false
    const heat = new T.Mesh(new T.PlaneGeometry(1, 1).translate(.5, .5, 0),
      new T.MeshBasicMaterial({map: gridTexture, transparent: true, opacity: .68, depthWrite: false}))
    heat.visible = false
    base.add(heat)
    let pending: HTMLImageElement | undefined
    setGrid.current = (grid) => {
      if (pending) pending.onload = null
      if (!grid) {
        heat.visible = false
        render()
        return
      }
      const img = pending = new Image()
      img.onload = () => {
        const [gx, gy, yaw] = grid.origin
        heat.position.set(gx, gy, .006)
        heat.rotation.z = yaw
        heat.scale.set(grid.width, grid.height, 1)
        if (gridTexture.image && (gridTexture.image.width !== img.width || gridTexture.image.height !== img.height)) {
          gridTexture.dispose()
        }
        gridTexture.image = img
        gridTexture.needsUpdate = true
        heat.visible = true
        render()
      }
      img.src = grid.image
    }
    const equipment: T.Mesh[] = []
    const groups = new Map<string, T.Group>()
    const solids = new T.Group(),
      frame = new T.Group()
    base.add(solids, frame)
    const walls = new T.Group()
    solids.add(walls)
    for (const b of s.solids) {
      const geo = b.round_tip
        ? new T.CylinderGeometry(b.w / 2000, b.w / 2000, 2, 24).rotateX(Math.PI / 2)
        : new T.BoxGeometry(b.w / 1000, b.h / 1000, 2)
      const m = new T.Mesh(
        geo,
        new T.MeshStandardMaterial({
          color: b.group === 'Walls' ? 0x90a9b8 : b.group.startsWith('Block') ? 0xd8974c : 0x507084,
          transparent: true,
          opacity: b.group === 'Walls' ? 0.24 : 0.9,
        }),
      )
      m.position.set(b.x / 1000, b.y / 1000, 1)
      m.rotation.z = (b.yaw * Math.PI) / 180
      m.add(new T.LineSegments(new T.EdgesGeometry(geo), new T.LineBasicMaterial({ color: 0x365366 })))
      if (s.defaults && /^(NXP|Block)\d+$/.test(b.group)) {
        let group = groups.get(b.group)
        if (!group) {
          group = new T.Group()
          groups.set(b.group, group)
          solids.add(group)
        }
        group.add(m)
        m.userData = { name: b.group, g: group }
        equipment.push(m)
      } else walls.add(m)
    }
    // Keep the decoded scene attached while switching projections or hiding the USD layer.
    let usdState: 'idle' | 'loading' | 'ready' | 'failed' = 'idle'
    // Keep one overview and a small LRU of detailed regions so panning back to
    // a recent tile is instant. Quantize camera motion to overlapping cells so
    // a small pan doesn't start another USD worker.
    let overview: T.Group | undefined, tile: T.Group | undefined, tileFor = ''
    const tileCache = new Map<string, T.Group>()
    let requested = '',
      timer = 0,
      reading: AbortController | undefined
    let overviewNote = ''
    // 概览提示跟随「精细」开关：按钮关时引导用户开按钮，开时说明自动加载行为。
    const overviewText = () =>
      '现场外廓概览 · ' +
      (current.current.fine ? '放大后自动加载中心区域' : '点亮「精细」后拉近视距加载中心区域') +
      overviewNote
    function cancelTile() {
      clearTimeout(timer)
      reading?.abort()
      reading = undefined
      requested = ''
    }
    function showTile(query: string, root: T.Group) {
      if (tile && tile !== root) frame.remove(tile)
      tile = root
      tileFor = query
      frame.add(root)
      overview!.visible = false
      const width = Number(new URLSearchParams(query).get('width')) || 0
      const mode = query.includes('detail=local') ? '局部精细' : '标准分区'
      inform(query ? `${mode} · ${width} m · 缩小返回概览` : overviewText())
      render()
    }
    function updateLod() {
      if (!overview || !matrix || ctrl.signal.aborted) return
      const span = Math.max(camera.right - camera.left, camera.top - camera.bottom) / camera.zoom
      // 「精细」按钮是拉近自动加载的总开关：关闭时无论视距只显示外廓概览，
      // 开启后才按视距分级加载 local/standard 分区 tile。
      const fine = current.current.fine
      const local = fine && frame.visible && el.clientWidth && span <= 36
      const width = span <= 4 ? 10 : span <= 9 ? 20 : span <= 18 ? 40 : 80
      const mode = span <= 9 ? 'local' : 'standard'
      const [cx, cy] = transform(controls.target.toArray(), matrix, true).map(
        (n) => (Math.round((n * 4) / width) * width) / 4,
      )
      const query = local ? `detail=${mode}&x=${cx}&y=${cy}&width=${width}` : ''
      if (requested === query) return
      cancelTile()
      requested = query
      if (query && query === tileFor && tile) return
      if (tile) frame.remove(tile)
      tile = undefined
      tileFor = ''
      overview.visible = true
      if (query) {
        const hit = tileCache.get(query)
        if (hit) {
          tileCache.delete(query)
          tileCache.set(query, hit)
          showTile(query, hit)
          return
        }
      }
      inform(query ? '外廓概览 · 等待载入中心区域…' : overviewText())
      render()
      if (!query) return
      timer = window.setTimeout(async () => {
        const job = new AbortController()
        reading = job
        const root = new T.Group()
        try {
          const usd = await import('./UsdView')
          if (job.signal.aborted) return
          const res = await request('usd/' + s.key + '?' + query, undefined, job.signal)
          const data = await res.arrayBuffer()
          if (job.signal.aborted) return
          const asset = usd.decode(data)
          if (asset.index.issues) throw new Error('局部几何不完整')
          const { material } = usd.populate(root, asset)
          material.transparent = true
          material.opacity = 0.76
          while (tileCache.size >= 4) {
            const oldest = tileCache.keys().next().value as string
            const stale = tileCache.get(oldest) as T.Group
            tileCache.delete(oldest)
            dispose(stale)
          }
          tileCache.set(query, root)
          showTile(query, root)
        } catch (e) {
          dispose(root)
          if (!job.signal.aborted) inform('保留外廓概览 · ' + message(e))
        }
      }, 450)
    }
    function syncBase() {
      const { layers } = current.current
      floor.visible = layers.map
      solids.visible = layers.solids
      walls.visible = !flat || !layers.map
      for (const m of equipment) {
        const mat = m.material as T.MeshStandardMaterial
        mat.depthWrite = !flat
        mat.opacity = flat && layers.map ? (current.current.active === 'equipment' ? 0.25 : 0) : 0.9
        m.children[0].visible = !flat || !layers.map
      }
      frame.visible = !flat && !s.defaults && !s.map_only && layers.usd
      updateLod()
      if (!frame.visible) {
        if (usdState === 'failed') usdState = 'idle'
        return
      }
      if (usdState !== 'idle') return
      if (!matrix) return warn('请完成配准后再叠加现场 USD。')
      usdState = 'loading'
      warn('')
      inform('正在读取现场外廓，可继续布置车辆或切换二维地图…')
      Promise.all([
        import('./UsdView'),
        request('usd/' + s.key + '?detail=auto', undefined, ctrl.signal).then((r) => r.arrayBuffer()),
      ])
        .then(([usd, data]) => {
          if (ctrl.signal.aborted) return
          const asset = usd.decode(data),
            root = new T.Group()
          frame.position.set(matrix[0], matrix[1], -s.floor)
          frame.rotation.z = matrix[2]
          frame.add(root)
          const { material } = usd.populate(root, asset)
          material.transparent = true
          material.opacity = 0.76
          usdState = 'ready'
          if (asset.index.overview) {
            overview = root
            inform(overviewText())
            updateLod()
          } else inform('')
          if (asset.index.issues) {
            overviewNote = ' · 外廓不完整'
            if (!overview) warn('现场预览不完整，请在「查看 USD」中核对。')
            else if (!requested) inform(overviewText())
          }
          render()
        })
        .catch((e) => {
          if (!ctrl.signal.aborted) {
            usdState = 'failed'
            dispose(frame)
            for (const stale of tileCache.values()) dispose(stale)
            tileCache.clear()
            tile = undefined
            tileFor = ''
            frame.clear()
            base.add(frame)
            inform('')
            warn(message(e))
          }
        })
    }
    const resize = () => {
      if (!el.clientWidth || !el.clientHeight) return
      const aspect = el.clientWidth / Math.max(el.clientHeight, 1),
        span = Math.max((w * 1.16) / aspect, h * 1.18)
      camera.left = (-span * aspect) / 2
      camera.right = -camera.left
      camera.top = span / 2
      camera.bottom = -span / 2
      camera.updateProjectionMatrix()
      resizeCanvas(renderer, el.clientWidth, el.clientHeight)
      updateLod()
      render()
    }
    center.current = (home) => {
      const p = current.current.marks.find((m) => m.key === current.current.active)?.pose
      const target = new T.Vector3(...(!home && p ? [p[0], p[1], 0] : [x, y, 0]))
      controls.target.copy(target)
      camera.position.copy(target).add(viewOffset())
      camera.zoom = home ? 1 : Math.min(120, Math.max(1, (camera.top - camera.bottom) / 4))
      camera.updateProjectionMatrix()
      controls.update()
      render()
    }
    focusGoal.current = () => {
      const goal = current.current.marks.filter((m) => m.layer === 'goal').at(-1)
      if (!goal) return
      const target = new T.Vector3(goal.pose[0], goal.pose[1], 0)
      const box = goal.assembly?.envelope
      const span = Math.max(2, box ? Math.hypot(box[2] - box[0], box[3] - box[1]) * 2.35 : 2.35)
      // Reserve room above the roof for the goal label and viewport controls.
      target.y += span * .11
      controls.target.copy(target)
      camera.position.copy(target).add(viewOffset())
      camera.zoom = Math.min(controls.maxZoom, Math.min(camera.right - camera.left, camera.top - camera.bottom) / span)
      camera.updateProjectionMatrix()
      controls.update()
      render()
    }
    const observer = new ResizeObserver(resize)
    observer.observe(el)
    controls.addEventListener('change', render)
    controls.addEventListener('change', updateLod)
    resize()
    center.current(true)
    let drag:
      { p: number[]; m?: Mark; g?: T.Group; name?: string; turn?: boolean; pointer: number } | undefined
    let markGroups = new Map<string, T.Group>()
    let lineObjects: (T.Line | undefined)[] = []
    let lastSignature = ''
    const streams = new WeakMap<T.Line, { points: number[][]; length: number }>()
    function updateLinePoints(obj: T.Line, points: number[][], stream = false) {
      const previous = streams.get(obj)
      // Live trails grow in place. Plans are immutable per version. Replay may seek backwards.
      const first = stream && previous?.points === points && previous.length <= points.length ? previous.length : 0
      if (stream && previous?.points === points && first === points.length && points.length) return
      if (stream) streams.set(obj, { points, length: points.length })
      else streams.delete(obj)
      if (!points.length) {
        obj.geometry.setDrawRange(0, 0)
        return
      }
      const attr = obj.geometry.getAttribute('position') as T.BufferAttribute | undefined
      if (attr && attr.count >= points.length) {
        for (let i = first; i < points.length; i++) attr.setXYZ(i, points[i][0], points[i][1], 0.03)
        attr.addUpdateRange(3 * first, 3 * (points.length - first))
        attr.needsUpdate = true
        obj.geometry.setDrawRange(0, points.length)
        if (obj.frustumCulled) obj.geometry.computeBoundingSphere()
        return
      }
      // Grow capacity geometrically so a 60 Hz growing live trail does not allocate a geometry every frame.
      const capacity = Math.max(64, Math.ceil(points.length * 1.25))
      const arr = new Float32Array(capacity * 3)
      for (let i = 0; i < points.length; i++) {
        arr[i * 3] = points[i][0]
        arr[i * 3 + 1] = points[i][1]
        arr[i * 3 + 2] = 0.03
      }
      const geometry = new T.BufferGeometry()
      geometry.setAttribute('position', new T.BufferAttribute(arr, 3).setUsage(T.DynamicDrawUsage))
      geometry.setDrawRange(0, points.length)
      obj.geometry.dispose()
      obj.geometry = geometry
    }
    function followPose(pose: number[]) {
      if (!current.current.follow) return
      const target = new T.Vector3(pose[0], pose[1], 0)
      const delta = target.clone().sub(controls.target)
      controls.target.copy(target)
      camera.position.add(delta)
      controls.update()
    }
    followNow.current = () => {
      const active = current.current.active
      const g = markGroups.get(active)
      if (!g || !current.current.follow) return
      const target = new T.Vector3(g.position.x, g.position.y, 0)
      controls.target.copy(target)
      camera.position.copy(target).add(viewOffset())
      camera.zoom = Math.min(120, Math.max(1, (camera.top - camera.bottom) / 4))
      camera.updateProjectionMatrix()
      controls.update()
      render()
    }
    let streamActive = false
    function applyStream() {
      const frame = current.current.stream?.read()
      if (!frame) {
        streamActive = false
        return
      }
      const marks = frame.marks ?? []
      if (!marks.some((m) => markGroups.has(m.key))) return
      const started = !!frame.live && !streamActive
      streamActive = !!frame.live
      let activePose: number[] | undefined
      for (const m of marks) {
        const g = markGroups.get(m.key)
        if (!g) continue
        g.position.set(m.pose[0], m.pose[1], 0)
        g.rotation.z = m.pose[2] || 0
        if (m.key === current.current.active) activePose = m.pose
      }
      for (const l of frame.lines ?? []) {
        const obj = lineObjects[l.index]
        if (obj) updateLinePoints(obj, l.points, true)
      }
      if (activePose) {
        if (started && current.current.follow) followNow.current()
        else followPose(activePose)
      }
      render()
    }
    function refresh() {
      if (drag) {
        const { m, name } = drag
        const visible =
          (!m || current.current.marks.some((mark) => mark.key === m.key)) &&
          (!name || current.current.layers.solids)
        if (flat === current.current.flat && visible) return
        drag.g?.position.set(0, 0, 0)
        drag = undefined
        current.current.hover()
        clearPreview()
      }
      if (flat !== current.current.flat) {
        flat = current.current.flat
        controls.enableRotate = !flat
        controls.mouseButtons.LEFT = flat ? T.MOUSE.PAN : T.MOUSE.ROTATE
        camera.position.copy(controls.target).add(viewOffset())
        controls.update()
      }
      const { lines, marks, active, layers } = current.current
      const signature = JSON.stringify([
        // Switching projection also changes the vehicle meshes, envelopes and base layers.
        flat,
        marks.map((m) => [m.key, m.layer, m.zone, m.assembly ? 1 : 0, m.title, m.color, m.ghost ? 1 : 0, m.locked ? 1 : 0, m.bad ? 1 : 0]),
        lines.map((l) => [l.trace ? 1 : 0, l.color]),
        active,
        layers,
        current.current.tool,
        current.current.clearance,
        current.current.fine,
      ])
      const canReuse =
        signature === lastSignature &&
        !!overlay &&
        lineObjects.length === lines.length &&
        lines.every((l, i) =>
          l.trace ? !!lineObjects[i] : l.points.length < 2 ? !lineObjects[i] : !!lineObjects[i],
        ) &&
        marks.every((m) => markGroups.has(m.key))
      if (canReuse) {
        // While a live stream owns poses/trails, a parent re-render must not snap the
        // scene back to static props for one frame before the next live frame arrives.
        if (current.current.stream?.read()) applyStream()
        else {
          for (const m of marks) {
            const g = markGroups.get(m.key)!
            g.position.set(m.pose[0], m.pose[1], 0)
            g.rotation.z = m.pose[2] || 0
          }
          lines.forEach((l, i) => {
            const obj = lineObjects[i]
            if (obj) updateLinePoints(obj, l.points)
          })
          if (current.current.follow && (!current.current.stream || streamActive)) {
            const pose = marks.find((m) => m.key === active)?.pose
            if (pose) followPose(pose)
          }
          render()
        }
        return
      }
      lastSignature = signature
      markGroups = new Map()
      lineObjects = []
      syncBase()
      cleanup(overlay)
      overlay = new T.Group()
      world.add(overlay)
      sprites = []
      picks = []
      handles = []
      lines.forEach((l, index) => {
        if (!l.trace && l.points.length < 2) return
        const obj = line(
          l.points.map((p) => [p[0], p[1]]),
          l.color,
          !l.trace,
        )
        // Only a handful of dynamic traces. Avoid scanning the full buffer for a sphere every tick.
        if (l.trace) obj.frustumCulled = false
        lineObjects[index] = obj
        overlay.add(obj)
        if (l.trace) return
        for (let i = 1; i < l.points.length; i++) {
          const a = l.points[i - 1],
            b = l.points[i],
            ang = Math.atan2(b[1] - a[1], b[0] - a[0])
          const arrow = line(
            [
              [-0.15, 0.08],
              [0, 0],
              [-0.15, -0.08],
            ],
            l.color,
          )
          arrow.position.set((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, 0.06)
          arrow.rotation.z = ang
          overlay.add(arrow)
        }
      })
      if (current.current.tool === 'face' && layers.stop && (!s.defaults || layers.solids)) {
        for (const f of s.faces) {
          const dot = new T.Mesh(
            new T.SphereGeometry(0.16, 18, 12),
            new T.MeshBasicMaterial({ color: 0xffb31a, depthTest: false }),
          )
          dot.renderOrder = 20
          dot.position.set(f.station_map[0], f.station_map[1], flat ? 0.04 : 2.06)
          dot.userData.face = f.id
          overlay.add(dot)
          picks.push(dot)
        }
      }
      for (const m of marks) {
        const g = new T.Group(),
          selected = m.key === active,
          c = m.bad ? '#d70015' : m.color
        markGroups.set(m.key, g)
        g.position.set(m.pose[0], m.pose[1], 0)
        g.rotation.z = m.pose[2] || 0
        overlay.add(g)
        const register = (o: T.Object3D, turn = false) => {
          o.userData = { ...o.userData, id: m.key, g, turn }
          if (!m.ghost) picks.push(o)
        }
        const a = m.assembly
        let tip = 0.48,
          height = 0.08
        const margin = Math.max(0, current.current.clearance ?? 0)
        if (m.zone) {
          const [u, v] = m.zone
          if (m.layer !== 'zone' && layers.envelope && margin > 0) {
            const outer = new T.Mesh(
              new T.PlaneGeometry(u + margin * 2, v + margin * 2),
              new T.MeshBasicMaterial({
                color: '#e08b2a',
                transparent: true,
                opacity: selected ? 0.16 : 0.1,
                depthWrite: false,
                depthTest: false,
              }),
            )
            outer.position.z = 0.012
            outer.renderOrder = 1
            g.add(outer)
            g.add(
              line(
                [
                  [-u / 2 - margin, -v / 2 - margin],
                  [u / 2 + margin, -v / 2 - margin],
                  [u / 2 + margin, v / 2 + margin],
                  [-u / 2 - margin, v / 2 + margin],
                  [-u / 2 - margin, -v / 2 - margin],
                ],
                '#c76b0c',
                true,
              ),
            )
          }
          const area = new T.Mesh(
            new T.PlaneGeometry(u, v),
            new T.MeshBasicMaterial({
              color: c,
              transparent: true,
              opacity: selected ? 0.32 : 0.19,
              depthWrite: false,
              depthTest: false,
            }),
          )
          area.renderOrder = 2
          area.position.z = 0.015
          g.add(area)
          register(area)
          g.add(
            line(
              [
                [-u / 2, -v / 2],
                [u / 2, -v / 2],
                [u / 2, v / 2],
                [-u / 2, v / 2],
                [-u / 2, -v / 2],
              ],
              c,
            ),
          )
        } else if (a) {
          const [cx, cy] = a.center,
            [l, b, r, t] = a.envelope
          tip = r - cx + 0.28
          height = flat ? 0.06 : a.dimensions.envelope_height_mm / 1000
          const box = new T.Mesh(
            new T.BoxGeometry(r - l, t - b, Math.max(0.04, height)),
            new T.MeshBasicMaterial({
              color: c,
              transparent: true,
              opacity: m.ghost ? 0.14 : flat ? 0.78 : 0.09,
              depthWrite: false,
            }),
          )
          box.position.set((l + r) / 2 - cx, (b + t) / 2 - cy, height / 2)
          g.add(box)
          box.renderOrder = 3
          register(box)
          if (!flat && !m.ghost && !m.key.startsWith('goal')) {
            const body = vehicle(a)
            body.position.set(-cx, -cy, 0)
            g.add(body)
          }
          if (layers.envelope) {
            g.add(
              line(
                [
                  [l - cx, b - cy],
                  [r - cx, b - cy],
                  [r - cx, t - cy],
                  [l - cx, t - cy],
                  [l - cx, b - cy],
                ],
                c,
              ),
            )
            if (margin > 0) {
              g.add(
                line(
                  [
                    [l - cx - margin, b - cy - margin],
                    [r - cx + margin, b - cy - margin],
                    [r - cx + margin, t - cy + margin],
                    [l - cx - margin, t - cy + margin],
                    [l - cx - margin, b - cy - margin],
                  ],
                  '#c76b0c',
                  true,
                ),
              )
            }
            if (!flat) {
              const edges = new T.LineSegments(
                new T.EdgesGeometry(box.geometry),
                new T.LineBasicMaterial({ color: c }),
              )
              edges.position.copy(box.position)
              g.add(edges)
            }
            if (selected && !m.ghost && !m.locked) {
              const radius = Math.hypot(
                Math.max(Math.abs(l), Math.abs(r)),
                Math.max(Math.abs(b), Math.abs(t)),
              )
              g.add(
                line(
                  Array.from({ length: 97 }, (_, i) => [
                    radius * Math.cos((i * Math.PI) / 48) - cx,
                    radius * Math.sin((i * Math.PI) / 48) - cy,
                  ]),
                  c,
                  true,
                ),
              )
            }
          }
        } else {
          const disc = new T.Mesh(
            new T.CircleGeometry(0.19, 32),
            new T.MeshBasicMaterial({ color: c, depthTest: false }),
          )
          disc.position.z = 0.04
          disc.renderOrder = 5
          g.add(disc)
          register(disc)
        }
        if (current.current.tool === 'preview' && a && m.layer === 'car' && !m.ghost) {
          // Local +X is forward. A two-tone chevron stays legible over both the CAD roof and the grid.
          const shape = new T.Shape()
          shape.moveTo(.52, 0)
          shape.lineTo(-.48, .48)
          shape.lineTo(-.24, 0)
          shape.lineTo(-.48, -.48)
          shape.closePath()
          const size = Math.min(.24, (a.envelope[2] - a.envelope[0]) * .38, (a.envelope[3] - a.envelope[1]) * .6)
          for (const border of [true, false]) {
            const marker = new T.Mesh(new T.ShapeGeometry(shape), new T.MeshBasicMaterial({
              color: border ? '#ffffff' : '#005cc7', depthTest: false, depthWrite: false, transparent: true,
            }))
            marker.scale.setScalar(size * (border ? 1.22 : 1))
            marker.position.set((a.envelope[2] - a.center[0]) * .42, 0, height + .01)
            marker.renderOrder = border ? 9 : 10
            g.add(marker)
          }
        } else if (!m.zone && !m.ghost) {
          const arrow = line(
            [
              [0, 0],
              [tip - 0.12, 0],
              [tip - 0.23, 0.09],
              [tip - 0.12, 0],
              [tip - 0.23, -0.09],
            ],
            selected ? '#bf4800' : c,
          )
          arrow.renderOrder = 6
          g.add(arrow)
          if (selected && !m.locked) {
            const handle = new T.Mesh(
              new T.SphereGeometry(1, 20, 12),
              new T.MeshBasicMaterial({ color: 0xf77714, depthTest: false }),
            )
            handle.position.set(tip, 0, 0.06)
            handle.renderOrder = 14
            handles.push(handle)
            register(handle, true)
            g.add(handle)
          }
        }
        if (layers.labels && m.title) {
          const tag = label(m.title, c)
          tag.position.set(0, m.zone ? m.zone[1] / 2 : 0, height + 0.29)
          if (current.current.tool === 'preview' && m.layer === 'goal' && a) {
            const [l, b, r, t] = a.envelope
            const [cx, cy] = a.center
            tag.position.z = height
            tag.userData.goalHalfSize = [Math.max(cx - l, r - cx), Math.max(cy - b, t - cy)]
          } else if (!m.zone) tag.center.set(0.5, -0.55)
          sprites.push(tag)
          register(tag)
          g.add(tag)
        }
      }
      if (current.current.stream?.read()) applyStream()
      else render()
    }
    update.current = refresh
    const ray = new T.Raycaster(),
      plane = new T.Plane(new T.Vector3(0, 0, 1), 0)
    const point = (e: PointerEvent | DragEvent) => {
      const rect = canvas.getBoundingClientRect()
      ray.setFromCamera(
        new T.Vector2(
          (2 * (e.clientX - rect.left)) / rect.width - 1,
          1 - (2 * (e.clientY - rect.top)) / rect.height,
        ),
        camera,
      )
      const p = ray.ray.intersectPlane(plane, new T.Vector3())
      return p ? [p.x, p.y, 0] : null
    }
    function down(e: PointerEvent) {
      if (current.current.tool === 'preview') return
      if (e.button !== 0 || !e.isPrimary) return
      const p = point(e)
      if (!p) return
      let hit: T.Object3D['userData'] | undefined
      if (current.current.tool === 'face') {
        const dot = ray.intersectObjects(
          picks.filter((o) => o.userData.face),
          false,
        )[0]
        if (dot) {
          e.stopImmediatePropagation()
          current.current.face(dot.object.userData.face)
        }
        return
      }
      if (current.current.tool === 'select') {
        hit = ray
          .intersectObjects(picks, false)
          .sort((a, b) => b.object.renderOrder - a.object.renderOrder)[0]?.object.userData
        if (!hit && solids.visible && current.current.active === 'equipment')
          hit = ray.intersectObjects(equipment, false)[0]?.object.userData
        if (!hit) return
      }
      e.stopImmediatePropagation()
      canvas.setPointerCapture(e.pointerId)
      drag = {
        p,
        pointer: e.pointerId,
        m: current.current.marks.find((m) => m.key === hit?.id),
        name: hit?.name,
        g: hit?.g,
        turn: hit?.turn,
      }
    }
    function move(e: PointerEvent) {
      if (!drag || drag.pointer !== e.pointerId) return
      const q = point(e)
      if (!q) return
      const { p, m, g, turn } = drag
      if (g && drag.name) {
        g.position.set(q[0] - p[0], q[1] - p[1], 0)
        if (flat && floor.visible)
          for (const obj of g.children)
            (obj as T.Mesh<T.BufferGeometry, T.MeshStandardMaterial>).material.opacity = 0.6
      } else if (g && m && !m.locked) {
        if (turn) g.rotation.z = Math.atan2(q[1] - m.pose[1], q[0] - m.pose[0])
        else g.position.set(m.pose[0] + q[0] - p[0], m.pose[1] + q[1] - p[1], 0)
        current.current.hover(m.key, [g.position.x, g.position.y, g.rotation.z])
      } else if (!m && ['zone', 'measure'].includes(current.current.tool)) {
        clearPreview()
        preview = line(
          current.current.tool === 'measure' ? [p, q] : [p, [p[0], q[1]], q, [q[0], p[1]], p],
          '#0058b0',
        )
        world.add(preview)
      }
      render()
    }
    function clearPreview() {
      if (preview) {
        preview.removeFromParent()
        preview.geometry.dispose()
        for (const mat of [preview.material].flat()) mat.dispose()
        preview = undefined
      }
    }
    function end(e: PointerEvent) {
      if (!drag || drag.pointer !== e.pointerId) return
      const { p, m, g, name, turn } = drag,
        q = point(e)
      if (name && g) {
        g.position.set(0, 0, 0)
        if (flat && floor.visible)
          for (const obj of g.children)
            (obj as T.Mesh<T.BufferGeometry, T.MeshStandardMaterial>).material.opacity = 0
      }
      drag = undefined
      current.current.hover()
      clearPreview()
      if (!q || e.type !== 'pointerup') {
        refresh()
        return
      }
      if (name) {
        const dx = q[0] - p[0],
          dy = q[1] - p[1],
          moved = Math.hypot(dx, dy) > 0.005
        current.current.equipment(name, moved ? Math.round(dx * 1000) : 0, moved ? Math.round(dy * 1000) : 0)
      } else if (m && g) {
        current.current.pick(m.key)
        if (!m.locked && Math.hypot(p[0] - q[0], p[1] - q[1]) > 0.003)
          current.current.commit(m.key, turn ? [m.pose[0], m.pose[1], g.rotation.z] : [g.position.x, g.position.y, m.pose[2]])
      } else current.current.place(p, q)
      refresh()
    }
    function over(e: DragEvent) {
      e.preventDefault()
    }
    function drop(e: DragEvent) {
      e.preventDefault()
      const p = point(e)
      if (p && e.dataTransfer?.getData('text/plain') === 'mrp-car') current.current.place(p, [])
    }
    canvas.addEventListener('pointerdown', down, true)
    canvas.addEventListener('pointermove', move)
    canvas.addEventListener('pointerup', end)
    canvas.addEventListener('pointercancel', end)
    canvas.addEventListener('dragover', over)
    canvas.addEventListener('drop', drop)
    const stream = current.current.stream
    const stopStream = stream
      ? stream.subscribe(applyStream)
      : () => {}
    applyStream()
    return () => {
      stopStream()
      focusGoal.current = () => {}
      followNow.current = () => {}
      if (queued) cancelAnimationFrame(queued)
      ctrl.abort()
      cancelTile()
      controls.removeEventListener('change', updateLod)
      observer.disconnect()
      controls.dispose()
      cleanup(overlay)
      for (const cached of tileCache.values()) if (cached !== tile) dispose(cached)
      tileCache.clear()
      if (pending) pending.onload = null
      setGrid.current = () => {}
      gridTexture.dispose()
      cleanup(base)
      clearPreview()
      texture.dispose()
      renderer.dispose()
      renderer.forceContextLoss()
      canvas.remove()
    }
  }, [s, matrix?.join(',')])
  useEffect(() => {
    update.current()
  }, [s, matrix?.join(','), props.marks, props.active, props.lines, props.layers, props.flat, props.tool, props.fine, props.clearance])
  useEffect(() => {
    setGrid.current(props.grid)
  }, [s, matrix?.join(','), props.grid])
  useEffect(() => {
    if (props.focus) center.current(false)
  }, [props.focus])
  useEffect(() => {
    if (props.goalFocus) focusGoal.current()
  }, [props.goalFocus, s, matrix?.join(',')])
  useEffect(() => {
    if (props.follow) followNow.current()
  }, [props.follow])
  useEffect(() => {
    if (!current.current.goalFocus) center.current(true)
  }, [props.reset])
  return (
    <div ref={host} className="planCanvas">
      {showUsd && !!sceneInfo && !error && (
        <small role="status" className="sceneInfo">
          {sceneInfo}
        </small>
      )}
      {fallback && <Raster {...props} />}
      {showUsd && error && <p className="alert">{error}</p>}
    </div>
  )
}

// The same marks and callbacks are used when hardware acceleration is unavailable.
function Raster({ scene, grid, layers, marks, lines, active, tool, place, commit, pick, face, stream, clearance = 0 }: Props) {
  const {
    width: w,
    height: h,
    origin: [x, y],
  } = scene
  const drag = useRef<{ pointer: number; start: number[]; mark?: Mark; surface?: string } | null>(null)
  const r = w / 90
  const svg = useRef<SVGSVGElement>(null)
  // React owns static poses and replay. Live motion updates only the SVG
  // transforms and the new polyline vertices, even without WebGL.
  useLayoutEffect(() => {
    const root = svg.current
    if (!stream || !root) return
    const objects = new Map(Array.from(root.querySelectorAll<SVGGElement>('g[data-object]'),
      el => [el.dataset.object, el]))
    const paths = root.querySelectorAll('polyline')
    const previous = new Map<number, number[][]>()
    function draw() {
      const frame = stream!.read()
      for (const { key, pose } of frame?.marks ?? marks) {
        const el = objects.get(key)
        if (!el) continue
        el.setAttribute('transform', `translate(${pose[0]-x} ${h+y-pose[1]})`)
        el.firstElementChild?.setAttribute('transform', `rotate(${-(pose[2] || 0)*180/Math.PI})`)
      }
      for (const { index, points } of frame?.lines ?? lines.map((l,index) => ({ index, points:l.points }))) {
        const target = paths[index]?.points
        if (!target) continue
        if (previous.get(index) !== points || points.length < target.numberOfItems) target.clear()
        for (let i = target.numberOfItems; i < points.length; i++) {
          const p = root!.createSVGPoint()
          p.x = points[i][0]-x
          p.y = h+y-points[i][1]
          target.appendItem(p)
        }
        previous.set(index, points)
      }
    }
    draw()
    return stream.subscribe(draw)
  }, [stream, x, y, h, marks, lines])
  const point = (e: React.PointerEvent<SVGSVGElement>) => {
    const p = new DOMPoint(e.clientX, e.clientY).matrixTransform(e.currentTarget.getScreenCTM()!.inverse())
    return [x + p.x, h + y - p.y]
  }
  return (
    <div style={{ height: '100%', display: 'flex', flexDirection: 'column' }}>
      <small className="planHint">WebGL 不可用，已切换到二维地图。设备位置和角度可在属性栏调整。</small>
      <svg
        ref={svg}
        aria-label="二维场景画布"
        style={{ flex: 1, minHeight: 0, touchAction: 'none', cursor: 'crosshair' }}
        viewBox={`0 0 ${w} ${h}`}
        onPointerDown={(e) => {
          if (!e.isPrimary || e.button !== 0) return
          const hit = (e.target as SVGElement).closest<SVGElement>('[data-object],[data-face]')?.dataset
          drag.current = {
            pointer: e.pointerId,
            start: point(e),
            mark: marks.find((m) => m.key === hit?.object),
            surface: hit?.face,
          }
          e.currentTarget.setPointerCapture(e.pointerId)
        }}
        onPointerCancel={() => {
          drag.current = null
        }}
        onPointerUp={(e) => {
          const d = drag.current
          if (!d || d.pointer !== e.pointerId) return
          drag.current = null
          const end = point(e)
          if (tool === 'face') {
            if (d.surface && layers.stop && (!scene.defaults || layers.solids)) face(d.surface)
            return
          }
          if (tool !== 'select') {
            place(d.start, end)
            return
          }
          const m = d.mark
          if (!m || !marks.some((mark) => mark.key === m.key)) return
          pick(m.key)
          const dx = end[0] - d.start[0],
            dy = end[1] - d.start[1]
          if (!m.locked && Math.hypot(dx, dy) > 0.005)
            commit(m.key, [m.pose[0] + dx, m.pose[1] + dy, m.pose[2]])
        }}
      >
        {layers.map && (
          <image
            href={'data:image/png;base64,' + scene.png}
            width={w}
            height={h}
            preserveAspectRatio="none"
          />
        )}
        {grid && <image href={grid.image} width={grid.width} height={grid.height}
          y={-grid.height} opacity={.68} preserveAspectRatio="none" style={{imageRendering: 'pixelated'}}
          transform={`translate(${grid.origin[0]-x} ${h+y-grid.origin[1]}) rotate(${-grid.origin[2]*180/Math.PI})`} />}
        {lines.map((l, i) => (
          <polyline
            key={i}
            points={l.points.map((p) => p[0] - x + ',' + (h + y - p[1])).join(' ')}
            stroke={l.color}
            strokeDasharray={l.trace ? undefined : r}
            strokeWidth={r / 5}
            fill="none"
          />
        ))}
        {marks
          .filter((m) => !m.ghost)
          .sort((a, b) => Number(!!b.zone) - Number(!!a.zone))
          .map((m) => {
            const color = m.bad ? '#d70015' : m.color
            return (
              <g
                key={m.key}
                data-object={m.key}
                transform={`translate(${m.pose[0] - x} ${h + y - m.pose[1]})`}
                fill={color}
              >
                <g transform={`rotate(${-(m.pose[2] || 0)*180/Math.PI})`}>
                {m.zone || m.assembly ? (
                  <>
                    {m.layer !== 'zone' && layers.envelope && clearance > 0 && (
                      <rect
                        x={-(m.zone?.[0] ?? (m.assembly!.envelope[2] - m.assembly!.envelope[0])) / 2 - clearance}
                        y={-(m.zone?.[1] ?? (m.assembly!.envelope[3] - m.assembly!.envelope[1])) / 2 - clearance}
                        width={(m.zone?.[0] ?? (m.assembly!.envelope[2] - m.assembly!.envelope[0])) + clearance * 2}
                        height={(m.zone?.[1] ?? (m.assembly!.envelope[3] - m.assembly!.envelope[1])) + clearance * 2}
                        fill="#c76b0c"
                        fillOpacity={0.08}
                        stroke="#c76b0c"
                        strokeWidth={r / 7}
                        strokeDasharray={`${r * 0.6} ${r * 0.35}`}
                      />
                    )}
                    <rect
                      x={-(m.zone?.[0] ?? (m.assembly!.envelope[2] - m.assembly!.envelope[0])) / 2}
                      y={-(m.zone?.[1] ?? (m.assembly!.envelope[3] - m.assembly!.envelope[1])) / 2}
                      width={m.zone?.[0] ?? (m.assembly!.envelope[2] - m.assembly!.envelope[0])}
                      height={m.zone?.[1] ?? (m.assembly!.envelope[3] - m.assembly!.envelope[1])}
                      fillOpacity={0.2}
                      stroke={color}
                      strokeWidth={r / 6}
                    />
                  </>
                ) : (
                  <circle r={r} stroke={active === m.key ? '#e06c0a' : 'white'} strokeWidth={r / 4} />
                )}
                {m.layer === 'car' && <path d={`M ${-r*.5} ${-r*.6} L ${r} 0 L ${-r*.5} ${r*.6} Z`} />}
                </g>
                {layers.labels && (
                  <text textAnchor="middle" y={-1.5 * r} fontSize={1.5 * r}>
                    {m.title}
                  </text>
                )}
              </g>
            )
          })}
        {tool === 'face' &&
          layers.stop &&
          (!scene.defaults || layers.solids) &&
          scene.faces.map((f) => (
            <circle
              key={f.id}
              data-face={f.id}
              fill="#e06c0a"
              cx={f.station_map[0] - x}
              cy={h + y - f.station_map[1]}
              r={r}
            />
          ))}
      </svg>
    </div>
  )
}
