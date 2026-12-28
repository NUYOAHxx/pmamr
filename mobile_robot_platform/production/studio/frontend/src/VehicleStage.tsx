import { useEffect, useLayoutEffect, useRef, useState } from 'react'
import * as THREE from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { sceneFrame, resizeCanvas } from './sceneFrame'
import type { StructureGroup } from './api'

export type Part = {
  name: string
  mesh: number
  size: number[]
  position: number[]
  rotation: number[]
  color: number[]
}
type OpticalPose = { name: string; origin: number[]; yaw_deg: number; fov_deg: number }
export type AssemblyData = {
  lift_limit_mm?: number
  coverage?: {
    roof_blocked_deg: number
    masks: Record<string, boolean[]>
    height_matrix?: Record<string, Record<string, number>>
    directions: Record<string, number>
    cameras: { name: string; blocked: Record<string, number>; total: number }[]
  }
  sensors?: {
    mount: number[] | null
    scanners: OpticalPose[]
    cameras: OpticalPose[]
    camera: number[] | null
    lidar: number[] | null
    pitch_deg: number
    horizontal_deg: number
    vertical_deg: number
    ground_near_m: number | null
    record_rgb: boolean
  } | null
  parts: Part[]
  meshes: { vertices: number[]; indices: number[] }[]
  center: number[]
  envelope: number[]
  wheels: number
  caster_count: number
  dimensions: { envelope_height_mm: number; envelope_width_mm: number; envelope_length_mm: number }
}
export type Section = '整车' | '底盘' | '去外壳'
export type View = '轴测' | '正视' | '底视' | '顶视'
export function category(name: string): StructureGroup {
  if (name.startsWith('Sensor')) return 'sensors'
  if (name === 'Payload') return 'load'
  if (name.startsWith('Caster')) return 'caster'
  if (name.includes('/') || /^(DriveFoot|Motor|Gearbox)/.test(name)) return 'drive'
  if (/^(Deck|Grip|LeftTrack|RightTrack)/.test(name)) return 'deck'
  return 'body'
}

export default function VehicleStage({
  data,
  wheel = '',
  yaw = 0,
  section,
  view,
  pick,
  part,
  spread,
  showSensors,
  envelope,
}: {
  data: AssemblyData
  wheel?: string
  yaw?: number
  section: Section
  view: { name: View }
  pick: (part: Part) => void
  part?: Part
  spread: number
  showSensors?: boolean
  envelope: boolean
}) {
  const holder = useRef<HTMLDivElement>(null),
    select = useRef(pick)
  const [unavailable, setUnavailable] = useState(false)
  select.current = pick
  const stage = useRef<
    | {
        setModel: (data: AssemblyData) => void
        reset: (view: View) => void
        draw: (
          section: Section,
          spread: number,
          envelope: boolean,
          part?: Part,
          showSensors?: boolean,
          wheel?: string,
          yaw?: number,
        ) => void
      }
    | undefined
  >(undefined)
  useLayoutEffect(() => {
    const el = holder.current!
    let renderer: THREE.WebGLRenderer
    try {
      renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true })
    } catch {
      setUnavailable(true)
      return
    }
    const canvas = renderer.domElement
    canvas.setAttribute('aria-label', '三维装配，点选零件切换参数')
    renderer.setPixelRatio(Math.min(2, window.devicePixelRatio))
    renderer.setClearColor(0x000000, 0)
    el.appendChild(canvas)
    const scene = new THREE.Scene(),
      camera = new THREE.OrthographicCamera(-1, 1, 1, -1, 0.001, 100)
    camera.up.set(0, 0, 1)
    const controls = new OrbitControls(camera, canvas)
    controls.minZoom = 0.15
    controls.maxZoom = 30
    const sun = new THREE.DirectionalLight(0xffffff, 2.5)
    sun.position.set(2, -4, 6)
    const rim = new THREE.DirectionalLight(0xffffff, 1.7)
    rim.position.set(-3, 1, 2)
    scene.add(new THREE.HemisphereLight(0xffffff, 0xd2d2d7, 2.2), sun, rim)
    const meshRoot = new THREE.Group()
    scene.add(meshRoot)
    const grid = new THREE.GridHelper(5, 50, 0xc7c7cc, 0xe8e8ed)
    grid.rotation.x = Math.PI / 2
    scene.add(grid)
    const cube = new THREE.BoxGeometry(1, 1, 1)
    const edges = new THREE.LineSegments(
      new THREE.EdgesGeometry(cube),
      new THREE.LineBasicMaterial({ color: 0x0071e3 }),
    )
    cube.dispose()
    scene.add(edges)
    const sight = new THREE.Group()
    scene.add(sight)
    let radius = 1,
      center = new THREE.Vector3(),
      meshes: THREE.Mesh<THREE.BufferGeometry, THREE.MeshStandardMaterial>[] = []
    let geometries: THREE.BufferGeometry[] = []
    const release = () => {
      for (const line of sight.children) {
        const segment = line as THREE.LineSegments<THREE.BufferGeometry, THREE.LineBasicMaterial>
        segment.geometry.dispose()
        segment.material.dispose()
      }
      sight.clear()
      meshRoot.clear()
      meshes.forEach((m) => m.material.dispose())
      geometries.forEach((g) => g.dispose())
      meshes = []
      geometries = []
    }
    const { render, cancel } = sceneFrame(() => renderer.render(scene, camera))
    const resize = () => {
      const w = el.clientWidth,
        h = el.clientHeight
      if (!w || !h) return
      const k = radius / Math.min(w, h)
      camera.left = -k * w
      camera.right = k * w
      camera.top = k * h
      camera.bottom = -k * h
      camera.updateProjectionMatrix()
      resizeCanvas(renderer, w, h)
      render()
    }
    const reset = (name: View) => {
      const directions = {
        轴测: [1.65, -1.95, 1.25],
        正视: [1, 0, 0],
        底视: [1e-5, 0, -1],
        顶视: [1e-5, 0, 1],
      }
      camera.position.fromArray(directions[name]).normalize().multiplyScalar(20)
      controls.target.set(0, 0, 0)
      camera.zoom = 1
      camera.updateProjectionMatrix()
      controls.update()
      render()
    }
    const setModel = (data: AssemblyData) => {
      release()
      const [x0, y0, x1, y1] = data.envelope,
        h = data.dimensions.envelope_height_mm / 1000
      center = new THREE.Vector3((x0 + x1) / 2, (y0 + y1) / 2, h / 2)
      radius = 0.55 * Math.hypot(x1 - x0, y1 - y0, h)
      const guide = (origin: number[], coords: number[], color: number) => {
        const geometry = new THREE.BufferGeometry()
        geometry.setAttribute('position', new THREE.Float32BufferAttribute(coords, 3))
        const lines = new THREE.LineSegments(
          geometry,
          new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.83 }),
        )
        lines.position.fromArray(origin).sub(center)
        sight.add(lines)
      }
      const rig = data.sensors
      const scanners = [...(rig?.scanners ?? [])]
      if (rig?.lidar) scanners.push({ origin: rig.lidar, name: 'Roof', yaw_deg: 0, fov_deg: 360 })
      for (const scan of scanners) {
        const clear: number[] = [],
          blocked: number[] = []
        for (let angle = 0; angle < 360; angle++) {
          if (Math.abs(((angle - scan.yaw_deg + 540) % 360) - 180) > scan.fov_deg / 2) continue
          const arc = data.coverage?.masks[scan.name]?.[angle] ? blocked : clear
          const radius = scan.name === 'Roof' ? 0.39 : 0.23
          for (const k of [angle, angle + 1])
            arc.push(radius * Math.cos((k * Math.PI) / 180), radius * Math.sin((k * Math.PI) / 180), 0)
        }
        if (clear.length) guide(scan.origin, clear, 0x008681)
        if (blocked.length) guide(scan.origin, blocked, 0xda4b29)
      }
      const cameras = [...(rig?.cameras ?? [])]
      if (rig?.camera)
        cameras.push({ origin: rig.camera, name: 'Front', yaw_deg: 0, fov_deg: rig.horizontal_deg })
      for (const cam of cameras) {
        const length = 0.26,
          y = length * Math.tan((cam.fov_deg * Math.PI) / 360),
          z = (y * 9) / 16
        const pitch = cam.name === 'Front' ? (rig!.pitch_deg * Math.PI) / 180 : 0,
          yaw = (cam.yaw_deg * Math.PI) / 180
        const corners = [
          [length, y, z],
          [length, -y, z],
          [length, -y, -z],
          [length, y, -z],
        ].map(([x, y, z]) => {
          const f = x * Math.cos(pitch) + z * Math.sin(pitch)
          return [
            f * Math.cos(yaw) - y * Math.sin(yaw),
            f * Math.sin(yaw) + y * Math.cos(yaw),
            z * Math.cos(pitch) - x * Math.sin(pitch),
          ]
        })
        guide(
          cam.origin,
          corners.flatMap((v, i) => [0, 0, 0, ...v, ...v, ...corners[(i + 1) % 4]]),
          0x006bed,
        )
      }
      grid.position.z = -h / 2 - 0.001
      edges.scale.set(x1 - x0, y1 - y0, h)
      geometries = data.meshes.map((m) => {
        const geo = new THREE.BufferGeometry()
        geo.setAttribute('position', new THREE.Float32BufferAttribute(m.vertices, 3))
        geo.setIndex(m.indices)
        const flat = geo.toNonIndexed()
        geo.dispose()
        flat.computeVertexNormals()
        return flat
      })
      meshes = data.parts.map((p) => {
        const color = new THREE.Color().setRGB(p.color[0], p.color[1], p.color[2], THREE.SRGBColorSpace)
        const mesh = new THREE.Mesh(
          geometries[p.mesh],
          new THREE.MeshStandardMaterial({
            color,
            metalness: 0.16,
            roughness: 0.62,
            side: THREE.DoubleSide,
          }),
        )
        mesh.quaternion.fromArray(p.rotation)
        mesh.userData.part = p
        meshRoot.add(mesh)
        return mesh
      })
      resize()
    }
    const draw = (
      section: Section,
      spread: number,
      envelope: boolean,
      part?: Part,
      showSensors = false,
      wheel = '',
      yaw = 0,
    ) => {
      const turn = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), (yaw * Math.PI) / 180)
      const axes = new Map(meshes.map((m) => [m.userData.part.name, m.userData.part.position]))
      const bounds = new THREE.Box3()
      sight.visible = !wheel && !!showSensors && !spread && section === '整车'
      edges.visible = !wheel && envelope
      grid.visible = !wheel && section !== '底盘'
      for (const m of meshes) {
        const p = m.userData.part as Part,
          group = category(p.name)
        m.visible = wheel
          ? p.name.startsWith(wheel + '/')
          : section === '整车' ||
            (section === '底盘'
              ? group === 'drive' ||
                group === 'caster' ||
                p.name === 'Chassis' ||
                p.name.startsWith('Crossmember')
              : !/(Cabinet|Door|Seal|Vent|Fascia|Gasket|Front$|Deck|Payload|^Grip|Hinge|Latch)/.test(p.name))
        m.material.emissive.set(p.name === part?.name ? 0x0071e3 : 0x000000)
        m.position.fromArray(p.position).sub(center)
        m.quaternion.fromArray(p.rotation)
        if (yaw && group === 'caster' && !/\/(Plate|Bolt|RaceOuter)/.test(p.name)) {
          const axis = axes.get(p.name.split('/')[0] + '/Plate')
          if (axis) {
            const pivot = new THREE.Vector3().fromArray(axis).sub(center)
            m.position.sub(pivot).applyQuaternion(turn).add(pivot)
            m.quaternion.premultiply(turn)
          }
        }
        if (wheel && m.visible) bounds.expandByObject(m)
        if (!wheel && spread) {
          const k = spread / 100
          m.position.x *= 1 + k * 0.33
          m.position.y *= 1 + k * 0.75
          m.position.z *= 1 + k * 1.2
        }
      }
      if (wheel && !bounds.isEmpty()) {
        const target = bounds.getCenter(new THREE.Vector3())
        camera.position.sub(controls.target).add(target)
        controls.target.copy(target)
        camera.zoom =
          (Math.min(camera.top, camera.right) * 1.6) / bounds.getSize(new THREE.Vector3()).length()
        camera.updateProjectionMatrix()
        controls.update()
      }
      render()
    }
    stage.current = { setModel, reset, draw }
    let down: THREE.Vector2 | undefined
    const start = (e: PointerEvent) => {
      if (e.isPrimary && e.button === 0) down = new THREE.Vector2(e.clientX, e.clientY)
    }
    const stop = (e: PointerEvent) => {
      if (!down || !e.isPrimary || down.distanceTo(new THREE.Vector2(e.clientX, e.clientY)) > 4) return
      down = undefined
      const rect = canvas.getBoundingClientRect(),
        ray = new THREE.Raycaster()
      ray.setFromCamera(
        new THREE.Vector2(
          (2 * (e.clientX - rect.left)) / rect.width - 1,
          1 - (2 * (e.clientY - rect.top)) / rect.height,
        ),
        camera,
      )
      const hit = ray.intersectObjects(
        meshes.filter((m) => m.visible),
        false,
      )[0]
      if (hit) select.current(hit.object.userData.part)
    }
    canvas.addEventListener('pointerdown', start)
    canvas.addEventListener('pointerup', stop)
    const observer = new ResizeObserver(resize)
    observer.observe(el)
    controls.addEventListener('change', render)
    return () => {
      stage.current = undefined
      observer.disconnect()
      controls.dispose()
      release()
      edges.geometry.dispose()
      edges.material.dispose()
      grid.geometry.dispose()
      grid.material.dispose()
      cancel()
      renderer.dispose()
      renderer.forceContextLoss()
      canvas.remove()
    }
  }, [])
  useEffect(() => stage.current?.setModel(data), [data])
  useEffect(() => stage.current?.reset(view.name), [view, wheel])
  useEffect(
    () => stage.current?.draw(section, spread, envelope, part, showSensors, wheel, yaw),
    [section, spread, envelope, part, data, showSensors, wheel, yaw, view],
  )
  return (
    <div className="vehicleStage" ref={holder}>
      {unavailable && <p>浏览器未启用 WebGL 2。仍可调整参数、导出 GLB，或使用导出包查看装配。</p>}
    </div>
  )
}
