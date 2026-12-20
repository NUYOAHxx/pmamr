import { useEffect, useLayoutEffect, useRef, useState } from 'react'
import * as THREE from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import type { StructureGroup } from './api'

export type Part = {
  name: string
  mesh: number
  size: number[]
  position: number[]
  rotation: number[]
  color: number[]
}
export type AssemblyData = {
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
  if (name === 'Payload') return 'load'
  if (name.startsWith('Caster')) return 'caster'
  if (name.includes('/') || /^(DriveFoot|Motor|Gearbox)/.test(name)) return 'drive'
  if (/^(Deck|Grip|LeftTrack|RightTrack)/.test(name)) return 'deck'
  return 'body'
}

export default function VehicleStage({
  data,
  section,
  view,
  pick,
  part,
  spread,
  envelope,
}: {
  data: AssemblyData
  section: Section
  view: { name: View }
  pick: (part: Part) => void
  part?: Part
  spread: number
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
        draw: (section: Section, spread: number, envelope: boolean, part?: Part) => void
      }
    | undefined
  >(undefined)
  useLayoutEffect(() => {
    const el = holder.current!
    let renderer: THREE.WebGLRenderer
    try {
      renderer = new THREE.WebGLRenderer({ antialias: true })
    } catch {
      setUnavailable(true)
      return
    }
    const canvas = renderer.domElement
    canvas.setAttribute('aria-label', '三维装配，点选零件切换参数')
    renderer.setPixelRatio(Math.min(2, window.devicePixelRatio))
    renderer.setClearColor(0xf5f5f7)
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
    let radius = 1,
      center = new THREE.Vector3(),
      meshes: THREE.Mesh<THREE.BufferGeometry, THREE.MeshStandardMaterial>[] = []
    let geometries: THREE.BufferGeometry[] = []
    const release = () => {
      meshRoot.clear()
      meshes.forEach((m) => m.material.dispose())
      geometries.forEach((g) => g.dispose())
      meshes = []
      geometries = []
    }
    const render = () => renderer.render(scene, camera)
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
      renderer.setSize(w, h)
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
    const draw = (section: Section, spread: number, envelope: boolean, part?: Part) => {
      edges.visible = envelope
      grid.visible = section !== '底盘'
      for (const m of meshes) {
        const p = m.userData.part as Part,
          group = category(p.name)
        m.visible =
          section === '整车' ||
          (section === '底盘'
            ? group === 'drive' ||
              group === 'caster' ||
              p.name === 'Chassis' ||
              p.name.startsWith('Crossmember')
            : !/(Cabinet|Door|Seal|Vent|Fascia|Gasket|Front$|Deck|Payload|^Grip|Hinge|Latch)/.test(
                p.name,
              ))
        m.material.emissive.set(p.name === part?.name ? 0x0071e3 : 0x000000)
        m.position.fromArray(p.position).sub(center)
        if (spread) {
          const k = spread / 100
          m.position.x *= 1 + k * 0.33
          m.position.y *= 1 + k * 0.75
          m.position.z *= 1 + k * 1.2
        }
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
      renderer.dispose()
      renderer.forceContextLoss()
      canvas.remove()
    }
  }, [])
  useEffect(() => stage.current?.setModel(data), [data])
  useEffect(() => stage.current?.reset(view.name), [view])
  useEffect(
    () => stage.current?.draw(section, spread, envelope, part),
    [section, spread, envelope, part, data],
  )
  return (
    <div className="vehicleStage" ref={holder}>
      {unavailable && <p>浏览器未启用 WebGL 2。仍可调整参数、导出 GLB，或打开下方离线评审。</p>}
    </div>
  )
}
