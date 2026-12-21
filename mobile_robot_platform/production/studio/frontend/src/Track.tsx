import { useRef, useEffect, useState } from 'react'
import * as T from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { api, request, message } from './api'
import type { Frame } from './Replay'
import type { AssemblyData } from './VehicleStage'
import { vehicle, dispose } from './Overlay'
import { decode, populate } from './UsdView'
type Body = {
  scene?: string
  floor?: number
  assembly?: AssemblyData
  length: number
  width: number
  height: number
  center_x: number
  center_y: number
  payload: number[]
  wheels: {
    sign?: number
    fork?: string[]
    spinning?: string[]
    radius: number
    width: number
    x: number
    y: number
    yaw: number
  }[]
}
export default function Track({ frames, frame, path }: { frames: Frame[]; frame: Frame; path: string }) {
  const host = useRef<HTMLDivElement>(null),
    update = useRef<(f: Frame) => void>(() => {}),
    current = useRef(frame)
  current.current = frame
  const [context, toggle] = useState(true),
    [options, show] = useState({ scene: false })
  const [note, set] = useState('')
  const sceneRoot = useRef<T.Group | null>(null),
    contextRef = useRef(context)
  contextRef.current = context
  useEffect(() => {
    if (sceneRoot.current) {
      sceneRoot.current.visible = context
      update.current(current.current)
    }
  }, [context])
  useEffect(() => {
    const el = host.current!,
      c = new AbortController()
    let release = () => {}
    api<Body | null>('runs/' + path + '&geometry=true', undefined, c.signal)
      .then((body) => {
        if (c.signal.aborted) return
        if (!body) {
          set('无车辆快照，仅显示平面轨迹')
          return
        }
        show({ scene: !!body.scene })
        const renderer = new T.WebGLRenderer({ antialias: true }),
          world = new T.Scene(),
          camera = new T.PerspectiveCamera(40, 1, 0.01, 5000)
        renderer.setClearColor(0xf5f5f7)
        el.appendChild(renderer.domElement)
        camera.up.set(0, 0, 1)
        const controls = new OrbitControls(camera, renderer.domElement),
          robot = new T.Group()
        const light = new T.DirectionalLight(0xffffff, 2)
        light.position.set(3, -2, 6)
        world.add(robot, light, new T.AmbientLight(0xffffff, 1.6))
        const assembly = body.assembly
        const detail = assembly ? vehicle(assembly) : undefined
        if (detail) robot.add(detail)
        set(detail ? '按冻结参数重建装配 · 拖动旋转、滚轮缩放' : '历史快照 · 简化车体')
        function box(l: number, w: number, h: number, x: number, y: number, z: number, color: number) {
          if (detail) return
          const obj = new T.Mesh(
            new T.BoxGeometry(l, w, h),
            new T.MeshStandardMaterial({ color, transparent: true, opacity: 0.62 }),
          )
          obj.position.set(x, y, z)
          robot.add(obj)
        }
        const { length: l, width: w, height: h, center_x: x, center_y: y } = body
        box(l, w, h, x, y, h / 2, 0x0071e3)
        box(0.05, w * 0.72, 0.025, x + l * 0.42, y, h + 0.013, 0xffad38)
        if (body.payload.length === 5) {
          const [a, b, d, u, v] = body.payload
          box(a, b, d, x + u, y + v, h + d / 2, 0xbf8340)
        }
        const wheels = body.wheels.map((q) => {
          const pivot = new T.Group(),
            rotor = new T.Group()
          pivot.position.set(q.x, q.y, q.radius)
          robot.add(pivot)
          pivot.add(rotor)
          pivot.rotation.z = q.yaw
          if (detail) {
            for (const obj of [...detail.children]) {
              if (q.spinning?.includes(obj.name)) rotor.attach(obj)
              else if (q.fork?.includes(obj.name)) pivot.attach(obj)
            }
            return { pivot, rotor, q }
          }
          const rim = new T.Mesh(
            new T.CylinderGeometry(q.radius, q.radius, q.width, 24),
            new T.MeshStandardMaterial({ color: 0x243749 }),
          )
          const spoke = new T.Mesh(
            new T.BoxGeometry(q.radius, q.width + 0.006, 0.014),
            new T.MeshBasicMaterial({ color: 0xffac39 }),
          )
          spoke.position.x = q.radius / 2
          rotor.add(rim, spoke)
          return { pivot, rotor, q }
        })
        const line = new T.Line(
          new T.BufferGeometry().setFromPoints(frames.map((f) => new T.Vector3(f.x, f.y, 0))),
          new T.LineBasicMaterial({ color: 0x0071e3 }),
        )
        world.add(line)
        for (const f of frames)
          if (f.hit) {
            const m = new T.Mesh(new T.SphereGeometry(0.09), new T.MeshBasicMaterial({ color: 0xe53935 }))
            m.position.set(f.x, f.y, 0.12)
            world.add(m)
          }
        const bounds = new T.Box3().setFromObject(line),
          center = bounds.getCenter(new T.Vector3()),
          span = Math.max(2, l * 2, bounds.getSize(new T.Vector3()).length())
        camera.position.copy(center).add(new T.Vector3(0.27, -0.85, 1.42).multiplyScalar(span))
        controls.target.copy(center)
        controls.update()
        const draw = () => renderer.render(world, camera)
        controls.addEventListener('change', draw)
        const resize = () => {
          const width = Math.max(1, el.clientWidth),
            height = Math.max(220, Math.min(420, Math.round(width * 0.36)))
          renderer.setSize(width, height)
          camera.aspect = width / height
          camera.updateProjectionMatrix()
          draw()
        }
        if (body.scene) {
          request(
            'usd/' + body.scene + (body.scene.includes('?') ? '&' : '?') + 'detail=auto',
            undefined,
            c.signal,
          )
            .then((r) => r.arrayBuffer())
            .then((bytes) => {
              if (c.signal.aborted) return
              const root = new T.Group()
              const source = decode(bytes)
              if (source.index.overview) set('现场背景为外廓概览，轨迹来自试验记录。')
              const { material } = populate(root, source)
              material.transparent = true
              material.depthWrite = false
              material.opacity = 0.31
              root.position.z = -(body.floor ?? 0)
              root.visible = contextRef.current
              sceneRoot.current = root
              world.add(root)
              draw()
            })
            .catch((e) => {
              if (!c.signal.aborted) set(message(e))
            })
        }
        const observer = new ResizeObserver(resize)
        observer.observe(el)
        resize()
        update.current = (f) => {
          robot.position.set(f.x, f.y, 0)
          robot.rotation.z = f.yaw
          wheels.forEach(({ pivot, rotor, q }, i) => {
            pivot.rotation.z = q.yaw + (f.steer[i] ?? 0)
            rotor.rotation.y = (q.sign ?? 1) * (f.spins[i] ?? 0)
          })
          draw()
        }
        update.current(current.current)
        release = () => {
          sceneRoot.current = null
          observer.disconnect()
          controls.dispose()
          dispose(world)
          renderer.dispose()
          renderer.domElement.remove()
          update.current = () => {}
        }
      })
      .catch((e) => {
        if (!c.signal.aborted) set(message(e))
      })
    return () => {
      c.abort()
      release()
    }
  }, [path, frames])
  useEffect(() => update.current(frame), [frame])
  return (
    <>
      <p>{note || '三维回放 · 车身与载荷简化显示，橙条为车头。拖动旋转，滚轮缩放。'}</p>
      {options.scene && <button onClick={() => toggle(!context)}>{context ? '隐藏厂房' : '显示厂房'}</button>}
      <div ref={host} style={{ minWidth: 0, overflow: 'hidden' }} />
    </>
  )
}
