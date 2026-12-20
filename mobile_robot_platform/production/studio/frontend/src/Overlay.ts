import * as T from 'three'
import type { AssemblyData } from './VehicleStage'
export function vehicle(data: AssemblyData) {
  const group = new T.Group()
  const geometries = data.meshes.map((m) => {
    const g = new T.BufferGeometry()
    g.setAttribute('position', new T.Float32BufferAttribute(m.vertices, 3))
    g.setIndex(m.indices)
    g.computeVertexNormals()
    return g
  })
  for (const p of data.parts) {
    const mesh = new T.Mesh(
      geometries[p.mesh],
      new T.MeshStandardMaterial({ color: new T.Color().fromArray(p.color), side: T.DoubleSide }),
    )
    mesh.name = p.name
    mesh.position.fromArray(p.position)
    mesh.quaternion.fromArray(p.rotation)
    group.add(mesh)
  }
  return group
}
export function dispose(root: T.Object3D) {
  root.traverse((o) => {
    if (o instanceof T.Mesh || o instanceof T.Line) {
      o.geometry.dispose()
      for (const m of [o.material].flat()) m.dispose()
      if (o instanceof T.InstancedMesh) o.dispose()
    }
  })
  root.removeFromParent()
}
export function transform(p: number[], t: number[], inverse = false) {
  const [x, y, a] = p,
    [tx, ty, b] = t,
    c = Math.cos(b),
    s = Math.sin(b)
  const yaw = a + (inverse ? -b : b)
  return [
    ...(inverse
      ? [(x - tx) * c + (y - ty) * s, (y - ty) * c - (x - tx) * s]
      : [tx + x * c - y * s, ty + y * c + x * s]),
    Math.atan2(Math.sin(yaw), Math.cos(yaw)),
  ]
}
