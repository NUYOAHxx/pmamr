import * as T from 'three'

type Hit = { id: number; point?: T.Vector3; normal?: T.Vector3 }

// Transform the actual hit triangle's normal, including the instance scale and USD axes.
function surface(mesh: T.InstancedMesh, instance: number, hit: T.Intersection, ray: T.Raycaster): Hit {
  const matrix = new T.Matrix4()
  mesh.getMatrixAt(instance, matrix)
  const normal = hit.face?.normal.clone().applyNormalMatrix(
    new T.Matrix3().getNormalMatrix(matrix.premultiply(mesh.matrixWorld)),
  )
  if (normal && normal.dot(ray.ray.direction) > 0) normal.negate()
  return { id: mesh.userData.owners[instance], point: hit.point, normal }
}

export function pickSurface(mesh: T.InstancedMesh, instance: number, ray: T.Raycaster) {
  const proxy = new T.Mesh(mesh.geometry, mesh.material)
  mesh.getMatrixAt(instance, proxy.matrixWorld)
  proxy.matrixWorld.premultiply(mesh.matrixWorld)
  const hit = ray.intersectObject(proxy, false)[0]
  return hit && surface(mesh, instance, hit, ray)
}

export function createPicker(renderer: T.WebGLRenderer, scene: T.Scene, root: T.Group, camera: T.PerspectiveCamera) {
  // RGB8 provides 24 exact ID bits for at most 2 million instances. Zero is background.
  const material = new T.ShaderMaterial({
    glslVersion: T.GLSL3,
    side: T.DoubleSide,
    uniforms: { first: { value: 0 } },
    vertexShader: `
      uniform int first;
      flat out int instance;
      void main() {
        instance = first + gl_InstanceID;
        gl_Position = projectionMatrix * modelViewMatrix * instanceMatrix * vec4(position, 1.0);
      }`,
    fragmentShader: `
      flat in int instance;
      out vec4 result;
      void main() {
        result = vec4(float(instance & 255), float((instance >> 8) & 255),
                      float((instance >> 16) & 255), 255.0) / 255.0;
      }`,
  })
  const target = new T.WebGLRenderTarget(1, 1)
  const offsets = new WeakMap<T.Object3D, number>()
  material.onBeforeRender = (_renderer, _scene, _camera, _geometry, mesh) => {
    material.uniforms.first.value = offsets.get(mesh)
    material.uniformsNeedUpdate = true
  }
  let enabled = true
  function dispose() {
    if (!enabled) return
    enabled = false
    target.dispose()
    material.dispose()
  }
  function identify(meshes: T.InstancedMesh[], e: PointerEvent) {
    let next = 1
    for (const mesh of meshes) {
      offsets.set(mesh, next)
      next += mesh.count
    }
    const rect = renderer.domElement.getBoundingClientRect()
    const lens = camera.clone()
    // Centre the single pixel on the exact pointer ray, including subpixel coordinates.
    lens.setViewOffset(rect.width, rect.height, e.clientX - rect.left - 0.5, e.clientY - rect.top - 0.5, 1, 1)
    const hidden = scene.children.filter((child) => child !== root && child.visible)
    const clear = renderer.getClearColor(new T.Color()), alpha = renderer.getClearAlpha()
    const override = scene.overrideMaterial, previous = renderer.getRenderTarget()
    const pixel = new Uint8Array(4)
    try {
      hidden.forEach((child) => (child.visible = false))
      scene.overrideMaterial = material
      renderer.setClearColor(0, 0)
      renderer.setRenderTarget(target)
      renderer.render(scene, lens)
      renderer.readRenderTargetPixels(target, 0, 0, 1, 1, pixel)
    } finally {
      renderer.setRenderTarget(previous)
      renderer.setClearColor(clear, alpha)
      scene.overrideMaterial = override
      hidden.forEach((child) => (child.visible = true))
    }
    const id = pixel[0] + 256 * pixel[1] + 65536 * pixel[2]
    if (!id) return
    for (const mesh of meshes) {
      const instance = id - offsets.get(mesh)!
      if (instance >= 0 && instance < mesh.count) return { mesh, instance }
    }
    throw new Error('无效的场景实例编号')
  }
  function pick(meshes: T.InstancedMesh[], ray: T.Raycaster, e: PointerEvent, precise: boolean): Hit | undefined {
    if (enabled) {
      try {
        const candidate = identify(meshes, e)
        if (!candidate) return
        const { mesh, instance } = candidate
        if (!precise) return { id: mesh.userData.owners[instance] }
        const exact = pickSurface(mesh, instance, ray)
        if (exact) return exact
      } catch {
        dispose()
      }
    }
    const hit = ray.intersectObjects(meshes, false)[0]
    if (hit && hit.instanceId !== undefined) return surface(hit.object as T.InstancedMesh, hit.instanceId, hit, ray)
  }
  return { pick, dispose }
}
