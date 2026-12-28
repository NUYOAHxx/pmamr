import type { WebGLRenderer } from 'three'

// OrbitControls, ResizeObserver and a model update can all invalidate one frame.
export function sceneFrame(draw: () => void) {
  let frame = 0
  const render = () => {
    if (frame) return
    frame = requestAnimationFrame(() => {
      frame = 0
      draw()
    })
  }
  return { render, cancel: () => cancelAnimationFrame(frame) }
}

// Reassigning canvas.width clears the backing store even at the same resolution.
export function resizeCanvas(renderer: WebGLRenderer, width: number, height: number) {
  const ratio = renderer.getPixelRatio()
  const canvas = renderer.domElement
  if (canvas.width !== Math.floor(width * ratio) || canvas.height !== Math.floor(height * ratio))
    renderer.setSize(width, height)
}
