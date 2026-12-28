import { useEffect, useRef, useState } from 'react'
import { api, message, type Draft, type Scene } from './api'
import PlanCanvas, { type Mark } from './PlanCanvas'
import type { AssemblyData } from './VehicleStage'
import './manualDrive.css'

type Frame = { center: number[]; twist: number[]; blocked: string; clearance: number; lateral: boolean; distance: number }
type Loaded = { scene: Scene; assembly: AssemblyData; id: string; frame: Frame }
const noop = () => {}
const bindings = ['KeyW','KeyS','KeyA','KeyD','KeyQ','KeyE','ArrowUp','ArrowDown','ArrowLeft','ArrowRight','Space']

export default function ManualDrive({ draft, close }: { draft: Draft; close: () => void }) {
  const dialog = useRef<HTMLDialogElement>(null)
  const [loaded, setLoaded] = useState<Loaded>()
  const [error, fail] = useState('')
  const [speed, setSpeed] = useState(.35)
  const [follow, track] = useState(true)
  const [flat, setFlat] = useState(true)
  const [epoch, reset] = useState(0)
  const [halted, pause] = useState(false)
  const [keys, highlight] = useState<string[]>([])
  const speedNow = useRef(speed)
  const commands = useRef({ stop: false, reset: false })
  const held = useRef(new Set<string>())
  const trail = useRef<number[][]>([])
  function stop() {
    held.current.clear()
    highlight([])
    commands.current.stop = true
    pause(true)
  }
  useEffect(() => {
    const node = dialog.current!
    node.showModal()
    let done = false, id = '', timer = 0, seq = 0
    const release = () => { if (id) void api(`manual/${id}/close`, {}).catch(noop) }
    const pressed = held.current
    const key = (e: KeyboardEvent) => {
      if (!bindings.includes(e.code) || e.isComposing) return
      if (e.type === 'keyup') {
        pressed.delete(e.code)
        highlight([...pressed])
        return
      }
      if (e.code !== 'Space' && (e.ctrlKey || e.altKey || e.metaKey ||
          (e.target instanceof HTMLElement && e.target.closest('input,select,textarea,[contenteditable=true]')))) return
      e.preventDefault()
      e.stopPropagation()
      if (e.code === 'Space') { stop(); return }
      if (e.repeat || !id) return
      if (e.target instanceof HTMLButtonElement) node.focus()
      pause(false)
      pressed.add(e.code)
      highlight([...pressed])
    }
    const hidden = () => { if (document.hidden) stop() }
    async function begin() {
      const [scene, assembly] = await Promise.all([
        api<Scene>('scene/'+draft.source, draft.layout ?? null), api<AssemblyData>('assembly/parts', draft),
      ])
      if (done) return
      const initial = await api<Frame & { key: string }>('manual', draft)
      id = initial.key
      if (done) { release(); return }
      let frame: Frame = initial
      trail.current = [frame.center.slice(0,2)]
      setLoaded({scene, assembly, id, frame})
      node.focus()
      let last = performance.now()
      const down = (...values: string[]) => Number(values.some(v => pressed.has(v)))
      async function tick() {
        if (done) return
        const now = performance.now()
        if (now-last > 250 && (pressed.size || frame.twist.some(Boolean))) stop()
        const ticks = Math.min(6, Math.floor((now-last)*.06))
        const cmd = commands.current
        if (!pressed.size && !frame.twist.some(Boolean) && !cmd.reset && !cmd.stop) last = now
        else if (ticks || cmd.stop || cmd.reset) {
          commands.current = {stop: false, reset: false}
          last = Math.max(now-17, last + ticks*1000/60)
          frame = await api<Frame>(`manual/${id}`, {sequence: ++seq, ticks: ticks || 1, ...cmd, speed: speedNow.current,
            forward: down('KeyW','ArrowUp')-down('KeyS','ArrowDown'), turn: down('KeyA','ArrowLeft')-down('KeyD','ArrowRight'),
            side: frame.lateral ? down('KeyQ')-down('KeyE') : 0})
          if (done) return
          const p = frame.center.slice(0,2), end = trail.current.at(-1)!
          if (cmd.reset) trail.current = [p]
          else if (Math.hypot(p[0]-end[0],p[1]-end[1]) > .002) trail.current = [...trail.current.slice(-3999), p]
          setLoaded({scene, assembly, id, frame})
        }
        timer = window.setTimeout(() => tick().catch(onError), 16)
      }
      await tick()
    }
    function onError(e: unknown) { if (!done) { stop(); fail(message(e)) } }
    window.addEventListener('blur', stop)
    document.addEventListener('visibilitychange', hidden)
    node.addEventListener('keydown', key, true)
    node.addEventListener('keyup', key, true)
    begin().catch(onError)
    return () => {
      done = true
      window.clearTimeout(timer)
      window.removeEventListener('blur', stop)
      document.removeEventListener('visibilitychange', hidden)
      node.removeEventListener('keydown', key, true)
      node.removeEventListener('keyup', key, true)
      node.close()
      release()
    }
  }, [draft])
  const f = loaded?.frame
  const marks: Mark[] = f ? [{layer:'car',key:'vehicle',title:'',pose:f.center,assembly:loaded!.assembly,color:'#006fd6',locked:true}] : []
  draft.keepouts?.forEach(([x,y,u,v],i) => marks.push({layer:'zone',key:'keep'+i,pose:[(x+u)/2,(y+v)/2,0],zone:[u-x,v-y],bad:true,locked:true,title:'禁行区',color:'#be3434'}))
  if (!draft.missing_goal && draft.single_goal) marks.push({layer:'goal',key:'target',pose:draft.goal,color:'#00756c',title:'终点参考',locked:true,assembly:loaded?.assembly})
  return <dialog className="manualDrive" ref={dialog} aria-labelledby="manualHeading" onCancel={e => {e.preventDefault(); close()}}>
    <header><strong id="manualHeading">键盘试驾</strong><span>车身包络与静态净距 · 仅本地试路，不启动导航</span><button onClick={close}>退出试驾 Esc</button></header>
    {error ? <p role="alert">{error}</p> : !loaded || !f ? <p>正在核对地图和起点…</p> : <>
      <div className="manualActions">
        <label>速度比例 <select value={speed} onChange={e => {speedNow.current=+e.target.value;setSpeed(+e.target.value);dialog.current?.focus()}}>
          {[.1,.2,.35,.6,1].map(v => <option key={v} value={v}>{Math.round(v*100)}%</option>)}
        </select></label>
        <button onClick={() => setFlat(!flat)}>{flat?'三维':'二维'}</button>
        <button aria-pressed={follow} onClick={() => track(!follow)}>{follow?'跟随车辆':'查看全图'}</button>
        <button onClick={() => {stop(); commands.current.reset = true; reset(v=>v+1)}}>回到起点</button>
        <button onClick={stop}>急停 Space</button>
        <strong role="status" data-blocked={!!f.blocked}>{f.blocked || (halted?'已暂停 · 再按方向键继续':f.twist.some(Boolean)?'试驾中':'就绪')}</strong>
      </div>
      <div className="rehearsalViewport" onPointerDown={()=>dialog.current?.focus()}>
        <PlanCanvas scene={loaded.scene} matrix={loaded.scene.map_from_world} flat={flat} fine={false} marks={marks}
          lines={[{points:trail.current,color:'#076cc9',trace:true}]} active="vehicle" tool="preview" equipment={noop}
          pick={noop} hover={noop} commit={noop} face={noop} place={noop} focus={0} follow={follow} reset={epoch}
          layers={{map:true,solids:true,usd:false,labels:true,envelope:true,stop:true}} clearance={f.clearance}/>
      </div>
      <footer><span>车身中心 {f.center[0].toFixed(3)}，{f.center[1].toFixed(3)} m · {(f.center[2]*180/Math.PI).toFixed(1)}°</span>
        <span>已行驶 {f.distance.toFixed(2)} m</span><span>纵向 / 横向 {f.twist[0].toFixed(2)} / {f.twist[1].toFixed(2)} m/s</span><span>外扩 {Math.round(f.clearance*1000)} mm</span></footer>
      <footer>{[['W','S','前进 / 后退'],['A','D','左转 / 右转'],...(f.lateral?[['Q','E','左移 / 右移']]:[])].map(([a,b,label]) => <span key={a}>{[a,b].map(k=><kbd key={k} data-held={keys.includes('Key'+k)}>{k}</kbd>)} {label}</span>)}
        <span>方向键也可驾驶 · 松键减速 · 失焦急停 · 不判断单向与动态障碍</span></footer>
    </>}
  </dialog>
}
