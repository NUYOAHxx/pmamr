import { useEffect, useRef, useState } from 'react'
import { api, download, message, request, type Template, type Scene } from './api'
import './sliceMap.css'

export default function SliceMap({ asset, useMap }: {asset: string; useMap: (t: Template) => void}) {
  const ref = useRef<HTMLDialogElement>(null)
  const active = useRef<AbortController | null>(null)
  useEffect(() => () => active.current?.abort(), [])
  function cancelPending() {
    active.current?.abort()
    active.current = null
    setBusy(false)
  }
  const [result, setResult] = useState<{template:Template; image:string}>()
  const [busy, setBusy] = useState(false)
  const [error, warn] = useState('')
  const [crop, setCrop] = useState(false)
  const [heights, change] = useState(['5','1000'])
  const meta = result?.template.slice
  function invalidate() {
    // Never let a changed height, floor, source or crop export an earlier result.
    setResult(undefined)
    warn('')
  }
  async function slice(form: HTMLFormElement) {
    const task = new AbortController()
    const job = crypto.randomUUID()
    task.signal.addEventListener('abort', () => {
      void api('slices/' + job + '/cancel', {}).catch(() => {})
    }, {once: true})
    active.current = task
    const data = new FormData(form)
    const number = (key:string) => Number(data.get(key))
    setResult(undefined)
    setBusy(true)
    warn('')
    try {
      const template = await api<Template>(`usd/${asset}/slice?job=${job}`, {floor_m:number('floor'), bottom_m:+heights[0]/1000,
        top_m:+heights[1]/1000, grid_mm:number('cell'), geometry:data.get('geometry'),
        bounds:crop?['x','y','u','v'].map(number):null}, task.signal)
      const scene = await api<Scene>('scene/'+template.draft.source, null, task.signal)
      if (!task.signal.aborted) setResult({template, image:scene.png})
    } catch (e) {
      if (!task.signal.aborted) warn(message(e))
    } finally {
      if (active.current === task && !task.signal.aborted) {
        active.current = null
        setBusy(false)
      }
    }
  }
  return <><button type="button" onClick={()=>ref.current?.showModal()}>切片制图</button>
    <dialog ref={ref} className="sliceMap" aria-labelledby="slice-heading" onClose={cancelPending}>
      <header><h2 id="slice-heading">USD 切片制图</h2><button type="button" onClick={()=>ref.current?.close()}>{busy?'取消切片':'关闭'}</button></header>
      <div className="sliceGrid">
        <form onChange={invalidate} onSubmit={e=>{e.preventDefault(); if (!busy) void slice(e.currentTarget)}}>
          <fieldset disabled={busy}>
            <label>几何来源<select name="geometry"><option value="combined">可见几何与碰撞体</option><option value="collision">仅启用的碰撞体</option></select></label>
            <label>楼层地面高度 m<input required type="number" name="floor" defaultValue="0" step="any" min="-10000" max="10000"/></label>
            <label>栅格边长<select name="cell" defaultValue="25">{[10,25,50].map(n=><option key={n} value={n}>{n} mm</option>)}</select></label>
            <div className="slicePresets">{[ ['低矮车', '5','800'],['通用','5','1000'],['带载','5','2000'],['雷达截面','325','375'] ].map(([name,a,b]) =>
              <button key={name} type="button" aria-pressed={heights[0]===a && heights[1]===b} onClick={()=>{invalidate(); change([a,b])}}>{name}</button>)}</div>
            {['距地下界 mm','距地上界 mm'].map((label,i) => <label key={i}>{label}<input required type="number" step="any" min={i?10:2} max={i?50000:20000} value={heights[i]} onChange={e=>change(heights.map((v,j)=>i===j?e.target.value:v))}/></label>)}
            <label><input type="checkbox" checked={crop} onChange={e=>setCrop(e.target.checked)}/>限定地图平面范围（Z 向上用 X、Y，Y 向上用 X、−Z）</label>
            {crop && ['x','y','u','v'].map((k,i)=><label key={k}>{['最小 X','最小 Y','最大 X','最大 Y'][i]} m<input name={k} required type="number" step="any"/></label>)}
            <small>按默认帧整层制图。地面水平误差须小于 2 mm。下界超过 10 mm 或上界未覆盖整车时只供参考。支持最多 1600 万格。</small>
            <button className="primary" type="submit">{busy?'正在切片…':'生成二维地图'}</button>
          </fieldset>
        </form>
        <section aria-live="polite">
          {error ? <p role="alert">{error}</p> : !meta || !result ? <p>{busy?'正在合成 USD、检查地面并投影障碍…':'将当前选中的 USD 转为独立地图。切片不会修改原始 USD 或当前项目。'}</p> : <>
            <strong>{meta.name} · {meta.width} × {meta.height} 格 · {meta.config.grid_mm} mm</strong>
            <img alt="生成的二维占用栅格，深色为障碍，灰色为未知" src={'data:image/png;base64,'+result.image}/>
            <div>原点 ({meta.origin.slice(0,2).map(v=>v.toFixed(3)).join(', ')}) m · {meta.up} 向上 · 每单位 {meta.unit} m</div>
            <div>地面 {meta.config.floor_m} m · 切片 {+(meta.config.bottom_m*1000).toFixed(3)} – {+(meta.config.top_m*1000).toFixed(3)} mm</div>
            <div>{meta.config.geometry === 'collision' ? '仅启用的碰撞体' : '可见几何与碰撞体'} · {meta.objects} 个图元 · {meta.triangles} 个三角面</div>
            <div>可用 {meta.free} · 占用 {meta.occupied} · 未知 {meta.unknown}</div>
            {!!meta.bounds_used.length && <small>{meta.bounds_used.join('、')} 使用保守外接盒，可能缩窄通道。</small>}
            <small>新草稿使用差速车，起终点按静态净距采样。请先核对楼层、障碍与通道，不代表一定可达。</small>
            {meta.config.bottom_m > .01 && <strong>下界高于 10 mm，仅供检查与导出。请用覆盖车体的高度带重新制图后再试驾。</strong>}
            <div className="slicePresets"><button onClick={async()=>{try {download(await (await request(`slices/${result.template.draft.source}/map.zip`)).blob(),'map.zip')} catch(e){warn(message(e))}}}>下载地图 ZIP</button>
              <button className="primary" disabled={meta.config.bottom_m > .01} onClick={()=>{ref.current?.close();useMap(result.template)}}>用此地图新建草稿</button></div>
          </>}
        </section>
      </div>
    </dialog></>
}
