import { useEffect, useRef, useState } from 'react'
import { ChevronDown } from 'lucide-react'
import { api, message, type Draft } from './api'
import type { Props } from './Workspace'
import './randomGoal.css'

const kinds = [
  ['any', '任意安全落点'], ['open', '空旷 · 额外 300 mm 净距'], ['near', '近障碍 · 剩余净距不超过 100 mm'],
  ['behind', '起点车头后方'], ['turn', '终点航向变化至少 90°'],
]
type Draw = {
  seed: number; continuous: boolean; start: number[]; goal: number[]; attempts: number; disconnected: number; passage_checked: boolean
}

export default function RandomGoal({ draft, edit, busy, sampling, setSampling }: Pick<Props, 'edit'> & {
  draft: Draft; busy: boolean; sampling: boolean; setSampling: (value: boolean) => void
}) {
  const dialog = useRef<HTMLDialogElement>(null)
  const pending = useRef<AbortController | null>(null)
  const [seed, setSeed] = useState('')
  const [kind, select] = useState('any')
  const [pair, both] = useState(false)
  const [continuous, setContinuous] = useState(false)
  const [error, warn] = useState('')
  const [last, record] = useState<Draw>()
  function cancel() {
    pending.current?.abort()
    pending.current = null
    setSampling(false)
  }
  useEffect(() => {
    warn('')
    return cancel
  }, [draft])
  async function draw(replay: boolean) {
    if (pending.current || busy) return
    const id = replay && seed ? Number(seed) : crypto.getRandomValues(new Uint32Array(1))[0]
    const request = new AbortController()
    pending.current = request
    setSampling(true)
    warn('')
    try {
      const data = await api<Draw>(`planar/random-goal?seed=${id}&kind=${kind}&random_start=${pair}&continuous=${continuous}`, draft, request.signal)
      if (request.signal.aborted) return
      record(data)
      setSeed(String(data.seed))
      edit({ ...(pair ? { start: data.start, missing_start: false } : {}), goal: data.goal, missing_goal: false, single_goal: true })
      dialog.current?.close()
    } catch (e) {
      if (!request.signal.aborted) warn(message(e))
    } finally {
      if (pending.current === request) cancel()
    }
  }
  const disabled = busy || sampling || (!pair && draft.missing_start)
  return <>
    <div className="goalDraw">
      <button type="button" disabled={disabled} onClick={() => draw(false)} title="按当前采样条件生成新种子，仅修改草稿">
        {sampling ? '采样中…' : pair ? '随机起终点' : '随机目标'}
      </button>
      <button type="button" aria-label="随机目标设置" title="目标类型、起点和复现种子" disabled={busy || sampling}
        onClick={() => dialog.current?.showModal()}><ChevronDown size={14} /></button>
    </div>
    <dialog ref={dialog} className="goalOptions" aria-labelledby="goalHeading" onCancel={cancel}>
      <form onSubmit={event => { event.preventDefault(); draw(true) }}>
        <h3 id="goalHeading">随机目标设置</h3>
        <label>起点<select disabled={sampling} value={pair ? 'pair' : 'fixed'} onChange={e => both(e.target.value === 'pair')}>
          <option value="fixed">保留当前起点</option><option value="pair">同时生成起点和航向</option>
        </select></label>
        <label>目标类型<select disabled={sampling} value={kind} onChange={e => select(e.target.value)}>
          {kinds.map(([value, label]) => <option key={value} value={value}>{label}</option>)}
        </select></label>
        <label>落点位置<select disabled={sampling} value={continuous ? 'continuous' : 'cell'} onChange={e => setContinuous(e.target.value === 'continuous')}>
          <option value="cell">栅格中心 · 复现原有测试</option><option value="continuous">格内连续坐标 · 模拟任意点位</option>
        </select></label>
        <label>复现种子<input disabled={sampling} type="number" min="0" max="4294967295" step="1" value={seed} placeholder="留空随机生成" onChange={e => setSeed(e.target.value)} /></label>
        <p>相同地图、底盘、起点与采样条件可复现落点。按完整包络检查静态净距，过滤能确定不连通的区域。实际通行仍需预演。</p>
        {last && <p>上次种子 {last.seed} · {last.continuous ? '连续坐标' : '栅格中心'} · 采样 {last.attempts} 次 · {last.passage_checked ? `排除 ${last.disconnected} 个不连通目标` : '未判定连通性'}</p>}
        {!pair && draft.missing_start && <p>请先放置起点，或选择同时生成起点和航向。</p>}
        {error && <p role="alert">{error}</p>}
        <footer><button type="button" onClick={() => { cancel(); dialog.current?.close() }}>取消</button>
          <button type="submit" className="primary" disabled={disabled}>{sampling ? '采样中…' : '应用到草稿'}</button></footer>
      </form>
    </dialog>
    {error && !dialog.current?.open && <small role="alert">{error}</small>}
  </>
}
