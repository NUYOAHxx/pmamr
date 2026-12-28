import { useEffect, useState } from 'react'
import { api, message, type Draft, type Layout } from './api'
import type { Props } from './Workspace'
import './stationFit.css'

type Row = {
  id: string
  status: string
  reason: string
  gap_mm: number
  locked: boolean
  suggestion?: { gap_mm: number }
}
type Report = {
  entry_mm?: number | null
  envelope_mm: number[]
  clearance_mm: number
  grid_mm: number
  rows: Row[]
  variant?: { layout: Layout; rows: Row[] }
}

export function StationGap({ gap, clearance }: { gap: number; clearance: number }) {
  const margin = Number(clearance.toFixed(2))
  return <details className="stationGap">
    <summary>间距从哪里量？</summary>
    <svg viewBox="0 0 340 106" role="img" aria-label={`车辆包络停靠侧外缘距机台面 ${gap} 毫米，示意图不按比例`}>
      <rect x="6" y="29" width="126" height="67" rx="6" fill="currentColor" opacity=".08" />
      <rect x="6" y="29" width="126" height="67" rx="6" fill="none" stroke="currentColor" />
      <rect x="245" y="29" width="88" height="67" fill="currentColor" opacity=".12" />
      <path d="M245 21V100 M132 21V96 M132 41H245 M140 36l-8 5 8 5 M237 36l8 5-8 5" stroke="currentColor" fill="none" />
      <g fontSize="14" textAnchor="middle" fill="currentColor">
        <text x="69" y="68">车辆包络</text>
        <text x="289" y="68">机台</text>
        <text x="188" y="17" fontWeight="bold">{gap} mm</text>
        <text x="188" y="77">停靠间距</text>
      </g>
    </svg>
    <small>沿停靠面垂直测量，包含突出的轮组、传感器和载荷。换车会重算停车中心，保留间距和机台位置。图示不按比例。</small>
    <small>另需满足 {margin} mm 静态净距。斜面占用格可能向外突出，能否停靠以栅格和进出站检查为准。</small>
  </details>
}

export default function StationFit({ draft, edit }: Pick<Props, 'draft' | 'edit'>) {
  const [request, run] = useState<{ source: Draft }>()
  const [answer, show] = useState<{ source: Draft; result?: Report; error?: string }>()
  useEffect(() => {
    if (request?.source !== draft) return
    const ctrl = new AbortController()
    api<Report>('station-fit', draft, ctrl.signal).then(
      (result) => { if (!ctrl.signal.aborted) show({ source: draft, result }) },
      (e) => { if (!ctrl.signal.aborted) show({ source: draft, error: message(e) }) },
    )
    return () => ctrl.abort()
  }, [request, draft])
  const current = answer?.source === draft ? answer : undefined
  const busy = request?.source === draft && !current
  const result = current?.result
  const variant = result?.variant
  const rows = result?.rows ?? []
  const changes = (variant?.rows ?? rows).filter((row) => row.suggestion)
  const gaps = new Map(changes.map((row) => [row.id, row.suggestion!.gap_mm]))
  const blocked = rows.filter((row) => row.status !== 'ok').length
  const apply = () => {
    const stops = draft.stops?.map((s) => gaps.has(s.id) ? { ...s, gap_mm: gaps.get(s.id)! } : s)
    if (variant && !confirm(`将合成厂房开口改为 ${variant.layout.opening_deg}°，机台及绑定工位会移动。起点、临时终点与禁行区保留原坐标，请重新检查。继续？`)) return
    edit(variant ? { layout: variant.layout, stops } : { stops })
  }
  return <section className="stationFit" aria-label="工位空间核对">
    <button type="button" disabled={busy} onClick={() => { show(undefined); run({ source: draft }) }}>
      {busy ? '正在检查车体包络…' : '核对全部机台工位'}
    </button>
    {current?.error && <p role="alert">{current.error}</p>}
    {answer && !current && !busy && <small role="status">草稿已变更，请重新核对。</small>}
    {result && <>
      <strong role="status">{rows.length - blocked} / {rows.length} 个工位通过几何检查</strong>
      <small>实际包络 {result.envelope_mm.map((v) => Number(v.toFixed(1))).join(' × ')} mm · 静态外扩 {Number(result.clearance_mm.toFixed(2))} mm · 栅格 {result.grid_mm} mm</small>
      <small>{result.entry_mm ? '包含切入、转向和倒车退站扫掠。' : '自动切入关闭，只检查停车位和通道。'}请继续预演验证导航和连续巡回。</small>
      {variant && <b>合成布局建议 · 开口调至 {variant.layout.opening_deg}°</b>}
      <ul>{rows.map((row) => <li key={row.id} data-blocked={row.status !== 'ok'}>
        <div><b>{row.id}</b><span>{row.gap_mm}{gaps.has(row.id) ? ` → ${gaps.get(row.id)}` : ''} mm</span></div>
        {row.status !== 'ok' && <small>{row.reason}</small>}
        {row.locked && <small>已配置接口要求，保留原间距。</small>}
      </li>)}</ul>
      {blocked > 0 && <small>在原间距 ±100 mm 内按 5 mm 搜索，优先保留布局。未找到方案仅代表已搜索的候选不可用。</small>}
      {(variant || changes.length > 0) && <button type="button" onClick={apply}>
        {variant ? '将开口和间距建议应用到草稿' : `将 ${changes.length} 个间距建议应用到草稿`}
      </button>}
    </>}
  </section>
}
