import { useEffect, useRef, useState } from 'react'
import { LocateFixed, RefreshCw, Route } from 'lucide-react'
import { api, message, type Draft, type Stop } from './api'
import type { Mark } from './PlanCanvas'
import { stationImpact } from './sceneActions'
import { confirmAction } from './confirmAction'
import './siteStationSearch.css'

const poseLabel = (p: number[]) =>
  `(${p[0].toFixed(5)}, ${p[1].toFixed(5)}) m · ${(p[2] * 180 / Math.PI).toFixed(4)}°`

type Station = {
  id: string
  group: string
  label: string
  status: 'ok' | 'blocked'
  center: number[]
  margin_mm: number | null
  machine_gap_mm: number | null
  entry_mm: number | null
  exit_mm: number | null
  turn_deg: number | null
  gate_min_margin_mm: number | null
  gate_reserve_mm: number
  passage_ok: boolean | null
  turn_space_ok: boolean | null
  turn_sweep_ok: boolean | null
  reason: string
}
type Report = { clearance_mm: number; closest: boolean; robust: boolean; envelope_mm: number[]; rows: Station[] }

// The map search is independent of the station list and the temporary-goal switch.
// Adding a subset should keep the other candidates available without another scan.
function searchInputs(draft: Draft) {
  return JSON.stringify({ ...draft, stops: undefined, single_goal: undefined })
}

function candidates(rows: Station[], stops: Stop[]) {
  const available: Station[] = []
  return rows.map((row, index) => {
    const { id, center } = row
    const valid = center?.length === 3 && center.every(Number.isFinite)
    const samePlace = (p?: number[] | null) =>
      valid && !!p && Math.hypot(p[0] - center[0], p[1] - center[1]) <= 0.001
    const existing = stops.findIndex((s) => samePlace(s.goal_center_map))
    const previous = stops.find(s => s.id === id)?.goal_center_map
    const changed = previous && valid && previous.some((v, i) => Math.abs(v - center[i]) > 1e-9)
    const state = !valid ? '坐标无效'
      : row.status !== 'ok' || !row.passage_ok || !row.turn_space_ok || !row.turn_sweep_ok ? '受限'
      : changed && (existing < 0 || stops[existing].id === id) ? '同名'
      : existing >= 0 ? '已添加'
      : stops.some((s) => s.id === id) ? '同名'
      : available.some((s) => s.id === id || samePlace(s.center)) ? '重复'
      : '可用'
    if (state === '可用') available.push(row)
    return { ...row, key: 'site-' + id + '-' + index, state, existing, valid, previous }
  })
}

export function useSiteStations(draft: Draft, visible: boolean) {
  const [request, run] = useState<{ draft: Draft; closest: boolean }>()
  const [answer, show] = useState<{ result?: Report; error?: string }>()
  const [checked, check] = useState<string[]>([])
  const [active, highlight] = useState('')
  const open = visible && !!request
  const stale = open && request.draft !== draft && searchInputs(request.draft) !== searchInputs(draft)
  const search = (closest = false) => {
    show(undefined)
    check([])
    highlight('')
    run({ draft, closest })
  }
  useEffect(() => {
    if (!visible && request) run(undefined)
    if (!visible || !request || stale) return
    const ctrl = new AbortController()
    api<Report>('site-stations?closest=' + request.closest, request.draft, ctrl.signal).then(
      (result) => {
        if (!ctrl.signal.aborted) show(result.closest === request.closest && result.robust === request.closest
          ? { result } : { error: '服务版本与工位搜索不匹配，请重新启动 Studio。' })
      },
      (e) => { if (!ctrl.signal.aborted) show({ error: message(e) }) },
    )
    return () => ctrl.abort()
  }, [request, visible, stale])

  const result = open && !stale ? answer?.result : undefined
  const rows = candidates(result?.rows ?? [], draft.stops ?? [])
  const marks: Mark[] = rows.filter((r) => r.valid && r.state !== '受限' && r.existing < 0).map((r) => ({
    key: r.key,
    layer: 'stop',
    pose: r.center,
    title: r.id,
    locked: true,
    color: r.state !== '可用' ? '#626b7c'
      : checked.includes(r.key) ? '#0067db' : '#007866',
  }))
  return {
    open, search, closest: request?.closest ?? false, close: () => run(undefined), stale, error: answer?.error, result, rows, marks,
    checked, check, active: marks.find((m) => m.key === active), highlight,
  }
}

export default function SiteStationSearch({
  search, stops, add, locate, editStop, task, draft, edit,
}: {
  draft: Draft
  edit: (patch: Partial<Draft>) => void
  search: ReturnType<typeof useSiteStations>
  stops: Stop[]
  add: (stops: Stop[]) => void
  locate: () => void
  editStop: (i: number) => void
  task?: () => void
}) {
  const { rows, checked, check, result, active, highlight, stale, error } = search
  const current = useRef<HTMLDivElement>(null)
  useEffect(() => {
    current.current?.scrollIntoView({ block: 'nearest' })
  }, [active?.key])
  const groups = [...new Set(rows.map((r) => r.group))]
  const available = rows.filter((r) => r.state === '可用')
  const selected = available.filter((r) => checked.includes(r.key))
  const updates = rows.filter(r => r.state === '同名' && r.previous && checked.includes(r.key))
  async function updateSelected() {
    const ids = updates.map(r => r.id)
    if (!ids.length || new Set(ids).size !== ids.length) return
    if (!await confirmAction('更新已有工位「' + ids.join('、') + '」？',
      stationImpact(draft, ids) + '保留工位名称和任务引用，更新后重新校验。可用顶部撤销恢复。', '更新已有工位')) return
    edit({ stops: stops.map(stop => {
      const match = updates.find(r => r.id === stop.id)
      return match ? { ...stop, goal_center_map: [...match.center] } : stop
    }) })
    check([])
    highlight('')
  }
  const remaining = 24 - stops.length
  const count = new Set(rows.filter((r) => r.existing >= 0).map((r) => r.existing)).size
  const busy = !stale && !error && !result
  function append(items: Station[]) {
    if (!items.length || items.length > remaining) return
    add(items.map(({ id, center }) => ({ id, goal_center_map: [...center], gap_mm: 120, side: 'front' })))
    check([])
    highlight('')
  }
  return (
    <section className="siteSearch" aria-label="现场工位搜索结果">
      <div className="siteSearchHead">
        <strong role="status">
          {busy ? '正在按标注区域搜索…' : result
            ? `${groups.length} 台设备 · ${rows.length} 个标注区域` : stale ? '草稿已变更，请重新搜索' : '搜索失败'}
        </strong>
        {!busy && <button type="button" className="ghost" onClick={() => search.search(search.closest)}
          aria-label="重新搜索工位" title="重新搜索工位"><RefreshCw size={15} /></button>}
      </div>
      <div className="siteSearchMode" role="group" aria-label="工位搜索方式">
        {[false, true].map((near) => <button key={String(near)} type="button"
          aria-pressed={search.closest === near} onClick={() => search.search(near)}>
          {near ? '贴近机台' : '优先留出余量'}
        </button>)}
      </div>
      <small className="siteSearchScope">
        {search.closest ? '优先保留 V 型标定航向和位置，同等偏移时优先贴近车头边与侧边。入口另查前后、左右各 10 mm 和偏航 ±2° 的单项偏差。' : '优先保留转向和修正空间。'}
        检查二维静态进退和退站后转身，全向车型另查入口转身。尺寸增大时优先后退，请重新搜索并预演。受限点不显示车体，已添加工位保持原位。
      </small>
      {error && !stale && <div role="alert">{error}</div>}
      {result && !rows.length && <small>未在当前地图识别到工位。</small>}
      {result && !!rows.length && <>
        <small>包络 {result.envelope_mm.join(' × ')} mm · 静态净距 &gt; {Number(result.clearance_mm.toFixed(2))} mm
          {' · '}受限 {rows.filter((r) => r.state === '受限').length} 个</small>
        <div className="siteSearchActions">
          <button type="button" className="primary" disabled={!available.length || available.length > remaining}
            onClick={() => append(available)}>加入全部可用 ({available.length})</button>
          <button type="button" disabled={!selected.length || selected.length > remaining}
            onClick={() => append(selected)}>加入选定 ({selected.length})</button>
          {rows.some(r => r.state === '同名' && r.previous) &&
            <button type="button" disabled={!updates.length || new Set(updates.map(r => r.id)).size !== updates.length}
              onClick={updateSelected}>更新已有工位 ({updates.length})</button>}
        </div>
        {available.length > remaining && <small role="status">
          {remaining > 0 ? `还可添加 ${remaining} 个工位，请勾选后加入。` : '已达到 24 个工位上限。'}
        </small>}
        {!!count && <div className="siteSearchHead">
          <strong role="status">已添加 {count} 个自由工位</strong>
          {task && <button type="button" onClick={task}><Route size={14} />选择巡回</button>}
        </div>}
        {groups.map((group) => (
          <div className="siteSearchGroup" key={group} role="group" aria-label={'设备 ' + group}>
            <strong>设备 {group}</strong>
            {rows.filter((r) => r.group === group).map((r) => {
              const updatable = r.state === '同名' && !!r.previous
              const chosen = (updatable || r.state === '可用') && checked.includes(r.key)
              const existing = stops[r.existing]
              return (
                <div key={r.key} className="siteSearchRow" data-state={r.state}
                  ref={active?.key === r.key ? current : null} data-active={active?.key === r.key || undefined}>
                  <label>
                    <input type="checkbox" checked={chosen} disabled={!updatable && (r.state !== '可用' || (!chosen && selected.length >= remaining))}
                      onChange={() => check(chosen ? checked.filter((key) => key !== r.key) : [...checked, r.key])} />
                    <b>{r.id}</b>{r.label}
                  </label>
                  <span>{r.state}</span>
                  {existing ? (
                    <button type="button" className="ghost" onClick={() => editStop(r.existing)}
                      aria-label={'编辑工位 ' + existing.id}>编辑</button>
                  ) : (
                    <button type="button" className="ghost" disabled={!r.valid || r.state === '受限'}
                      aria-label={'在地图上定位 ' + r.id} title={'定位 ' + r.id}
                      onClick={() => { highlight(r.key); locate() }}><LocateFixed size={16} /></button>
                  )}
                  <small>
                    {existing && existing.id !== r.id && `已有 ${existing.id} · `}
                    {r.state === '同名' && (r.previous
                      ? <span className="siteDistances">原 {poseLabel(r.previous)} → 新 {poseLabel(r.center)}</span>
                      : '同名机台工位不可覆盖。')}
                    {r.state === '重复' && '与其他候选重复。'}
                    {r.valid && r.machine_gap_mm != null && r.margin_mm != null && <>
                      <span className="siteDistances">候选航向 {(r.center[2] * 180 / Math.PI).toFixed(5)}° · 距机台 {r.machine_gap_mm} mm · 可外扩 {r.margin_mm} mm</span>
                      {r.gate_reserve_mm > 0 && <span className="siteDistances">
                        已给入口多留一格（{r.gate_reserve_mm} mm），运行净距不变
                      </span>}
                      {r.gate_min_margin_mm != null && <span className="siteDistances">
                        入口偏移后最小可外扩 {r.gate_min_margin_mm} mm
                      </span>}
                    </>}
                    {r.entry_mm != null && r.exit_mm != null && r.turn_deg != null
                      ? `切入 ${r.entry_mm} mm · 退出 ${r.exit_mm} mm · 转向 ${r.turn_deg}°` : r.reason}
                  </small>
                </div>
              )
            })}
          </div>
        ))}
      </>}
    </section>
  )
}
