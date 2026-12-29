import type { Draft, Route } from './api'
import { confirmAction } from './confirmAction'

type Edit = (patch: Partial<Draft>) => void
export function removeVehicle(d: Draft, i: number, edit: Edit, select: (n: number) => void) {
  const p = d.fleet_plan
  if (!p || !p.jobs[i]) return
  const omit = <T>(a: T[]) => a.filter((_, j) => j !== i)
  const reindex = (ids: number[] = []) => ids.filter((n) => n !== i).map((n) => (n > i ? n - 1 : n))
  const last = p.jobs.length === 1
  return confirmAction(
    `删除车 ${i + 1}？`,
    `同时删除本车的起点、终点和任务，保留工位和车辆库。${p.supply ? '将关闭双车补料。' : ''}${last ? '车队将清空并返回单车方案。' : ''}`,
    '删除车辆',
    true,
  ).then((ok) => {
    if (!ok) return false
    edit({
      mode: last ? 'single' : 'fleet',
      fleet_plan: {
        ...p,
        jobs: omit(p.jobs),
        profiles: p.profiles && omit(p.profiles),
        routes: p.routes && omit(p.routes),
        supply: false,
        standby: null,
        missing_starts: reindex(p.missing_starts),
        missing_goals: reindex(p.missing_goals),
      },
    })
    select(0)
    return true
  })
}

export async function removeStop(d: Draft, i: number, edit: Edit) {
  const id = d.stops?.[i]?.id
  return id ? removeStops(d, [id], edit) : false
}

export function stationImpact(d: Draft, ids: string[]) {
  const affected = (r?: Route | null) => r?.ids.some(id => ids.includes(id))
  const labels = affected(d.route) ? ['单车路线'] : []
  d.fleet_plan?.routes?.forEach((r, i) => {
    if (affected(r)) labels.push('车 ' + (i + 1))
  })
  if (d.fleet_plan?.standby && ids.includes(d.fleet_plan.standby)) labels.push('补料待命位')
  if (!d.route && !d.single_goal && d.stops?.length) labels.push('逐站复位')
  return labels.length ? '影响' + labels.join('、') + '。' : '无路线引用。'
}

export async function removeStops(d: Draft, ids: string[], edit: Edit) {
  const stops = d.stops ?? [], p = d.fleet_plan
  if (!ids.length || ids.some(id => !stops.some(s => s.id === id))) return false
  const removed = (id: string) => ids.includes(id)
  const supply = p?.supply && (p.routes?.some(r => r?.ids.some(removed)) || (p.standby && removed(p.standby)))
  if (!await confirmAction(
    '删除工位「' + ids.join('、') + '」？',
    stationImpact(d, ids) + '同步移除路线引用，空路线改为临时终点。保留机台。' +
      (supply ? '将关闭双车补料。' : '') + '可撤销。',
    '删除工位', true,
  )) return false
  const prune = (r?: Route | null) => {
    if (!r) return null
    const ids = r.ids.filter((k) => !removed(k))
    return ids.length ? { ...r, ids } : null
  }
  const route = prune(d.route)
  edit({
    stops: stops.filter(s => !removed(s.id)),
    route,
    single_goal: d.route && !route ? true : d.single_goal,
    entry_mm: stops.length === ids.length ? null : d.entry_mm,
    ...(p
      ? {
          fleet_plan: {
            ...p,
            routes: p.routes?.map(prune),
            ...(supply ? { supply: false } : {}),
            standby: supply || (p.standby && removed(p.standby)) ? null : p.standby,
          },
        }
      : {}),
  })
  return true
}

export async function removeSingle(edit: Edit) {
  if (
    await confirmAction(
      '删除场景中的车辆？',
      '移除起点、临时终点和本车路线，保留车辆设计与工位库。可撤销。',
      '删除车辆',
      true,
    )
  )
    edit({ missing_start: true, missing_goal: true, route: null, single_goal: true })
}
