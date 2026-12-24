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
  const stops = d.stops ?? [],
    id = stops[i]?.id,
    p = d.fleet_plan
  if (!id) return false
  const used = (r?: Route | null) => r?.ids.includes(id)
  const referenced = used(d.route) || p?.routes?.some(used) || p?.standby === id
  const supply = p?.supply && (p.routes?.some(used) || p.standby === id)
  if (
    !(await confirmAction(
      `删除工位「${id}」？`,
      (referenced ? '将同步移除所有路线中的该工位。空路线改为临时终点。' : '不删除绑定的机台。') +
        (supply ? '将关闭双车补料。' : '') +
        '可撤销。',
      '删除工位',
      true,
    ))
  )
    return false
  const prune = (r?: Route | null) => {
    if (!r) return null
    const ids = r.ids.filter((k) => k !== id)
    return ids.length ? { ...r, ids } : null
  }
  const route = prune(d.route)
  edit({
    stops: stops.filter((_, j) => j !== i),
    route,
    single_goal: d.route && !route ? true : d.single_goal,
    entry_mm: stops.length === 1 ? null : d.entry_mm,
    ...(p
      ? {
          fleet_plan: {
            ...p,
            routes: p.routes?.map(prune),
            ...(supply ? { supply: false } : {}),
            standby: supply || p.standby === id ? null : p.standby,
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
