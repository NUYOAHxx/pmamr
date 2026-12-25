import { ArrowDown, ArrowUp, MapPin, X } from 'lucide-react'
import type { Route, Stop } from './api'

export function countVisits(route: Route) {
  return (route.ids.length + Number(route.return_home)) * route.cycles
}

export default function RouteEditor({
  stops,
  route,
  change,
  fleet = false,
  missingGoal=false,
  goal,
  singleGoal = false,
  selectGoal,
  arrange,
}: {
  stops: Stop[]
  route?: Route | null
  change: (r: Route | null) => void
  fleet?: boolean
  missingGoal?:boolean
  goal?: number[]
  singleGoal?: boolean
  arrange: (tool: string) => void
  selectGoal?: () => void
}) {
  const ids = stops.map((s) => s.id)
  const reset = !fleet && !route && !singleGoal && !!ids.length
  function setOrder(order: string[]) {
    const cycles = route?.cycles ?? 1
    change({ ids: order, cycles, return_home: !!route?.return_home || (cycles > 1 && order.length === 1) })
  }
  const append = (id: string) => setOrder([...(route?.ids ?? []), id])
  const repeated = route?.ids.findIndex((id, i) => i > 0 && route.ids[i - 1] === id) ?? -1
  const cross = route && route.cycles > 1 && !route.return_home && route.ids[0] === route.ids.at(-1)

  const move = (i: number, step: number) => {
    if (!route) return
    const list = route.ids.slice()
    list.splice(i + step, 0, ...list.splice(i, 1))
    change({ ...route, ids: list })
  }
  return (
    <div className="routeEditor">
      <h3>{fleet ? '本车目的地' : '到站方式'}</h3>
      <p className="routeMode">
        {reset
          ? '逐站复位 · 每趟从起点重新出发，分别测试全部 ' + ids.length + ' 个工位。'
          : !route
            ? missingGoal
              ? '临时终点尚未放置，请先在场景中点击放置，或改选工位。'
              : goal && goal.length >= 2
                ? `临时终点位于 (${Number(goal[0].toFixed(6))}, ${Number(goal[1].toFixed(6))}) m` +
                  (goal.length >= 3 ? ` · 朝向 ${Number(((goal[2] * 180) / Math.PI).toFixed(5))}°` : '')
                : '当前使用场景中的临时终点。'
            : (route.ids.length === 1 ? '指定工位' : '按序巡回') + ' · 已选 ' + route.ids.length + ' 站'}
      </p>
      <div className="actions">
        {!route && !reset && (
          <button onClick={() => arrange('goal')}>
            {missingGoal ? '去场景放置终点' : '在场景中定位临时终点'}
          </button>
        )}
        {(route || reset) && (
          <button onClick={() => (selectGoal ? selectGoal() : change(null))}>改用临时终点</button>
        )}
        {ids.length > 0 && !fleet && !reset && (
          <button onClick={() => change(null)} title="每个工位从同一起点分别测试">
            逐站复位
          </button>
        )}
      </div>
      <div className="stationBank">
        <div>
          <strong>{route ? '追加下一站' : ids.length ? '选择工位' : '还没有可用工位'}</strong>
          <button onClick={() => arrange('stations')}>去场景添加工位</button>
        </div>
        {ids.length > 0 && (
          <>
            <small>
              {route?.ids.length === 24
                ? '每圈最多 24 站，可调整顺序或移除工位。'
                : route
                  ? '按访问顺序点击。灰色工位已是末站。'
                  : '点一个工位作为目的地，继续点选即可按序巡回。'}
            </small>
            <div className="stationOptions">
              {ids.map((id) => (
                <button
                  key={id}
                  className={route?.ids.includes(id) ? 'picked' : ''}
                  disabled={route?.ids.at(-1) === id || (route?.ids.length ?? 0) >= 24}
                  onClick={() => append(id)}
                >
                  {id}
                </button>
              ))}
            </div>
            {ids.length > 1 && (
              <button
                className="allStations"
                onClick={() => {
                  if (!route || confirm('用全部工位的默认顺序替换当前路线？圈数和返回起点设置将保留。'))
                    setOrder(ids)
                }}
              >
                {route ? '用全部工位替换路线' : '按列表顺序加入全部 ' + ids.length + ' 站'}
              </button>
            )}
          </>
        )}
        {!ids.length && <small>场景中尚未创建工位。先添加工位，或继续使用临时终点。</small>}
      </div>
      {repeated > 0 && (
        <p className="alert">
          第 {repeated} 站与第 {repeated + 1} 站相同，请调整顺序或移除重复站。
        </p>
      )}
      {cross && <p className="alert">首尾工位相同，请勾选每圈返回起点，或调整末站。</p>}
      {route && (
        <>
          <p className="flowNote">
            起点 → {route.ids.join(' → ')}
            {route.return_home ? ' → 起点' : ''}　× {route.cycles} 圈 · 共 {countVisits(route)} 段
          </p>
          {route.ids.map((id, i) => (
            <div className="routeRow" key={i}>
              <span className="routeIndex">{i + 1}</span>
              <div className="routeMain">
                <select
                  aria-label={'第 ' + (i + 1) + ' 站'}
                  value={id}
                  onChange={(e) =>
                    change({ ...route, ids: route.ids.map((v, k) => (i === k ? e.target.value : v)) })
                  }
                >
                  {!ids.includes(id) && <option value={id}>已失效 · {id}</option>}
                  {stops.map((s, j) => (
                    <option key={j} value={s.id}>
                      {s.id} · {s.face || s.machine_root || '自由点'}
                    </option>
                  ))}
                </select>
                <div className="routeTools">
                  <button
                    disabled={!ids.includes(id)}
                    aria-label={'在场景中查看 ' + id}
                    title={'在场景中查看 ' + id}
                    onClick={() => arrange('stop' + ids.indexOf(id))}
                  >
                    <MapPin size={15} />
                  </button>
                  {route.ids.length > 1 && (
                    <>
                      <button aria-label="上移" disabled={!i} onClick={() => move(i, -1)}>
                        <ArrowUp size={14} />
                      </button>
                      <button
                        aria-label="下移"
                        disabled={i === route.ids.length - 1}
                        onClick={() => move(i, 1)}
                      >
                        <ArrowDown size={14} />
                      </button>
                      <button
                        className="routeRemove"
                        onClick={() => setOrder(route.ids.filter((_, k) => k !== i))}
                      >
                        <X size={13} />
                        移除
                      </button>
                    </>
                  )}
                </div>
              </div>
            </div>
          ))}
          <label>
            循环圈数
            <select
              value={route.cycles}
              onChange={(e) =>
                change({
                  ...route,
                  cycles: +e.target.value,
                  return_home: route.return_home || (route.ids.length === 1 && +e.target.value > 1),
                })
              }
            >
              {Array.from({ length: 10 }, (_, i) => (
                <option key={i} value={i + 1}>
                  {i + 1} 圈
                </option>
              ))}
            </select>
          </label>
          <label className="toggle">
            <input
              type="checkbox"
              disabled={route.return_home && route.ids.length === 1 && route.cycles > 1}
              checked={route.return_home}
              onChange={(e) => change({ ...route, return_home: e.target.checked })}
            />
            {route.ids.length === 1 && route.cycles > 1
              ? '单站多圈自动返回起点'
              : '每圈返回起点（含最后一圈）'}
          </label>
          <p>
            {route.cycles > 1
              ? route.return_home
                ? '每圈回到起点。'
                : '下一圈直接前往首站，最后停在末站。'
              : ''}
            相邻目标须相距超过 0.2 m。每段独立验收。
          </p>
        </>
      )}
    </div>
  )
}
