import { useMemo, useState } from 'react'
import { api, message, type NavField } from './api'
import './navigationInventory.css'

type Row = { group: string; key: string; label: string; value: unknown; source: string; unit?: string; note?: string; edit?: () => void }
export type Inventory = {
  fields: Record<string, { source: string; reason: string | null; locked?: string | null; writes: Record<string, unknown> }>
  defaults: Record<string, number>
  nodes: Record<string, Record<string, unknown>>
  rows: Row[]
  turn: { kind: 'grid' | 'lattice' | 'hybrid'; source: string; radius?: number; reach: number; auto?: number; curve_speed?: number; headings?: number; grid?: number }
}

function display(v: unknown): string {
  if (v == null) return '—'
  if (typeof v === 'number') return String(Number(v.toPrecision(10)))
  if (Array.isArray(v)) return v.length ? v.map(display).join(', ') : '无'
  return typeof v === 'object' ? JSON.stringify(v) : String(v)
}

export function TurningInfo({ turn }: { turn: Inventory['turn'] }) {
  return <div className="turningInfo">
    <strong>{turn.kind === 'grid' ? '当前规划器没有转弯半径参数' : `${turn.source} · ${turn.radius} m`}</strong>
    {turn.kind === 'grid' && <p>路径在二维栅格中搜索，转弯由局部控制器和底盘执行。需要用半径约束搜索时，可选 Smac Hybrid。</p>}
    {turn.kind === 'lattice' && <p>{Number(turn.grid) * 1000} mm 运动基元，{turn.headings} 个航向。改变半径需要重新生成基元。更换车体后仍按新包络检查碰撞。</p>}
    {turn.kind === 'hybrid' && <p>这是路径搜索半径。它不代表车辆原地转向的物理极限。自动值 {turn.auto} m，随底盘参考点到最远包络角点的距离（{turn.reach.toFixed(3)} m）按比例变化。当前半径下，按角速度上限估算的弧线速度上限为 {turn.curve_speed?.toFixed(3)} m/s。手动设值后保持固定，恢复默认可重新联动。</p>}
  </div>
}

function ParameterList({ rows }: { rows: Row[] }) {
  const [filter, setFilter] = useState('')
  const [scope, setScope] = useState('')
  // Search the complete inventory, but only lay out the rows the user needs.
  const [count, show] = useState(20)
  const query = filter.trim().toLowerCase()
  const index = useMemo(() => rows.map(r =>
    [r.key, r.label, r.source, r.note, r.group, display(r.value)].join(' ').toLowerCase()), [rows])
  const list = rows.filter((r, i) => (!scope || scope === r.group) && (!query || index[i].includes(query)))
  return <div className="navLedger">
    <div className="ledgerFilters">
      <input type="search" aria-label="检索参数清单" placeholder="名称、ROS 路径或值" value={filter} onChange={e => { setFilter(e.target.value); show(20) }} />
      <select aria-label="参数清单分组" value={scope} onChange={e => { setScope(e.target.value); show(20) }}>
        <option value="">所有分组</option>
        {[...new Set(rows.map(r => r.group))].map(g => <option key={g}>{g}</option>)}
      </select>
    </div>
    <small role="status">匹配 {list.length} / {rows.length} 项，已显示 {Math.min(list.length, count)} 项</small>
    <div className="ledgerScroll" tabIndex={0} role="region" aria-label="参数清单明细"
      onScroll={e => {
        const el = e.currentTarget
        if (count < list.length && el.scrollHeight - el.scrollTop - el.clientHeight < 320) show(count + 20)
      }}>
      <table>
        <thead><tr><th scope="col">参数与来源</th><th scope="col">值</th></tr></thead>
        <tbody>{list.slice(0, count).map(r => <tr key={r.group + '/' + r.key}>
          <th scope="row"><strong>{r.label}</strong>{r.key !== r.label && <code>{r.key}</code>}<small>{r.source}</small></th>
          <td>{display(r.value)} {r.unit}{r.note && <small>{r.note}</small>}
            {r.edit && <button type="button" onClick={r.edit} aria-label={'定位参数 ' + r.label}>去调整</button>}
          </td>
        </tr>)}</tbody>
      </table>
    </div>
    {count < list.length && <button type="button" onClick={() => show(list.length)}>显示全部 {list.length} 项</button>}
  </div>
}

export function NavigationInventory({ data, fields, values, go }: {
  data: Inventory; fields: Record<string, NavField>; values: Record<string, number>; go: (key: string) => void
}) {
  const [view, setView] = useState<'editor' | 'vehicle' | 'nodes'>('editor')
  const rows: Row[] = view === 'vehicle' ? data.rows : view === 'nodes'
    ? Object.entries(data.nodes).flatMap(([node, entries]) => Object.entries(entries).map(([key, value]) => ({
        group: node, key: node + '.' + key, label: key, value,
        source: ['bt_navigator', 'behavior_server', 'smoother_server'].includes(node) ? '生成配置 · 直连预演不启动' : '生成配置 · 只读',
      })))
    : Object.entries(data.fields).map(([key, row]) => {
        const f = fields[key]
        const writes = Object.entries(row.writes)
        const requested = values[key] ?? data.defaults[key]
        const note = row.reason ?? [row.locked, (writes.length ? writes.map(([k, v]) => `${k} = ${display(v)}`).join(' · ') : '未显式写入节点，参考值以运行读回为准')].filter(Boolean).join(' · ')
        const value = key === 'travel_mode' && !row.reason
          ? ['开启', '关闭 · 自由朝向', '禁止横移'][requested] : row.reason ? values[key] : requested
        return { group: f.group, label: f.label, key, value,
          unit: f.unit, source: row.reason ? '当前不生效' : row.locked && !row.source.includes('进场实验') ? '控制器约束 · 只读' : row.source, note,
          edit: row.reason || row.locked ? undefined : () => go(key) }
      })
  return <section aria-label="完整参数清单" className="navInventory">
    <div className="inventorySwitch">{([['editor','可调参数'], ['vehicle','车辆与计算'], ['nodes','节点配置']] as const).map(([k, name]) =>
      <button type="button" key={k} aria-pressed={view === k} onClick={() => setView(k)}>{name}</button>)}</div>
    <p>{view === 'editor' ? '列出全部注册项。当前可用项可定位到编辑位置，生成值见参数路径。' : view === 'vehicle' ? '只读。车辆和载荷取自当前车型，修改后重新计算。' : '只读。显示当前生成的全部节点参数。运行后的实际值及插件额外声明项见诊断与证据。'}</p>
    <ParameterList key={view} rows={rows} />
  </section>
}

type Audit = { observed?: Record<string, unknown>; generated_keys?: string[]; unset?: string[]; missing?: string[]; differences?: Record<string, {expected: unknown}>; errors?: Record<string, string> }
export function RuntimeInventory({ job, index }: { job: string; index: number }) {
  const [rows, setRows] = useState<Row[]>()
  const [error, setError] = useState('')
  const [loading, setLoading] = useState(false)
  async function load() {
    if (loading || rows) return
    setLoading(true)
    setError('')
    try {
      const { navigation_readback: a } = await api<{ navigation_readback?: Audit }>(`planar/trace/${job}/${index}`)
      if (!a?.observed) throw new Error('该批次没有保存节点读回明细')
      const generated = new Set(a.generated_keys)
      const keys = new Set([...Object.keys(a.observed), ...(a.unset ?? []), ...(a.missing ?? []), ...Object.keys(a.errors ?? {})])
      setRows([...keys].sort().map(key => {
        const diff = a.differences?.[key]
        const source = diff ? '不一致' : a.unset?.includes(key) ? '已声明 · 未赋值' : key in a.observed! ? (!a.generated_keys ? '历史读回' : generated.has(key) ? '与配置一致' : '节点声明 · 未显式写入') : '未读回'
        return { group: key.split('.')[0], label: key, key, value: a.observed![key], source,
          note: diff ? '期望 ' + display(diff.expected) : a.errors?.[key] }
      }))
    } catch (e) { setError(message(e)) } finally { setLoading(false) }
  }
  return <details onToggle={e => { if (e.currentTarget.open) void load() }}>
    <summary>查看全部节点读回</summary>
    {loading && <p>正在读取本段运行记录…</p>}{error && <p role="alert">{error}</p>}
    {rows && <ParameterList rows={rows} />}
  </details>
}
