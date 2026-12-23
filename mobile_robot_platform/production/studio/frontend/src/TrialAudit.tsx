import { useEffect, useState } from 'react'
import { api, message, type RecordData } from './api'

type Audit = {
  mounted:boolean
  scan_pairs:number|''
  matched:boolean
  failure: boolean
  reason: string
  boxes: number
  missing: string[]
  unexpected: string[]
  shapes: {
    path: string
    kind: string
    approximation: string
    box: boolean
    enabled: boolean
    obstacle: boolean
    hit: boolean
    sources: Record<string, string[]>
  }[]
  probes: { root: string; size_mm: number[]; hits: string[] }[]
  checks: {
    target: string
    status: string
    source: string
    gap: number | ''
    gap_limit: number | ''
    matched: boolean
    gap_passed: boolean
    measurements: { key: string; value: number | ''; limit: number | '' }[]
  }[]
}
const fmt = (n: number | '') => (n === '' ? '无记录' : Number(n.toFixed(6)))
export default function TrialAudit({ path, data }: { path: string; data: RecordData }) {
  const [opened, open] = useState(false)
  const members =
    data.kind === 'single' ? [] : [...new Set(data.rows.map((r) => String(r.run || '')).filter(Boolean))]
  const [member, select] = useState(members[0] ?? '')
  const [audit, set] = useState<Audit>()
  const [error, warn] = useState('')
  const [query, search] = useState('')
  const [mode, filter] = useState('all')
  const [limit, more] = useState(40)
  useEffect(() => {
    if (!opened) return
    const c = new AbortController()
    set(undefined)
    warn('')
    more(40)
    api<Audit>(`runs/${path}?audit=true&member=${encodeURIComponent(member)}`, undefined, c.signal)
      .then((v) => {
        if (!c.signal.aborted) set(v)
      })
      .catch((e) => {
        if (!c.signal.aborted) warn(message(e))
      })
    return () => c.abort()
  }, [path, member, opened, data.mtime, data.status])
  const rows =
    audit?.shapes.filter(
      (s) =>
        s.path.toLowerCase().includes(query.trim().toLowerCase()) &&
        (mode === 'all' ||
          (mode === 'box' ? s.box && s.enabled : mode === 'disabled' ? !s.enabled : s.obstacle && !s.hit)),
    ) ?? []
  return (
    <details className="trialAudit" onToggle={(e) => open(e.currentTarget.open)}>
      <summary>碰撞取证与工位接口验收</summary>
      {members.length > 0 && (
        <label>
          试验 / 车辆
          <select value={member} onChange={(e) => select(e.target.value)}>
            {members.map((m) => (
              <option key={m}>{m}</option>
            ))}
          </select>
        </label>
      )}
      {error && <p role="alert">{error}</p>}
      {audit && (
        <>
          {audit.mounted && <><h4>导航观测 · 双低位扫描器</h4>
          <p>{audit.matched?`已核对订阅端，桥接校验 ${audit.scan_pairs} 对扫描。`:'未取得完整闭环验收证据。'} 订阅匹配不等于每帧均被消费。</p></>}
          <h4>工位接口 · 附加工艺要求</h4>
          {!audit.checks.length && <p>无机台接口验收记录。平台基线通过不等于已满足工艺要求。</p>}
          {audit.checks.map((c, i) => (
            <div key={i}>
              <strong>
                {c.target} ·{' '}
                {c.status === 'unconfigured'
                  ? '未标定'
                  : c.status === 'pending'
                    ? '待测量'
                    : c.status === 'passed'
                      ? '接口姿态通过'
                      : '接口姿态未通过'}
              </strong>
              {c.source && <p>依据：{c.source}</p>}
              {c.measurements
                .filter((m) => m.limit !== '')
                .map((m, j) => (
                  <div key={m.key}>
                    {['法向 mm', '切向 mm', '航向 °'][j]} · 最差 {fmt(m.value)} / 允许 {fmt(m.limit)}
                  </div>
                ))}
              <p>
                机台净距误差 {fmt(c.gap)} · 有效上限 {fmt(c.gap_limit)} mm ·{' '}
                {!c.matched ? '无机台匹配证据' : c.gap_passed ? '净距通过' : '净距未通过'}
              </p>
            </div>
          ))}
          <h4>碰撞几何 · USD 记录</h4>
          {audit.failure && <p className="alert">预检失败，以下证据可能不完整：{audit.reason}</p>}
          <p>
            查询盒只用于检测命中，不是物体形状。Cube 或 boundingCube
            需对照原模型复核，不代表一定有误。这里不是 PhysX 最终烘焙形状。
          </p>
          {audit.shapes.length ? (
            <>
              <p>
                {audit.shapes.length} 个碰撞体 · 启用盒形 {audit.boxes} · 未命中 {audit.missing.length} ·
                审计外命中 {audit.unexpected.length}
              </p>
              <label>
                按 Prim 路径查找
                <input
                  type="search"
                  value={query}
                  onChange={(e) => {
                    search(e.target.value)
                    more(40)
                  }}
                />
              </label>
              <select
                aria-label="碰撞体类型筛选"
                value={mode}
                onChange={(e) => {
                  filter(e.target.value)
                  more(40)
                }}
              >
                <option value="all">全部碰撞体</option>
                <option value="box">启用的盒形</option>
                <option value="disabled">已禁用</option>
                <option value="miss">未命中的障碍物</option>
              </select>
              <p>符合条件 {rows.length} 个</p>
              {rows.slice(0, limit).map((s) => (
                <details key={s.path}>
                  <summary>
                    {s.path} · {s.kind} {s.approximation} ·{' '}
                    {!s.enabled ? '禁用' : s.hit ? '已命中' : s.obstacle ? '未命中' : '非障碍物组'}
                  </summary>
                  {Object.entries(s.sources).map(([key, layers]) => (
                    <p key={key}>
                      {key === 'enabled' ? '碰撞开关' : '近似方式'}来源：
                      {layers.join(' → ') || '无写入层记录'}
                    </p>
                  ))}
                </details>
              ))}
              {rows.length > limit && <button onClick={() => more(limit + 40)}>查看更多</button>}
            </>
          ) : (
            <p>没有碰撞几何证据，无法判断模型是否使用盒形代理。</p>
          )}
          {!!audit.missing.length && <p>未观测到的障碍物：{audit.missing.join('、')}</p>}
          {!!audit.unexpected.length && <p>审计外命中：{audit.unexpected.join('、')}</p>}
          <details>
            <summary>区域查询探针 · {audit.probes.length}</summary>
            {audit.probes.map((p, i) => (
              <p key={i}>
                {i + 1} · {p.root || '清空区或旧记录'} · 查询盒{' '}
                {p.size_mm.length ? p.size_mm.join(' × ') + ' mm' : '尺寸未记录'} · 命中{' '}
                {p.hits.join('、') || '无'}
              </p>
            ))}
          </details>
        </>
      )}
    </details>
  )
}
