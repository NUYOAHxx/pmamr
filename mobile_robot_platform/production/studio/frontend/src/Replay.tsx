import FleetTimeline from './FleetTimeline'
import { Signals, type FocusPoint } from './Diagnosis'
import { report } from './report'
import { lazy, Suspense, useEffect, useState, useRef, type CSSProperties } from 'react'
import { AlertTriangle, Download, Pin, Printer } from 'lucide-react'
import { api, message, type RecordData } from './api'
const Track = lazy(() => import('./Track'))
export type Frame = {
  command?: number
  drive?: number
  speed?: number
  commandYaw?: number
  driveYaw?: number
  speedYaw?: number
  phase?: string
  visit?: number
  static?: number
  peer?: number
  spins: number[]
  time: number
  x: number
  y: number
  yaw: number
  wheels: number[]
  steer: number[]
  hit: boolean
  wait?: string
  fault: string
}
export default function Replay({
  path,
  focus: externalFocus,
  data,
  base,
  pin,
}: {
  focus?: FocusPoint
  path: string
  data: RecordData
  base?: RecordData
  pin: (v?: RecordData) => void
}) {
  const [focus, locate] = useState(externalFocus)
  useEffect(() => locate(externalFocus), [externalFocus])
  const lastFocus = useRef<FocusPoint | undefined>(undefined)
  const [member, pick] = useState(focus?.member ?? '')
  useEffect(() => {
    if (focus) pick(focus.member)
  }, [focus])
  const scroll = () =>
    requestAnimationFrame(() =>
      document
        .querySelector('.analysis .signals,.analysis .trajectoryNote')
        ?.scrollIntoView({ block: 'center' }),
    )
  const source = path + '?member=' + encodeURIComponent(member)
  const groups = new Map<string, { total: number; passed: number; failed: number; rejected: number }>()
  const issues = new Map<string, number>()
  for (const row of data.rows) {
    const key = [row.variant, row.model, row.planner, row.controller].filter(Boolean).join(' · ') || '未标注'
    const g = groups.get(key) ?? { total: 0, passed: 0, failed: 0, rejected: 0 }
    g.total++
    if (row.status === 'passed' || row.status === 'failed' || row.status === 'rejected') g[row.status]++
    groups.set(key, g)
    if (row.reason) issues.set(String(row.reason), (issues.get(String(row.reason)) || 0) + 1)
  }
  const [frames, set] = useState<Frame[]>([]),
    [index, seek] = useState(0),
    [playing, play] = useState(false),
    [note, warn] = useState('')
  useEffect(() => {
    const c = new AbortController()
    set([])
    seek(0)
    play(false)
    warn('')
    if (focus && member !== focus.member && focus !== lastFocus.current) return () => c.abort()
    const jump = focus && focus !== lastFocus.current ? focus : undefined
    if (data.status !== 'prepared' && (data.kind === 'single' || member))
      api<Frame[]>('runs/' + source + '&trajectory=true', undefined, c.signal)
        .then((v) => {
          if (!c.signal.aborted) {
            if (
              !Array.isArray(v) ||
              v.some(
                (f) =>
                  !f ||
                  ![f.x, f.y, f.yaw, f.time].every(Number.isFinite) ||
                  ![f.wheels, f.steer, f.spins].every((a) => Array.isArray(a) && a.every(Number.isFinite)),
              )
            ) {
              warn('轨迹格式不兼容，仍可查看记录与指标。')
              return
            }
            set(v)
            if (jump) {
              lastFocus.current = jump
              const target = jump.time
              if (v.length && target != null) {
                const idx = v.reduce(
                  (best, f, i) => (Math.abs(f.time - target) < Math.abs(v[best].time - target) ? i : best),
                  0,
                )
                seek(idx)
                warn('事件 ' + target.toFixed(3) + ' s · 最近保留帧 ' + v[idx].time.toFixed(3) + ' s')
              }
              scroll()
            }
            if (!v.length) warn('暂无单车轨迹')
          }
        })
        .catch((e) => {
          if (!c.signal.aborted) {
            warn(message(e))
            if (jump) {
              lastFocus.current = jump
              scroll()
            }
          }
        })
    return () => c.abort()
  }, [data, source, focus])
  useEffect(() => {
    if (!playing) return
    const id = setInterval(() => seek((i) => Math.min(i + 1, frames.length - 1)), 45)
    return () => clearInterval(id)
  }, [playing, frames])
  useEffect(() => {
    if (index >= frames.length - 1) play(false)
  }, [index, frames])
  const f = frames[index],
    xs = frames.map((p) => p.x),
    ys = frames.map((p) => -p.y)
  const x = Math.min(...xs),
    y = Math.min(...ys),
    span = Math.max(1, Math.max(...xs) - x, Math.max(...ys) - y),
    r = span / 85
  return (
    <section className="analysis">
      <div className="reportToolbar">
        <div className="reportActions">
          <button className={base ? 'reportPinned' : ''} onClick={() => pin(base ? undefined : data)}>
            <Pin />
            {base ? '取消对照组' : '固定为对照组'}
          </button>
          <button onClick={() => report(data, base, frames, member)}>
            <Download />
            下载工程报告
          </button>
          <button onClick={() => window.print()}>
            <Printer />
            打印报告 / PDF
          </button>
        </div>
      </div>
      {base && (
        <>
          <div className="reportBaseHead">
            <span>对照组</span>
            <b>{base.id}</b>
          </div>
          <div className="reportTable reportBaseTable">
            <table>
              <thead>
                <tr>
                  <th>指标</th>
                  <th>对照</th>
                  <th>当前</th>
                </tr>
              </thead>
              <tbody>
                {Object.entries(base.metrics).map(([k, v]) => (
                  <tr key={k}>
                    <td>{k}</td>
                    <td>{v}</td>
                    <td>{data.metrics[k] ?? '—'}</td>
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
        </>
      )}
      {groups.size > 1 && (
        <details open className="reportGroups">
          <summary>
            <span>方案对比</span>
            <em>{groups.size} 组方案 · {data.rows.length} 条明细</em>
          </summary>
          <div className="reportTable reportGroupsTable">
            <table>
              <thead>
                <tr>
                  <th>方案 / 车型 / 导航</th>
                  <th>总数</th>
                  <th>通过</th>
                  <th>失败</th>
                  <th>拒绝</th>
                  <th>通过率</th>
                </tr>
              </thead>
              <tbody>
                {[...groups].map(([k, g]) => {
                  const rate = Math.round((g.passed / Math.max(1, g.total)) * 100)
                  return (
                    <tr key={k}>
                      <td><b>{k}</b></td>
                      <td><span className="reportNum">{g.total}</span></td>
                      <td><span className="reportNum ok">{g.passed}</span></td>
                      <td><span className="reportNum bad">{g.failed}</span></td>
                      <td><span className="reportNum mute">{g.rejected}</span></td>
                      <td>
                        <span className="reportRate" data-zero={!rate || undefined} style={{ '--rate': rate + '%' } as CSSProperties}>
                          {rate}%
                        </span>
                      </td>
                    </tr>
                  )
                })}
              </tbody>
            </table>
          </div>
        </details>
      )}
      {!!issues.size && (
        <details open className="reportIssues">
          <summary>
            <AlertTriangle />
            <span>常见原因</span>
            <em>前五项</em>
          </summary>
          <div className="reportIssueList">
            {[...issues]
              .sort((a, b) => b[1] - a[1])
              .slice(0, 5)
              .map(([reason, n]) => (
                <div className="reportIssue" key={reason}>
                  <span className="reportIssueCount">{n} 次</span>
                  <code>{reason}</code>
                </div>
              ))}
          </div>
        </details>
      )}
      {data.status !== 'prepared' && ['batch', 'fleet'].includes(data.kind) && (
        <label>
          回放成员
          <select value={member} onChange={(e) => pick(e.target.value)}>
            <option value="">选择记录</option>
            {data.rows
              .filter(
                (r, i, rows) =>
                  r.run && r.status !== 'rejected' && rows.findIndex((row) => row.run === r.run) === i,
              )
              .map((r, i) => (
                <option key={i} value={r.run}>
                  {r.run} · {r.model} {data.kind === 'fleet' ? '全程' : r.target}
                </option>
              ))}
          </select>
        </label>
      )}
      {data.kind === 'fleet' && data.status !== 'prepared' && (
        <FleetTimeline data={data} path={path} jump={locate} time={f?.time} />
      )}
      {note && <p className="trajectoryNote">{note}</p>}
      {f && (
        <>
          <Signals
            frames={frames}
            index={index}
            move={(i) => {
              play(false)
              seek(i)
            }}
          />
          <Suspense fallback={<p>载入三维回放…</p>}>
            <Track path={source} frames={frames} frame={f} />
          </Suspense>
          <svg
            style={{ background: '#f5f5f7', width: '100%', height: 260 }}
            viewBox={[x - 5 * r, y - 5 * r, span + 10 * r, span + 10 * r].join(' ')}
          >
            <polyline
              fill="none"
              stroke="#0071e3"
              strokeWidth={r * 0.5}
              points={frames.map((p) => p.x + ',' + -p.y).join(' ')}
            />
            {frames.map((p, i) =>
              p.hit ? <circle key={i} cx={p.x} cy={-p.y} r={r * 1.5} fill="#d70015" /> : null,
            )}
            <path
              transform={
                'translate(' +
                f.x +
                ' ' +
                -f.y +
                ') rotate(' +
                (-f.yaw * 180) / Math.PI +
                ') scale(' +
                r +
                ')'
              }
              d="M3 0L-2 -2L-1 0L-2 2Z"
              fill="#0071e3"
            />
          </svg>
          <button
            onClick={() => {
              if (index === frames.length - 1) seek(0)
              play(!playing)
            }}
          >
            {playing ? '暂停' : '逐帧播放'}
          </button>
          <input
            type="range"
            min={0}
            max={frames.length - 1}
            value={index}
            onChange={(e) => {
              play(false)
              seek(+e.target.value)
            }}
          />
          <p>
            世界坐标 ({f.x.toFixed(3)}, {f.y.toFixed(3)}) m · {(f.time - frames[0].time).toFixed(2)} s ·
            红点为碰撞计数增加时的车体位置
          </p>
          <p>
            轮速 rad/s　{f.wheels.map((v) => v.toFixed(2)).join(' / ')}　舵角 rad　
            {f.steer.map((v) => v.toFixed(2)).join(' / ')} {f.fault} {f.wait && ' · ' + f.wait}
          </p>
        </>
      )}
    </section>
  )
}
