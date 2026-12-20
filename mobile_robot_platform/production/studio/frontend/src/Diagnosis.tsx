import { useState } from 'react'
import { Activity, LocateFixed, TriangleAlert } from 'lucide-react'
import type { RecordData } from './api'
import type { Frame } from './Replay'
import './diagnosis.css'

export type FocusPoint = { member: string; time: number | null }
type Observation = FocusPoint & { title: string; marks: string[]; value: string }
type Issue = FocusPoint & {
  title: string
  page: string
  action: string
  source: string
  count: number
  replay: boolean
  target: string
  evidence: string[]
  marks: string[]
}
export type Diagnostic = { issues: Issue[]; observations: Observation[] }
export function Diagnosis({ data, jump }: { data: RecordData; jump: (p: FocusPoint) => void }) {
  const [index, choose] = useState(0)
  const { issues = [], observations = [] } = data.diagnosis ?? {}
  const issue = issues[index] ?? issues[0]
  const canReplay = (p: FocusPoint) =>
    data.kind === 'single' || (['fleet', 'batch'].includes(data.kind) && !!p.member)
  const locate = (p: FocusPoint) =>
    canReplay(p) && (
      <button onClick={() => jump({ member: p.member, time: p.time })}>
        <LocateFixed />
        {p.time === null ? '查看轨迹' : '定位到 ' + p.time.toFixed(3) + ' s'}
      </button>
    )
  if (!issue && !observations.length) return null
  return (
    <section className="diagnosis">
      {issue && (
        <div className="finding">
          <div className="bar">
            <h3>
              <TriangleAlert />
              异常诊断
            </h3>
            <small>
              {issue.source} · 同类 {issue.count} 条
            </small>
          </div>
          {issues.length > 1 && (
            <select aria-label="查看异常分组" value={index} onChange={(e) => choose(+e.target.value)}>
              {issues.map((v, i) => (
                <option key={i} value={i}>
                  {v.member} {v.title} · {v.count} 条
                </option>
              ))}
            </select>
          )}
          <h4>{[issue.member, issue.target, issue.title].filter(Boolean).join(' · ')}</h4>
          {issue.marks.length > 0 && (
            <div className="evidence">
              {issue.marks.map((m, i) => (
                <span key={i}>{m}</span>
              ))}
            </div>
          )}
          {issue.evidence.length ? (
            issue.evidence.map((v, i) => <p key={i}>{v}</p>)
          ) : (
            <p>记录中缺少具体错误信息，暂时无法确认原因。</p>
          )}
          <div className="advice">
            <b>建议检查 · {issue.page}</b>
            <p>{issue.action}</p>
            {issue.replay && locate(issue)}
          </div>
          {issue.count > 1 && <small>展示本组首条记录。其余记录请查看明细。</small>}
        </div>
      )}
      {!!observations.length && (
        <details open={!issue}>
          <summary>
            <Activity />
            净距与运行质量
          </summary>
          <div className="quality">
            {observations.map((v, i) => (
              <div key={i}>
                <small>
                  {v.member} {v.title}
                </small>
                <strong>{v.value}</strong>
                {v.marks.map((m, k) => (
                  <small key={k}>{m}</small>
                ))}
                {v.time !== null && locate(v)}
              </div>
            ))}
          </div>
          <small>
            净距取扫掠检查下界，无定位时可能已达到探测范围。定位使用仿真时钟，回放显示最近的保留帧。
          </small>
        </details>
      )}
    </section>
  )
}

const series = [
  ['command', '指令', '#a14a00'],
  ['drive', '驱动', '#0071e3'],
  ['speed', '实测', '#0058b0'],
] as const
export function Signals({
  frames,
  index,
  move,
}: {
  frames: Frame[]
  index: number
  move: (i: number) => void
}) {
  const [angular, turn] = useState(false)
  const f = frames[index],
    start = frames[0].time,
    span = frames.at(-1)!.time - start
  const events = frames.flatMap((v, i) => {
    const prev = frames[i - 1],
      label =
        v.fault ||
        (v.hit
          ? '碰撞计数增加'
          : v.wait !== prev?.wait
            ? v.wait || '等待结束'
            : v.phase !== prev?.phase || v.visit !== prev?.visit
              ? v.phase
              : '')
    return label ? [{ label, i, time: v.time, visit: v.visit }] : []
  })
  const traces = series
    .map(([key, label, color]) => ({
      key,
      label,
      color,
      values: frames.map((v) =>
        angular ? v[(key + 'Yaw') as 'speedYaw' | 'driveYaw' | 'commandYaw'] : v[key],
      ),
    }))
    .filter((t) => t.values.some((n) => n != null))
  const maximum = Math.max(0, ...traces.flatMap((t) => t.values.map((v) => Math.abs(v ?? 0))))
  const peak = Math.max(0.001, maximum)
  const x = (i: number) => (span > 0 ? (600 * (frames[i].time - start)) / span : 0)
  const y = (v: number) => (angular ? 60 - (v / peak) * 52 : 111 - (v / peak) * 102)
  const current = events.filter((e) => e.i <= index).at(-1)
  return (
    <div className="signals">
      <div className="bar">
        <b>
          {f.visit ? '第 ' + f.visit + ' 段 · ' : ''}
          {f.phase || '轨迹'} · 仿真 {f.time.toFixed(3)} s
        </b>
        {events.length > 0 && (
          <select aria-label="跳转运行事件" value={current?.i ?? ''} onChange={(e) => move(+e.target.value)}>
            <option value="" disabled>
              跳转运行事件
            </option>
            {events.map((e) => (
              <option key={e.i} value={e.i}>
                {e.time.toFixed(2)} s · {e.visit ? '第 ' + e.visit + ' 段 · ' : ''}
                {e.label}
              </option>
            ))}
          </select>
        )}
      </div>
      {f.wait && <p>{f.wait}</p>}
      {!!traces.length && (
        <>
          <div className="bar">
            <div className="segment">
              <button className={!angular ? 'selected' : ''} onClick={() => turn(false)}>
                线速度
              </button>
              <button className={angular ? 'selected' : ''} onClick={() => turn(true)}>
                角速度
              </button>
            </div>
            {traces.map((t) => (
              <b key={t.key} style={{ color: t.color }}>
                {t.label} {t.values[index]?.toFixed(3) ?? '—'}
              </b>
            ))}
            <small>{angular ? 'rad/s' : 'm/s'}</small>
          </div>
          <svg
            viewBox="0 0 600 120"
            role="img"
            aria-label="运动速度曲线，点击定位时间"
            onClick={(e) => {
              const svg = e.currentTarget,
                matrix = svg.getScreenCTM()
              if (matrix) {
                const at = new DOMPoint(e.clientX, e.clientY).matrixTransform(matrix.inverse()).x
                move(frames.reduce((n, _, i) => (Math.abs(x(i) - at) < Math.abs(x(n) - at) ? i : n), 0))
              }
            }}
          >
            {[8, 60, 111].map((v) => (
              <path key={v} d={'M0 ' + v + 'H600'} stroke="#e8e8ed" />
            ))}
            {traces.map((t) => (
              <path
                key={t.key}
                stroke={t.color}
                strokeWidth="2"
                strokeDasharray={t.key === 'command' ? '5 3' : undefined}
                fill="none"
                d={t.values
                  .map((v, i) => (v == null ? '' : (t.values[i - 1] == null ? 'M' : 'L') + x(i) + ' ' + y(v)))
                  .join(' ')}
              />
            ))}
            <path d={'M' + x(index) + ' 0v120'} stroke="#0a2540" strokeWidth="2" />
          </svg>
          <div className="bar">
            <small>{start.toFixed(2)} s</small>
            <small>峰值幅度 {maximum.toFixed(3)} · 点击曲线定位</small>
            <small>{(start + span).toFixed(2)} s</small>
          </div>
        </>
      )}
      {(f.static != null || f.peer != null) && (
        <small>
          累计最小净距下界　环境 {f.static ?? '—'} mm　车辆 {f.peer ?? '—'} mm
        </small>
      )}
    </div>
  )
}
