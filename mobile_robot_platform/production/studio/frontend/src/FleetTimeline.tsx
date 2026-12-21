import { useEffect, useState, useMemo } from 'react'
import { api, message, type RecordData } from './api'
import type { FocusPoint } from './Diagnosis'
import './fleetTimeline.css'

type Span = { start: number; end: number; kind: 'phase' | 'wait' | 'fault'; label: string; hits: number }
type Lane = { id: string; spans: Span[]; error?: string }
const sec = (n: number) => n.toFixed(3) + ' s'
export default function FleetTimeline({
  path,
  data,
  jump,
  time,
}: {
  path: string
  data: RecordData
  jump: (point: FocusPoint) => void
  time?: number
}) {
  const members = [...new Set(data.rows.map((r) => r.run).filter(Boolean))].join(',')
  const [lanes, show] = useState<Lane[]>([])
  const [selection, select] = useState('')
  useEffect(() => {
    const ctrl = new AbortController()
    show([])
    select('')
    async function load() {
      for (const id of members.split(',').filter(Boolean)) {
        if (ctrl.signal.aborted) return
        const row: Lane = { id, spans: [] }
        try {
          row.spans = await api<Span[]>(
            'runs/' + path + '?timeline=true&member=' + encodeURIComponent(id),
            undefined,
            ctrl.signal,
          )
        } catch (e) {
          row.error = message(e)
        }
        if (!ctrl.signal.aborted) show((old) => [...old, row])
      }
    }
    void load()
    return () => ctrl.abort()
  }, [members, path, data.status])
  const populated = lanes.filter((l) => l.spans.length)
  const start = Math.min(...populated.map((l) => l.spans[0].start))
  const end = Math.max(...populated.map((l) => l.spans.at(-1)!.end))
  const tracks = useMemo(() => {
    if (!members) return null
    const ratio = (n: number) => (100 * (n - start)) / Math.max(end - start, 1e-9) + '%'
    function locate(id: string, s: Span, i: number) {
      select(id + '/' + i)
      jump({ member: id, time: s.start })
    }
    return (
      <section className="fleetTimeline">
        <h3>多车运行时间轴</h3>
        <small>仿真时钟 · 蓝色为运行阶段，橙色为等待，红色标记故障或新增碰撞。点击区间定位最近回放帧。</small>
        {!!populated.length && (
          <div className="fleetAxis">
            {[0, 0.25, 0.5, 0.75, 1].map((n) => (
              <span key={n}>{sec(start + (end - start) * n)}</span>
            ))}
          </div>
        )}
        {lanes.map(({ id, spans, error }) => {
          const wait = spans.reduce((n, s) => n + (s.kind === 'wait' ? s.end - s.start : 0), 0)
          const hits = spans.reduce((n, s) => n + s.hits, 0)
          return (
            <div className="fleetLane" key={id}>
              <strong>{id}</strong>
              {!spans.length ? (
                <small>{error || '暂无实测帧'}</small>
              ) : (
                <div>
                  <div className="fleetTrack">
                    {spans.map((s, i) => {
                      const title = `${id} · ${s.label} · ${sec(s.start)} – ${sec(s.end)}${s.hits ? ' · 新增碰撞 ' + s.hits : ''}`
                      return (
                        <button
                          key={i}
                          title={title}
                          aria-label={title}
                          aria-pressed={selection === id + '/' + i}
                          data-kind={s.kind}
                          data-hit={s.hits > 0}
                          style={{
                            left: `min(${ratio(s.start)}, calc(100% - 3px))`,
                            width: ratio(start + s.end - s.start),
                          }}
                          onClick={() => locate(id, s, i)}
                        />
                      )
                    })}
                    <i />
                  </div>
                  <small>
                    采样跨度 {sec(spans.at(-1)!.end - spans[0].start)} · 等待 {sec(wait)} · 碰撞 {hits}
                  </small>
                  <select
                    aria-label={id + ' 阶段定位'}
                    value={selection.startsWith(id + '/') ? selection.split('/')[1] : ''}
                    onChange={(e) => {
                      const i = +e.target.value
                      locate(id, spans[i], i)
                    }}
                  >
                    <option disabled value="">
                      选择阶段或事件
                    </option>
                    {spans.map((s, i) => (
                      <option key={i} value={i}>
                        {sec(s.start)} · {s.label} · {sec(s.end - s.start)}
                        {s.hits ? ' · 新增碰撞 ' + s.hits : ''}
                      </option>
                    ))}
                  </select>
                </div>
              )}
            </div>
          )
        })}
        {lanes.length < members.split(',').length && <p>正在读取各车原始日志…</p>}
        <small>时长按相邻采样间隔计入前一状态，末帧之后不推算。</small>
      </section>
    )
  }, [lanes, selection, jump, members, start, end])
  const position =
    time != null && time >= start && time <= end
      ? (100 * (time - start)) / Math.max(end - start, 1e-9) + '%'
      : '-10px'
  return <div style={{ '--fleet-playhead': position } as React.CSSProperties}>{tracks}</div>
}
