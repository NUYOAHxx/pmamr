import { useEffect, useState } from 'react'
import { api, message, type Draft } from './api'
import { Numeric, type Props } from './Workspace'
import { RotateCcw, ShieldCheck } from 'lucide-react'

type Report = {
  defaults: Record<string, number>
  effective: Record<string, number>
  warnings: string[]
  errors: string[]
  scan: {
    origin: number[] | null
    sources?: Record<string, { origin: number[]; yaw_deg: number; fov_deg: number }>
    min_m: number
    max_m: number
    heights_m: number[]
    count: number
    hz: number
  }
  footprint: number[][]
  padding_m: number
  radius_m: number
  speed_mps: number
  reaction_s: number
  braking_m: number
  stopping_m: number
  minimum_mark_m: number
  minimum_window_m: number
  prediction_m: number
  stop_time_s: number
}
const fmt = (v: number) => Number(v.toFixed(3))
function Diagram({ report: r }: { report: Report }) {
  const v = r.effective
  const [x, y] = r.scan.origin ?? [0, 0]
  const sources = Object.entries(r.scan.sources ?? {})
  const scale =
    112 /
    Math.max(
      v.window_m / 2,
      r.radius_m + r.stopping_m,
      v.mark_range_m +
        Math.max(Math.hypot(x, y), ...sources.map(([, v]) => Math.hypot(...v.origin.slice(0, 2)))),
    )
  const w = v.window_m * scale
  return (
    <figure className="safetyMap">
      <svg viewBox="0 0 260 250" role="img" aria-label="局部窗口、标记半径与直线停车距离示意">
        <g transform="translate(130 125)">
          {sources.length ? (
            sources.map(([name, source]) => {
              const points = Array.from({ length: 91 }, (_, i) => {
                const angle = ((source.yaw_deg + source.fov_deg * (i / 90 - 0.5)) * Math.PI) / 180
                return `${-scale * (source.origin[1] + v.mark_range_m * Math.sin(angle))},${-scale * (source.origin[0] + v.mark_range_m * Math.cos(angle))}`
              })
              return (
                <polyline
                  key={name}
                  points={points.join(' ')}
                  fill="none"
                  stroke="#577d9f"
                  strokeDasharray="4 4"
                />
              )
            })
          ) : (
            <circle
              cx={-y * scale}
              cy={-x * scale}
              r={v.mark_range_m * scale}
              fill="none"
              stroke="#577d9f"
              strokeDasharray="4 4"
            />
          )}
          <rect x={-w / 2} y={-w / 2} width={w} height={w} stroke="#1673cc" fill="#1673cc12" />
          <path d="M-112 0H112M0 -112V112" stroke="#a5afba" strokeWidth=".6" />
          <polygon
            points={r.footprint.map(([x, y]) => `${-y * scale},${-x * scale}`).join(' ')}
            fill="#34495e"
          />
          <path d={`M0 0V${-scale * r.stopping_m}`} stroke="#bf6519" strokeWidth="3" />
          <circle cy={-scale * r.stopping_m} r="3" fill="#bf6519" />
        </g>
      </svg>
      <figcaption>
        俯视 · 车头向上。蓝框为局部窗口，虚线为标记范围（示意），橙线为估算停车行程。不是实测障碍物或安全区。
      </figcaption>
    </figure>
  )
}
export default function NavigationSafety({
  draft,
  edit,
  template,
  localOnly,
}: Props & { localOnly?: boolean }) {
  const [result, set] = useState<{ draft: Draft; report: Report }>()
  const [error, warn] = useState('')
  const [open, expand] = useState(true)
  useEffect(() => {
    if (!open) return
    const abort = new AbortController()
    const timer = setTimeout(
      () =>
        api<Report>('navigation-safety', draft, abort.signal)
          .then((report) => {
            if (!abort.signal.aborted) {
              set({ draft, report })
              warn('')
            }
          })
          .catch((e) => {
            if (!abort.signal.aborted) warn(message(e))
          }),
      150,
    )
    return () => {
      clearTimeout(timer)
      abort.abort()
    }
  }, [open, draft])
  const r = result?.report
  const overrides = draft.nav_tuning ?? {}
  const groups = (localOnly ? ['局部代价地图'] : ['雷达观测', '全局代价地图', '运动安全']).map(
    (title) =>
      [
        title,
        Object.entries(template.nav_fields)
          .filter(([, f]) => f.group === title)
          .map(([key, f]) => [key, f.label, f.unit]),
      ] as const,
  )
  const keys = groups.flatMap(([, fields]) => fields.map(([key]) => key))
  const overridden = (key: string) =>
    key in overrides && !(key === 'local_resolution_m' && !!r && overrides[key] === r.defaults[key])
  const changed = keys.filter(overridden)
  function clear(keys: string[]) {
    const next = { ...overrides }
    for (const k of keys) delete next[k]
    edit({ nav_tuning: next })
  }
  return (
    <details open className="navParams safetyEditor" onToggle={(e) => expand(e.currentTarget.open)}>
      <summary>
        <ShieldCheck />
        <span>{localOnly ? '局部代价地图' : '感知、全局代价地图与运动安全'}</span>
        <em data-on={changed.length || undefined}>{changed.length ? `已改 ${changed.length} 项` : '自动'}</em>
      </summary>
      {error && <p role="alert">{error}</p>}
      {open && result?.draft !== draft && !error && <p role="status">正在核对覆盖范围…</p>}
      {open && r && !error && (
        <div className="navEditor">
          {r.errors.map((v) => (
            <p key={v} role="alert">
              {v}
            </p>
          ))}
          {localOnly ? (
            <>
              <p>窗口下限 {r.minimum_window_m} m · 含净距半径 {fmt(r.radius_m)} m · 前视 {fmt(r.prediction_m)} m · 停车 {fmt(r.stopping_m)} m</p>
              <p>下次预演生效，实际参数见「诊断与证据」。栅格边长默认跟随静态地图，可单独覆盖；与地图一致时不列为覆盖。</p>
            </>
          ) : r.scan.sources ? (
            <p>
              安装点闭环 · 前左和后右各 270°，{r.scan.hz} Hz，扫描高度{' '}
              {r.scan.heights_m.map((h) => fmt(h * 1000)).join(' / ')}{' '}
              mm。蓝色虚线为标称范围，实际光路受遮挡限制。
            </p>
          ) : (
            <p>
              虚拟雷达 · {r.scan.hz} Hz · 每圈 {r.scan.count} 束 · {r.scan.min_m}–{r.scan.max_m} m。三层高度{' '}
              {r.scan.heights_m.map((h) => fmt(h * 1000)).join(' / ')}{' '}
              mm，取各方向最近回波。下方仅调整地图对回波的使用。
            </p>
          )}
          {groups.map(([title, fields]) => (
            <table key={title}>
              <caption>{title}</caption>
              <tbody>
                {fields.map(([key, label, unit]) => {
                  const bounds = template.nav_fields[key].bounds
                  if (!bounds) return null
                  const value = overrides[key] ?? r.defaults[key]
                  return (
                    <tr key={key} data-edited={overridden(key)}>
                      <th>
                        <label htmlFor={'safety-' + key}>{label}</label>
                        <small>{template.nav_fields[key].kind} · {overridden(key) ? '项目覆盖'
                          : key === 'local_resolution_m' ? (key in overrides ? '固定值与当前地图相同，点还原可自动跟随' : '跟随静态地图') : '沿用默认'}</small>
                        <small>
                          默认 {r.defaults[key]} · {bounds.join('–')} · {template.nav_fields[key].source}
                        </small>
                        <small>{key}</small>
                        {r.effective[key] !== value && result.draft === draft && (
                          <small>
                            限幅后 {r.effective[key]} {unit}
                          </small>
                        )}
                        <details className="navHelp">
                          <summary>调整影响与映射</summary>
                          <p>{template.nav_fields[key].effect}</p>
                          <code>{template.nav_fields[key].binding}</code>
                        </details>
                      </th>
                      <td>
                        <div className="navValue">
                          <Numeric
                            inputId={'safety-' + key}
                            label={label}
                            value={value}
                            set={(n) => edit({ nav_tuning: { ...overrides, [key]: n } })}
                            bounds={bounds}
                            step={template.nav_fields[key].step}
                          />
                          <span>{unit}</span>
                        </div>
                      </td>
                      <td>
                        <button
                          type="button"
                          className="navRowReset"
                          aria-label={'还原' + label}
                          disabled={!(key in overrides)}
                          onClick={() => clear([key])}
                        >
                          <RotateCcw />
                          <span>还原</span>
                        </button>
                      </td>
                    </tr>
                  )
                })}
              </tbody>
            </table>
          ))}
          <p>全局栅格随静态地图，局部使用滚动窗口。膨胀半径不得低于车辆或场景基线。</p>
          {!localOnly && (
            <>
              <div className="navDerived">
                <strong>直线制动估算 · 非实车标定</strong>
                <dl>
                  <dt>最大单轴速度</dt>
                  <dd>{fmt(r.speed_mps)} m/s</dd>
                  <dt>扫描与更新周期之和</dt>
                  <dd>{fmt(r.reaction_s)} s</dd>
                  <dt>理想制动距离</dt>
                  <dd>{fmt(r.braking_m)} m</dd>
                  <dt>含上述延迟的停车距离</dt>
                  <dd>{fmt(r.stopping_m)} m</dd>
                  <dt>预计总停车时间</dt>
                  <dd>{fmt(r.stop_time_s)} s</dd>
                  <dt>最小标记距离</dt>
                  <dd>{Math.ceil(r.minimum_mark_m * 1000) / 1000} m</dd>
                  <dt>窗口建议下限</dt>
                  <dd>{r.minimum_window_m} m</dd>
                  <dt>静态轮廓余量</dt>
                  <dd>{fmt(r.padding_m * 1000)} mm</dd>
                </dl>
              </div>
              <Diagram report={r} />
            </>
          )}
          {r.warnings.map((v) => (
            <p className="safetyWarning" key={v}>
              {v}
            </p>
          ))}
          {!localOnly && <p>减速度暂按车辆线加速度估算，不含坡度、打滑、通信与执行器延迟。规划膨胀不等于停车保护区。</p>}
        </div>
      )}
      <button type="button" className="navRestoreAll" disabled={!changed.length} onClick={() => clear(keys)}>
        <RotateCcw />
        <span>{localOnly ? '还原局部代价地图参数' : '只还原感知与安全配置'}</span>
      </button>
    </details>
  )
}
