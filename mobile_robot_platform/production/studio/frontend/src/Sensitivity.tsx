import { useEffect, useState } from 'react'
import { api, message } from './api'

const metrics = [
  ['success_rate', '成功率', '%', 100],
  ['mean_time_s', '平均耗时', 's', 1],
  ['worst_time_s', '最差耗时', 's', 1],
  ['min_clearance_m', '最近净距', 'mm', 1000],
  ['path_length_m', '路径长度', 'm', 1],
  ['max_lateral_error_m', '最大横向偏差', 'mm', 1000],
  ['speed_std_mps', '速度标准差', 'm/s', 1],
  ['max_acceleration_mps2', '速率变化峰值', 'm/s²', 1],
  ['max_jerk_mps3', '切向 jerk 峰值', 'm/s³', 1],
  ['reversals', '纵向换向', '次', 1],
  ['replans', '观测重规划', '次', 1],
] as const
type Measures = Record<string, number | null>
type Response = {
  labels?: Record<string, string>
  available: boolean
  joint?: {
    cohort: string
    axes: string[]
    rows: {
      variant: string
      settings: Record<string, number>
      successes: number
      runs: number
      frontier: boolean
      metrics: Measures
    }[]
  }[]
  notes: string[]
  groups: {
    parameter: string
    fixed?: Record<string, number>
    cohort: string
    variants: {
      variant: string
      value: number | string | boolean
      runs: number
      successes: number
      metrics: Measures
    }[]
    sensitivity: Measures
    recommendation: string
    recommended_variant: string | null
  }[]
}
function number(n: number | null, factor: number) {
  return n == null
    ? '—'
    : Number((n * factor).toPrecision(5)).toLocaleString('zh-CN', { maximumSignificantDigits: 5 })
}
export default function Sensitivity({ path, version }: { path: string; version: string }) {
  const [open, expand] = useState(false)
  const [result, show] = useState<Response>()
  const names = result?.labels ?? {}
  const [error, warn] = useState('')
  const [reload, refresh] = useState(0)
  useEffect(() => {
    if (!open) return
    const c = new AbortController()
    warn('')
    show(undefined)
    api<Response>(`runs/${path}?sensitivity=true`, undefined, c.signal)
      .then((v) => {
        if (!c.signal.aborted) show(v)
      })
      .catch((e) => {
        if (!c.signal.aborted) warn(message(e))
      })
    return () => c.abort()
  }, [open, path, version, reload])
  return (
    <details className="parameterStudy" onToggle={(e) => expand(e.currentTarget.open)}>
      <summary>参数敏感性与方案推荐</summary>
      {open && (
        <>
          <p>
            按相同任务与车辆条件分组。极差是本批最大值减最小值，不代表因果关系。成功率极差按百分点计算。缺失数据用
            — 表示。
          </p>
          {error && <p role="alert">{error}</p>}
          {!result && !error && <p role="status">正在核对试验输入和轨迹记录…</p>}
          {result && !result.groups.length && !result.joint?.length && (
            <p>暂无可比较的参数组。请在「试验与选型 → 对比选型」设置参数对比并运行。</p>
          )}
          {result?.joint?.map((group, i) => (
            <section key={i}>
              <h4>双参数组合 · {group.cohort}</h4>
              <p>
                仅比较本次有完整净距、耗时证据且全部通过的组合。标记“候选”的方案没有被其他合格方案同时在净距和时间上压过。未测组合不参与推断。
              </p>
              <div className="parameterTable" tabIndex={0} role="region" aria-label="双参数组合对照">
                <table>
                  <thead>
                    <tr>
                      <th>方案</th>
                      {group.axes.map((k) => (
                        <th key={k}>{names[k] ?? k}</th>
                      ))}
                      <th>成功 / 总数</th>
                      <th>最小净距 mm</th>
                      <th>平均耗时 s</th>
                      <th>帕累托前沿</th>
                    </tr>
                  </thead>
                  <tbody>
                    {group.rows.map((v) => (
                      <tr key={v.variant}>
                        <th>{v.variant}</th>
                        {group.axes.map((k) => (
                          <td key={k}>{v.settings[k]}</td>
                        ))}
                        <td>
                          {v.successes} / {v.runs}
                        </td>
                        <td>{number(v.metrics.min_clearance_m, 1000)}</td>
                        <td>{number(v.metrics.mean_time_s, 1)}</td>
                        <td>{v.frontier ? <strong>候选</strong> : '—'}</td>
                      </tr>
                    ))}
                  </tbody>
                </table>
              </div>
            </section>
          ))}
          {result?.groups.map((g, i) => (
            <section key={i}>
              <h4>
                {names[g.parameter] ?? g.parameter} · {g.cohort}
              </h4>
              {g.fixed && Object.keys(g.fixed).length > 0 && (
                <p>
                  固定项：
                  {Object.entries(g.fixed)
                    .map(([k, v]) => `${names[k] ?? k} = ${v}`)
                    .join(' · ')}
                </p>
              )}
              <p>
                <strong>{g.recommended_variant ? `候选 ${g.recommended_variant}` : '暂不推荐'}</strong>　
                {g.recommendation}
              </p>
              <div className="parameterTable" tabIndex={0} role="region" aria-label="参数试验指标对照">
                <table>
                  <thead>
                    <tr>
                      <th>扫描值</th>
                      {g.variants.map((v) => (
                        <th key={v.variant}>
                          {String(v.value)}
                          <small>{v.variant}</small>
                        </th>
                      ))}
                      <th>极差</th>
                    </tr>
                  </thead>
                  <tbody>
                    <tr>
                      <th>成功 / 总数</th>
                      {g.variants.map((v) => (
                        <td key={v.variant}>
                          {v.successes} / {v.runs}
                        </td>
                      ))}
                      <td>—</td>
                    </tr>
                    {metrics.map(([key, label, unit, factor]) => (
                      <tr key={key}>
                        <th>
                          {label} <small>{unit}</small>
                        </th>
                        {g.variants.map((v) => (
                          <td key={v.variant}>{number(v.metrics[key], factor)}</td>
                        ))}
                        <td>{number(g.sensitivity[key], factor)}</td>
                      </tr>
                    ))}
                  </tbody>
                </table>
              </div>
            </section>
          ))}
          {result?.notes.map((note, i) => (
            <p key={i}>{note}</p>
          ))}
          <p>
            横向偏差按导航阶段车体基座到最近已收到的全局路径折线的距离计算。观测重规划只统计同一目标的路径点序列变化，不等于规划器调用次数。
          </p>
          <button onClick={() => refresh((n) => n + 1)}>重新分析</button>
        </>
      )}
    </details>
  )
}
