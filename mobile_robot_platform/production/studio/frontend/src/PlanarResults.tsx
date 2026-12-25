import { useState } from 'react'
import type { Props } from './Workspace'
import { confirmAction } from './confirmAction'

const scenes = { straight: '直线', corridor: '窄通道', corner: '转弯', detour: '绕障' }
type Row = {
  scene: keyof typeof scenes
  planner: string
  controller: string
  passed: boolean
  failures: string[]
  final_error_m?: number
  yaw_error_rad?: number
  tuning: Record<string, number>
  observation?: string
  monitor_events?: { action: number; polygon: string }[]
}
type Report = { schema: string; model: string; planned: number; rows: Row[] }
export default function PlanarResults({ draft, template, edit }: Props) {
  const [report, show] = useState<Report>()
  const [error, warn] = useState('')
  const [selected, select] = useState(0)
  const row = report?.rows[selected]
  const current = draft.model === 'original' ? template.original : draft.model
  async function load(file: File) {
    warn('')
    show(undefined)
    try {
      if (file.size > 4 * 1024 * 1024) throw Error()
      const data: Report = JSON.parse(await file.text())
      if (
        data.schema !== 'planar-v1' ||
        !['differential', 'carter', 'dual_steer', 'mecanum', 'orthogonal_omni'].includes(data.model) ||
        !Number.isSafeInteger(data.planned) ||
        !Array.isArray(data.rows) ||
        !data.rows.length ||
        data.rows.length > data.planned ||
        data.planned > 480
      )
        throw Error()
      for (const r of data.rows) {
        if (
          typeof r.scene !== 'string' ||
          !Object.hasOwn(scenes, r.scene) ||
          !['navfn', 'smac', 'lattice'].includes(r.planner) ||
          !['dwb', 'rpp', 'mppi', 'nmpc'].includes(r.controller) ||
          typeof r.passed !== 'boolean' ||
          !Array.isArray(r.failures) ||
          !r.failures.every((v) => typeof v === 'string') ||
          r.passed !== !r.failures.length ||
          r.tuning?.goal_stopped !== 1 ||
          typeof r.tuning !== 'object' ||
          Array.isArray(r.tuning)
        )
          throw Error()
        if (r.observation != null && typeof r.observation !== 'string') throw Error()
        if (
          r.monitor_events != null &&
          (!Array.isArray(r.monitor_events) ||
            !r.monitor_events.every((e) => typeof e.polygon === 'string' && Number.isInteger(e.action)))
        )
          throw Error()
        if (
          r.passed &&
          (!Number.isFinite(r.final_error_m) ||
            Number(r.final_error_m) < 0 ||
            Number(r.final_error_m) > (r.tuning.goal_xy_m ?? 0.00001) ||
            Math.abs(Number(r.yaw_error_rad)) > (Math.PI / 180) * 0.01 ||
            !Number.isFinite(r.yaw_error_rad))
        )
          throw Error()
        for (const [k, v] of Object.entries(r.tuning)) {
          const f = template.nav_fields[k]
          if (
            ![
              'goal_stopped',
              'goal_xy_m',
              'travel_mode',
              'dwb_goal_dist_scale',
              'dwb_obstacle_scale',
              'dwb_goal_forward_m',
              'dwb_path_forward_m',
              'dwb_forward_ratio',
              'hybrid_forward',
              'rpp_approach_dist_m',
              'mppi_prefer_forward_weight',
            ].includes(k) ||
            !Object.hasOwn(template.nav_fields, k) ||
            !Number.isFinite(v) ||
            v < f.bounds[0] ||
            v > f.bounds[1] ||
            (f.step >= 1 && v % f.step !== 0)
          )
            throw Error()
        }
      }
      select(0)
      show(data)
    } catch {
      warn('无法读取。请选择试验矩阵生成的 summary.json，并确认参数与当前版本兼容。')
    }
  }
  return (
    <>
      <h3>二维试验结果</h3>
      <p>导入本地 Jazzy 参考底盘试验摘要。仅查看文件记录，不启动节点，不作为实车验收。</p>
      <input
        type="file"
        aria-label="导入二维试验摘要"
        accept=".json"
        onChange={(e) => {
          const f = e.target.files?.[0]
          if (f) void load(f)
          e.target.value = ''
        }}
      />
      {error && <p role="alert">{error}</p>}
      {report && row && (
        <>
          <h3>
            {report.model} · 通过 {report.rows.filter((r) => r.passed).length} · 失败{' '}
            {report.rows.filter((r) => !r.passed).length} · 未记录 {report.planned - report.rows.length}
          </h3>
          <p>
            {scenes[row.scene]} · {row.planner} / {row.controller} · {row.passed ? '停稳后' : '失败末帧'}
            朝向误差{' '}
            {Number.isFinite(row.yaw_error_rad)
              ? ((Number(row.yaw_error_rad) * 180) / Math.PI).toFixed(2) + '°'
              : '—'}
          </p>
          {row.failures.map((v, i) => (
            <p role="alert" key={i}>
              {v}
            </p>
          ))}
          {row.observation && <p>{row.observation}</p>}
          {row.monitor_events?.some((e) => e.action === 3) && (
            <p>观测到接近保护介入，不能单独据此判断失败原因。</p>
          )}
          {Object.entries(row.tuning).map(([k, v]) => (
            <p key={k}>
              {template.nav_fields[k].label}：{draft.nav_tuning?.[k] ?? '默认'} → {v}{' '}
              {template.nav_fields[k].unit}
            </p>
          ))}
          {current === report.model &&
          draft.vehicle_source !== 'supplier' &&
          (!draft.mode || draft.mode === 'single') ? (
            <button
              disabled={!row.passed}
              onClick={async () => {
                if (
                  await confirmAction(
                    '合并到当前草稿？',
                    '将切换规划器、控制器并写入上方参数。其他覆盖与车辆设置会保留，实际生成值可能不同。',
                    '合并',
                  )
                )
                  edit({
                    planner: row.planner,
                    controller: row.controller,
                    nav_tuning: { ...draft.nav_tuning, ...row.tuning },
                  })
              }}
            >
              合并所选通过方案
            </button>
          ) : (
            <p>仅能合并到相同底盘的自研单车。</p>
          )}
          <table>
            <thead>
              <tr>
                <th>工况 · 选择查看</th>
                <th>策略</th>
                <th>位置误差</th>
                <th>结果</th>
              </tr>
            </thead>
            <tbody>
              {report.rows.map((r, i) => (
                <tr key={i} data-edited={selected === i}>
                  <td>
                    <button aria-pressed={selected === i} onClick={() => select(i)}>
                      {i + 1} · {scenes[r.scene]}
                    </button>
                  </td>
                  <td>
                    {r.planner} / {r.controller}
                  </td>
                  <td>
                    {Number.isFinite(r.final_error_m)
                      ? (Number(r.final_error_m) * 1000).toFixed(1) + ' mm'
                      : '—'}
                  </td>
                  <td>{r.passed ? '通过' : '失败'}</td>
                </tr>
              ))}
            </tbody>
          </table>
        </>
      )}
    </>
  )
}
