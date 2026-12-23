import { useEffect, useState } from 'react'
import { api, download, message } from './api'
import type { Props } from './Workspace'

const scenes: Record<string, string> = {
  straight: '空旷直线',
  corridor: '窄通道',
  corner: '90° 转弯',
  detour: '绕障',
  all: '全部四种工况',
}
type Line = number[][]
type Live = {
  goal: number[]
  boxes: Line
  xy: Line
  plan: Line
  footprint?: Line
  yaw: number
  speed: number
  distance: number
  monitor?: [number, string]
}
type Trace = Live & { samples: Line; precision?: { samples: Line } }
type Job = {
  state: string
  id: string
  planned: number
  scene: string
  spec: { model: string; planner: string; controller: string; tolerance_mm: number; precision: boolean }
  error?: string
  live?: Live
  rows: {
    scene: string
    navigation_passed: boolean
    final_error_m: number
    precision?: { passed?: boolean; center_error_m?: number }
    failures: string[]
  }[]
}
const names: Record<string, string> = {
  idle: '待命',
  running: '运行中',
  stopping: '停止中',
  cancelled: '已终止',
  error: '运行异常',
  finished: '已结束',
}
function MapView({ data, fine }: { data: Live; fine?: Line }) {
  const points = (p: Line) => p.map(([x, y]) => `${x},${-y}`).join(' ')
  const [x, y] = data.xy.at(-1) ?? [0, 0]
  return (
    <>
      <svg
        width="100%"
        viewBox="-1.25 -3.45 5.65 4.9"
        style={{ background: '#f3f6fb', borderRadius: 12 }}
        aria-label="灰色障碍物、虚线规划路径、蓝色行驶轨迹、橙色精停轨迹"
      >
        {data.boxes.map(([l, b, r, t], i) => (
          <rect key={i} x={l} y={-t} width={r - l} height={t - b} fill="#a4afbf" />
        ))}
        <circle cx={data.goal[0]} cy={-data.goal[1]} r=".1" fill="none" stroke="#253045" strokeWidth=".02" />
        <polyline
          points={points(data.plan)}
          fill="none"
          stroke="#7b61bd"
          strokeWidth=".04"
          strokeDasharray=".08 .04"
        />
        <polyline points={points(data.xy)} fill="none" stroke="#0671db" strokeWidth=".025" />
        {fine && <polyline points={points(fine)} fill="none" stroke="#d56802" strokeWidth=".03" />}
        <g transform={`translate(${x},${-y}) rotate(${(-data.yaw * 180) / Math.PI})`}>
          {data.footprint && (
            <polygon points={points(data.footprint)} fill="#2679e52b" stroke="#1961b8" strokeWidth=".015" />
          )}
          <path d="M.1 0 L-.08 -.07 L-.08 .07 Z" fill="#193553" />
        </g>
      </svg>
      <small>虚线：规划 · 蓝色：导航 · 橙色：精停 · 箭头：导航末帧</small>
    </>
  )
}
export default function PlanarLab({ draft: d, template }: Props) {
  const [scene, choose] = useState('straight'),
    [repeat, times] = useState(1),
    [precision, fine] = useState(true),
    [mm, limit] = useState(50)
  const [candidate, usePreset] = useState(true)
  const [job, set] = useState<Job>(),
    [history, list] = useState<Job[]>([]),
    [past, view] = useState(''),
    [error, warn] = useState(''),
    [busy, wait] = useState(false),
    [trace, plot] = useState<Trace>()
  const model = d.model === 'original' ? template.original : d.model
  const active = job?.state === 'running' || job?.state === 'stopping'
  const shown = history.find((j) => j.id === past) ?? job
  useEffect(() => {
    const c = new AbortController()
    let timer = 0
    async function poll() {
      try {
        const v = await api<Job>('planar', undefined, c.signal)
        if (!c.signal.aborted) set(v)
      } catch (e) {
        if (!c.signal.aborted) warn(message(e))
      } finally {
        if (!c.signal.aborted) timer = window.setTimeout(poll, active ? 450 : 2000)
      }
    }
    void poll()
    return () => {
      c.abort()
      clearTimeout(timer)
    }
  }, [active, busy])
  useEffect(() => {
    if (!active)
      api<Job[]>('planar/history')
        .then(list)
        .catch((e) => warn(message(e)))
  }, [active, job?.id])
  async function run(stop: boolean) {
    wait(true)
    warn('')
    view('')
    plot(undefined)
    try {
      set(
        await api<Job>(
          stop ? 'planar/stop' : 'planar',
          stop
            ? {}
            : {
                model,
                scene,
                repeat,
                precision,
                tolerance_mm: mm,
                planner: d.planner,
                controller: d.controller,
                use_candidate: candidate,
                low_rtf: !candidate && d.low_rtf,
                overrides: candidate ? {} : (d.nav_tuning ?? {}),
              },
        ),
      )
    } catch (e) {
      warn(message(e))
    } finally {
      wait(false)
    }
  }
  const live = shown?.live
  return (
    <>
      <h3>二维试验场 · {model}</h3>
      <p>
        采用标准参考底盘，不带入自定义车身、载荷或现场地图。候选模式采用试验工具参数和正常实时率；草稿模式读取当前导航覆盖与低实时率。两者单独指定位置容差并启用停速检查。不会修改项目。
      </p>
      <fieldset
        disabled={active || busy}
        style={{ display: 'flex', flexWrap: 'wrap', gap: 12, border: 0, padding: 0 }}
      >
        <label>
          参数来源
          <select
            value={candidate ? 'preset' : 'draft'}
            onChange={(e) => usePreset(e.target.value === 'preset')}
          >
            <option value="preset">矩阵候选 · 非标定</option>
            <option value="draft">当前导航草稿</option>
          </select>
        </label>
        <label>
          工况
          <select value={scene} onChange={(e) => choose(e.target.value)}>
            {Object.entries(scenes).map(([k, v]) => (
              <option key={k} value={k}>
                {v}
              </option>
            ))}
          </select>
        </label>
        <label>
          目标容差
          <select value={mm} onChange={(e) => limit(+e.target.value)}>
            {[100, 75, 50, 30, 20, 10].map((n) => (
              <option key={n} value={n}>
                {n} mm
              </option>
            ))}
          </select>
        </label>
        <label>
          重复
          <select value={repeat} onChange={(e) => times(+e.target.value)}>
            {[1, 2, 3, 5, 10].map((n) => (
              <option key={n}>{n}</option>
            ))}
          </select>
        </label>
        <label>
          <input type="checkbox" checked={precision} onChange={(e) => fine(e.target.checked)} />
          到达后独立精停 · 理想反馈
        </label>
      </fieldset>
      <button
        className="primary"
        disabled={busy || active || d.vehicle_source === 'supplier'}
        onClick={() => run(false)}
      >
        启动 {repeat * (scene === 'all' ? 4 : 1)} 次试验
      </button>
      {active && (
        <button disabled={busy} onClick={() => run(true)}>
          终止当前批次
        </button>
      )}
      {error && <p role="alert">{error}</p>}
      <label>
        批次记录
        <select
          value={past}
          onChange={(e) => {
            view(e.target.value)
            plot(undefined)
          }}
        >
          <option value="">当前批次</option>
          {history.map((h) => (
            <option key={h.id} value={h.id}>
              {h.id.slice(0, 8)} · {h.spec.model} / {h.spec.controller} · {h.rows.length}/{h.planned}
            </option>
          ))}
        </select>
      </label>
      {shown?.spec && (
        <>
          <h3>
            {names[shown.state]} · {shown.rows.length}/{shown.planned} · {scenes[shown.scene]}
          </h3>
          <p>
            {shown.spec.model} · {shown.spec.planner} / {shown.spec.controller} · {shown.spec.tolerance_mm} mm
          </p>
          {shown.error && <p role="alert">{shown.error}</p>}
          {trace ? (
            <>
              <MapView
                data={{
                  ...trace,
                  xy: trace.samples.map((r) => [r[1], r[2]]),
                  yaw: trace.samples.at(-1)?.[3] ?? 0,
                }}
                fine={trace.precision?.samples}
              />
              <button onClick={() => plot(undefined)}>关闭回放</button>
              <button onClick={() => download(new Blob([JSON.stringify(trace)]), 'trace.json')}>
                下载轨迹
              </button>
            </>
          ) : (
            live && (
              <>
                <MapView data={live} />
                <p>
                  {live.speed.toFixed(3)} m/s · 剩余 {live.distance.toFixed(3)} m · 最近保护状态{' '}
                  {live.monitor?.[1] || '—'}
                </p>
              </>
            )
          )}
          <table>
            <thead>
              <tr>
                <th>查看轨迹</th>
                <th>导航误差</th>
                <th>中心精停误差</th>
                <th>判定</th>
              </tr>
            </thead>
            <tbody>
              {shown.rows.map((r, i) => (
                <tr key={i}>
                  <td>
                    <button
                      onClick={() =>
                        api<Trace>(`planar/trace/${shown.id}/${i}`)
                          .then(plot)
                          .catch((e) => warn(message(e)))
                      }
                    >
                      {i + 1} · {scenes[r.scene]}
                    </button>
                  </td>
                  <td>{(r.final_error_m * 1000).toFixed(2)} mm</td>
                  <td>
                    {r.precision?.center_error_m != null
                      ? (r.precision.center_error_m * 1000).toFixed(3) + ' mm'
                      : '—'}
                  </td>
                  <td>{r.failures.join('；') || '通过'}</td>
                </tr>
              ))}
            </tbody>
          </table>
          <button onClick={() => download(new Blob([JSON.stringify(shown)]), 'planar-run.json')}>
            下载批次记录
          </button>
        </>
      )}
    </>
  )
}
