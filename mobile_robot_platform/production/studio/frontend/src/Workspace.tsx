import { lazy, Suspense, useEffect, useState } from 'react'
import { Box, MapPin, Navigation } from 'lucide-react'
import { standardSize, api, models, message, type Draft, type Dock, type Grid, type Template } from './api'

export type Props = {
  draft: Draft
  edit: (patch: Partial<Draft>) => void
  template: Template
}

export function Numeric({
  label,
  value,
  set,
  step = 1,
  bounds,
  inputId,
}: {
  label: string
  value: number
  set: (n: number) => void
  step?: number
  bounds?: [number, number]
  inputId?: string
}) {
  const [text, change] = useState<string>()
  const [invalid, markInvalid] = useState(false)
  const Wrapper = inputId ? 'div' : 'label'
  return (
    <Wrapper>
      {!inputId && label}
      <input
        id={inputId}
        aria-label={inputId ? label : undefined}
        required={!!inputId}
        type="number"
        min={bounds?.[0]}
        max={bounds?.[1]}
        step={bounds && step < 1 ? 'any' : step}
        value={text ?? Number(value.toFixed(5))}
        onChange={(e) => {
          markInvalid(false)
          change(e.target.value)
        }}
        onKeyDown={(e) => {
          if (e.key === 'Enter') e.currentTarget.blur()
        }}
        onBlur={(event) => {
          if (bounds && !event.currentTarget.validity.valid) {
            markInvalid(true)
            change(undefined)
            return
          }
          if (text && Number.isFinite(+text)) set(+text)
          change(undefined)
        }}
      />
      {invalid && bounds && (
        <small role="alert">
          未应用，已恢复原值。请输入 {bounds.join('–')} 范围内的
          {step === 2 ? '偶数' : step === 1 ? '整数' : '数值'}。
        </small>
      )}
    </Wrapper>
  )
}

export function VehicleForm({ draft: d, edit, template: t }: Props) {
  const original = d.model === 'original'
  return (
    <>
      <h3>
        <Box /> 车辆参数
      </h3>
      <label>
        底盘方案
        <select
          value={d.model}
          onChange={(e) => {
            const model = e.target.value
            if (
              (d.structure ||
                d.vendor ||
                (d.robot_plan?.physical && Object.keys(d.robot_plan.joints ?? {}).length)) &&
              !confirm('切换底盘将重置自定义结构、规格表关联和关节映射，是否继续？')
            )
              return
            edit({
              model,
              ...(d.robot_plan?.physical ? { robot_plan: { ...d.robot_plan, joints: {} } } : {}),
              structure: null,
              vendor: null,
              motion: {},
              nav_tuning: {},
              ...(!t.synthetic
                ? model === 'original'
                  ? { size: t.draft.size, speed: t.draft.speed }
                  : original
                    ? { size: standardSize, speed: Number(t.profiles?.[model]?.forward ?? t.draft.speed) }
                    : {}
                : {}),
              controller:
                d.controller === 'rpp' &&
                !['differential', 'carter'].includes(model === 'original' ? t.original : model)
                  ? 'dwb'
                  : d.controller,
            })
          }}
        >
          {!t.synthetic && <option value="original">沿用现场标定 · {models[t.original]}</option>}
          {Object.entries(models)
            .filter(([v]) => v !== 'carter')
            .map(([v, label]) => (
              <option key={v} value={v}>
                {label}
              </option>
            ))}
        </select>
      </label>
      {original ? (
        <p>保留原始轮组、载荷和限速。切换到标准底盘会替换整车配置。</p>
      ) : (
        <>
          <div className="fields">
            {['长', '宽', '高'].map((v, i) => (
              <Numeric
                key={v}
                label={v + ' mm'}
                value={d.size[i]}
                set={(n) => edit({ size: d.size.map((x, k) => (k === i ? n : x)) })}
              />
            ))}
          </div>
          {!d.vendor && d.vehicle_source !== 'supplier' && (
            <button
              disabled={d.size.every((v, i) => v === standardSize[i])}
              onClick={() => edit({ size: standardSize })}
            >
              使用预设 840 × 510 × 612 mm
            </button>
          )}
          {d.vehicle_source === 'supplier' ? (
            <p>按厂商数据填写导航外廓。尺寸用于通行和停靠计算，不缩放模型。</p>
          ) : (
            <p>
              {d.structure?.values.loaded ? '已安装载荷' : '空载'} ·{' '}
              {d.structure ? '使用自定义结构' : '轮位随尺寸联动'}
            </p>
          )}
        </>
      )}
    </>
  )
}

const Workbench = lazy(() => import('./NavigationWorkbench'))
export function NavigationForm(props: Props & { member?: boolean }) {
  const [open, show] = useState(false)
  return (
    <>
      <NavigationChoices {...props} />
      <button type="button" className="primary" onClick={() => show(true)}>
        打开导航策略工作台
      </button>
      <p>参数覆盖 {Object.keys(props.draft.nav_tuning ?? {}).length} 项 · 含保留项</p>
      {open && (
        <Suspense fallback={<p role="status">正在打开工作台…</p>}>
          <Workbench {...props} close={() => show(false)} />
        </Suspense>
      )}
    </>
  )
}
export function NavigationChoices({ draft: d, edit, template: t, member }: Props & { member?: boolean }) {
  const model = d.model === 'original' ? t.original : d.model
  return (
    <>
      <h3>
        <Navigation /> 导航策略
      </h3>
      {!['differential', 'carter'].includes(model) && (
        <>
          <label>
            行驶策略
            <select
              value={d.nav_tuning?.travel_mode ?? 0}
              onChange={(e) =>
                edit({
                  nav_tuning: { ...d.nav_tuning, travel_mode: +e.target.value },
                })
              }
            >
              <option value={0}>直路朝前 · 转弯绕障自动调整（默认）</option>
              <option value={1}>自由全向 · 导航可横移</option>
              <option value={2}>全程禁止横移</option>
            </select>
          </label>
          <p>
            {d.nav_tuning?.travel_mode === 1
              ? '导航可侧行、斜行和倒车。'
              : d.nav_tuning?.travel_mode === 2
                ? '导航只前进或转向，精停和进出工位时也不横移，必要时可直线倒车。'
                : '直路优先车头朝前。弯道或前方有障碍时，可横移、斜行或倒车。通过后恢复朝前，末端仍可横移精停。'}
          </p>
        </>
      )}
      <div className="navAlgorithms">
        <label>
          全局规划器
          <select value={d.planner} onChange={(e) => edit({ planner: e.target.value })}>
            <option value="navfn">NavFn</option>
            <option value="smac">Smac</option>
          </select>
        </label>
        <label>
          局部控制器
          <select value={d.controller} onChange={(e) => edit({ controller: e.target.value })}>
            <option value="dwb">DWB</option>
            <option value="mppi">MPPI</option>
            {['differential', 'carter'].includes(model) && <option value="rpp">RPP</option>}
          </select>
        </label>
      </div>
      {!member && (
        <>
          <label className="toggle">
            <input
              type="checkbox"
              checked={d.low_rtf}
              onChange={(e) => edit({ low_rtf: e.target.checked })}
            />
            低实时率模式 <small>LOW RTF</small>
          </label>
          <p>适合算力共享时使用。物理反馈超时仍为 0.75 秒。</p>
        </>
      )}
    </>
  )
}

export function RoutePreview({
  draft: d,
  template: t,
  docks,
  carIndex,
  selectCar,
}: Props & {
  carIndex: number
  selectCar: (n: number) => void
  docks?: Dock[]
}) {
  const stations =
    d.mode !== 'fleet' && !(d.mode === 'single' && d.single_goal && !d.route) && !!d.stops?.length
  function visitNumbers(ids: string[], target: string) {
    return ids.flatMap((v, i) => (v === target ? [i + 1] : [])).join('/')
  }
  const [previewError, setPreviewError] = useState('')
  const [dockRows, updateDocks] = useState<{ centers: Record<string, number[]>; notes: string[] }[]>([])
  useEffect(() => {
    setPreviewError('')
    updateDocks([])
    if (d.mode !== 'fleet' || !d.fleet_plan?.jobs.length) return
    const c = new AbortController()
    const id = setTimeout(
      () =>
        api<typeof dockRows>('layout-review', d, c.signal)
          .then((v) => {
            if (!c.signal.aborted) updateDocks(v)
          })
          .catch((e) => {
            if (!c.signal.aborted) setPreviewError(message(e))
          }),
      180,
    )
    return () => {
      clearTimeout(id)
      c.abort()
    }
  }, [d])
  const [grid, setGrid] = useState<Grid>(),
    [error, warn] = useState('')
  useEffect(() => {
    const ctrl = new AbortController()
    warn('')
    setGrid(undefined)
    api<Grid>('scene/' + d.source, d.layout ?? null, ctrl.signal)
      .then(setGrid)
      .catch((e) => {
        if (!ctrl.signal.aborted) warn(message(e))
      })
    return () => ctrl.abort()
  }, [d.source, d.layout])
  if (error) return <p className="alert">{error}</p>
  if (!grid || grid.key !== d.source) return <p>读取地图…</p>
  const {
    width: w,
    height: h,
    origin: [x0, y0],
  } = grid
  const unit = w / 920,
    gap = Math.max(0.1, 10 ** Math.floor(Math.log10(w / 7)))
  return (
    <section className="card mapCard">
      <div className="bar">
        <h3>
          <MapPin />
          {t.name}
        </h3>
        <small>
          {t.synthetic ? '合成测试场景' : '自有场景'} · {(grid.resolution * 1000).toFixed(1)} mm / 格
        </small>
      </div>
      {d.mode === 'fleet' && !d.fleet_plan?.jobs.length && (
        <p>当前单车将作为车 1 保留。添加第二辆车后，地图会显示两条路线。</p>
      )}
      {previewError && <p className="alert">无法计算车队路线 · {previewError}</p>}
      <p>
        {d.mode === 'fleet' && d.fleet_plan?.jobs.length
          ? '正在编辑车 ' + (carIndex + 1) + ' · 点击路线切换车辆，位置在场景设计中调整。'
          : '路线预览 · 位置在场景设计中调整。'}
      </p>
      {d.mode === 'fleet' && dockRows.some((row) => row.notes.length > 0) && (
        <div className="routeIssues">
          <strong>停车空间需要调整</strong>
          {dockRows.map(
            (row, i) =>
              row.notes.length > 0 && (
                <button key={i} onClick={() => selectCar(i)}>
                  车 {i + 1} · {row.notes.join('，')}
                </button>
              ),
          )}
        </div>
      )}{' '}
      <div className="board">
        <svg viewBox={`0 0 ${w} ${h}`} aria-label="路线预览" style={{ cursor: 'default' }}>
          <image href={'data:image/png;base64,' + grid.png} width={w} height={h} preserveAspectRatio="none" />
          <defs>
            <pattern id="ruler" patternUnits="userSpaceOnUse" width={gap} height={gap} y={h % gap}>
              <path d={`M0 ${gap}V0H${gap}`} stroke="#86868b" opacity=".58" strokeWidth={unit} fill="none" />
            </pattern>
          </defs>
          <rect width={w} height={h} fill="url(#ruler)" />
          {d.keepouts?.map(([x, y, u, v], k) => (
            <rect
              key={k}
              x={x - x0}
              y={h - v + y0}
              width={u - x}
              height={v - y}
              fill="#d70015"
              fillOpacity=".3"
              stroke="#d70015"
              strokeWidth={unit * 2}
            >
              <title>禁行区 {k + 1}</title>
            </rect>
          ))}
          {d.mode === 'fleet' &&
            d.fleet_plan?.zones.map(({ bounds: [a, b, c, e] }, i) => (
              <rect
                key={i}
                x={a - x0}
                y={h - e + y0}
                width={Math.max(0, c - a)}
                height={Math.max(0, e - b)}
                fill="#bf4800"
                fillOpacity=".12"
                stroke="#bf4800"
                strokeWidth={unit * 2}
              />
            ))}
          {d.mode === 'fleet' &&
            d.fleet_plan?.jobs.map(([x, y, yaw, u, v, endYaw], i) => {
              const route = d.fleet_plan?.routes?.[i]
              const color = carIndex === i ? '#0058b0' : '#6e6e73'
              const group = {
                role: 'button',
                tabIndex: 0,
                onKeyDown: (event: React.KeyboardEvent) => {
                  if (event.key === 'Enter' || event.key === ' ') {
                    event.preventDefault()
                    selectCar(i)
                  }
                },
                onClick: () => selectCar(i),
                className: 'routeVehicle',
                opacity: carIndex === i ? 1 : 0.65,
                'aria-label': '车 ' + (i + 1) + ' 路线',
              }
              if (route) {
                const points = route.ids.map(
                  (id) => dockRows[i]?.centers[id] ?? d.stops?.find((s) => s.id === id)?.goal_center_map,
                )
                return (
                  <g key={i} {...group} fill={color}>
                    <circle cx={x - x0} cy={h - y + y0} r={unit * 7} />
                    <text x={x - x0} y={h - y + y0 - unit * 10} fontSize={unit * 18}>
                      车 {i + 1}
                    </text>
                    {points.map(
                      (p, k) =>
                        p &&
                        route.ids.indexOf(route.ids[k]) === k && (
                          <g key={k}>
                            <circle cx={p[0] - x0} cy={h - p[1] + y0} r={unit * 6} />
                            <text x={p[0] - x0} y={h - p[1] + y0 - unit * 10} fontSize={unit * 16}>
                              {visitNumbers(route.ids, route.ids[k])} · {route.ids[k]}
                            </text>
                          </g>
                        ),
                    )}
                    {points.every((p) => p) && (
                      <polyline
                        points={[
                          [x, y],
                          ...points,
                          ...(route.return_home ? [[x, y]] : route.cycles > 1 ? [points[0]] : []),
                        ]
                          .map((p) => p![0] - x0 + ',' + (h - p![1] + y0))
                          .join(' ')}
                        fill="none"
                        stroke={color}
                        strokeDasharray={unit * 7}
                        strokeWidth={unit * 3}
                      />
                    )}
                  </g>
                )
              }
              return (
                <g key={i} {...group} fill={color}>
                  {[
                    [x, y, yaw],
                    [u, v, endYaw],
                  ].map(([a, b, theta], k) => {
                    const [l, width] = d.fleet_plan?.profiles?.[i]?.size ?? d.size
                    return (
                      <rect
                        key={k}
                        transform={`translate(${a - x0} ${h - b + y0}) rotate(${(-theta * 180) / Math.PI})`}
                        x={-l / 2000}
                        y={-width / 2000}
                        width={Math.max(0, l / 1000)}
                        height={Math.max(0, width / 1000)}
                        fillOpacity=".1"
                        stroke={color}
                        strokeWidth={unit * 2}
                      />
                    )
                  })}
                  <line
                    x1={x - x0}
                    y1={h - y + y0}
                    x2={u - x0}
                    y2={h - v + y0}
                    stroke={color}
                    strokeWidth={unit * 3}
                    strokeDasharray={unit * 7}
                  />
                  <circle cx={x - x0} cy={h - y + y0} r={unit * 6} />
                  <circle cx={u - x0} cy={h - v + y0} r={unit * 6} />
                  <text x={(x + u) / 2 - x0} y={h - (y + v) / 2 + y0 - unit * 6} fontSize={unit * 18}>
                    车 {i + 1}
                  </text>
                </g>
              )
            })}
          {d.mode !== 'fleet' &&
            stations &&
            (!d.route || d.mode === 'matrix') &&
            docks?.map(({ target, center }) => (
              <line
                key={target.id}
                x1={d.start[0] - x0}
                y1={h - d.start[1] + y0}
                x2={center[0] - x0}
                y2={h - center[1] + y0}
                stroke="#0058b0"
                strokeWidth={unit * 2}
                strokeDasharray={unit * 7}
              />
            ))}
          {d.mode === 'single' && d.route && !!docks?.length && (
            <polyline
              points={[
                d.start,
                ...d.route.ids.map((id) => docks.find((s) => s.target.id === id)?.center),
                ...(d.route.return_home
                  ? [d.start]
                  : d.route.cycles > 1
                    ? [docks.find((s) => s.target.id === d.route?.ids[0])?.center]
                    : []),
              ]
                .filter(Boolean)
                .map((p) => p![0] - x0 + ',' + (h - p![1] + y0))
                .join(' ')}
              stroke="#0058b0"
              strokeWidth={unit * 3}
              strokeDasharray={unit * 7}
              fill="none"
            />
          )}
          {(['start', 'goal'] as const).map((role, i) => {
            if ((d.mode === 'fleet' && (d.fleet_plan?.jobs.length || i)) || (i && stations)) return null
            const [x, y, a] = d[role],
              color = i ? '#0058b0' : '#0071e3',
              px = x - x0,
              py = h - y + y0
            return (
              <g key={role} transform={`translate(${px} ${py})`}>
                <g transform={`rotate(${(-a * 180) / Math.PI})`}>
                  <rect
                    x={-d.size[0] / 2000}
                    y={-d.size[1] / 2000}
                    width={Math.max(0, d.size[0] / 1000)}
                    height={Math.max(0, d.size[1] / 1000)}
                    fill={color}
                    rx={0.04}
                    fillOpacity=".2"
                    stroke={color}
                    strokeWidth={2 * unit}
                  />
                  <path d="M-9 -9L14 0L-9 9L-4 0Z" transform={`scale(${unit})`} fill={color} />
                </g>
                <g
                  transform={`translate(${Math.min(w - px - 29 * unit, Math.max(-px + 29 * unit, 0))} ${py > 65 * unit ? -40 * unit : 40 * unit}) scale(${unit})`}
                >
                  <rect x={-27} y={-12} width={54} height={24} rx={6} fill={color} />
                  <text fill="white" fontWeight="600" textAnchor="middle" y={5} fontSize={15}>
                    {i ? '目标' : '起点'}
                  </text>
                </g>
              </g>
            )
          })}
          {d.mode !== 'fleet' &&
            docks?.map(({ center, target }) => (
              <g key={target.id}>
                <text
                  fontSize={unit * 17}
                  textAnchor="middle"
                  x={center[0] - x0}
                  y={h - center[1] + y0 - unit * 15}
                  fill="#0058b0"
                  stroke="white"
                  strokeWidth={unit * 3}
                  paintOrder="stroke"
                >
                  {d.mode === 'single' && d.route ? visitNumbers(d.route.ids, target.id) : ''} {target.id}
                </text>
                <circle
                  cx={center[0] - x0}
                  cy={h - center[1] + y0}
                  r={unit * 10}
                  fill="#0058b0"
                  stroke="white"
                  strokeWidth={unit * 2}
                >
                  <title>{target.id}</title>
                </circle>
              </g>
            ))}
        </svg>
        <div className="bar">
          <small>
            ↗ MAP　{w.toFixed(2)} × {h.toFixed(2)} m
          </small>
          <small>
            {d.mode === 'fleet' ? '巡回连线按各车包络计算，红色区域禁止通行' : '车身示意'} ·
            虚线为顺序，未规划路径
          </small>
        </div>
      </div>
    </section>
  )
}

const VehicleEditor = lazy(() => import('./VehicleEditor'))
export function Assembly(props: Props & { member: boolean }) {
  const [engineering, setEngineering] = useState(false)
  return (
    <Suspense fallback={<p>载入车辆设计器…</p>}>
      <VehicleEditor
        engineering={engineering}
        setEngineering={setEngineering}
        key={[props.draft.source, props.draft.model, props.draft.vendor?.product].join(':')}
        {...props}
      />
    </Suspense>
  )
}
