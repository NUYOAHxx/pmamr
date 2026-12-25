import { confirmAction } from './confirmAction'
import { useState, useRef, useEffect } from 'react'
import { api, download, message, models, type Draft, type Check } from './api'
import type { Props } from './Workspace'
type MatrixPlan = NonNullable<Draft['matrix_plan']> & {
  sensor_layouts?: Record<string, boolean> | null
}
type SensorCoverage = {
  roof_blocked_deg: number
  directions: Record<string, number>
}
const sensorKeys = [
  'low_front',
  'low_rear',
  'roof_lidar',
  'front_camera',
  'record_rgb',
  'rear_camera',
  'side_cameras',
  'record_depth',
  'scan_record',
]

function coverageText(data: SensorCoverage | undefined, hasRoof: boolean) {
  const roof = data?.roof_blocked_deg
  const directions = data?.directions
  if (
    typeof roof !== 'number' ||
    !Number.isFinite(roof) ||
    roof < 0 ||
    roof > 360 ||
    !directions ||
    typeof directions !== 'object' ||
    Array.isArray(directions)
  )
    return '几何覆盖数据不可用'
  const entries = Object.entries(directions)
  if (
    !entries.length ||
    entries.some(([name, pct]) => !name.trim() || !Number.isFinite(pct) || pct < 0 || pct > 100)
  )
    return '几何覆盖数据不可用'
  const roofText = hasRoof ? `水平雷达遮挡 ${roof}°` : '未安装上层雷达'
  return roofText + ' · ' + entries.map(([name, pct]) => `${name} ${pct}%`).join(' / ')
}

type Row = {
  sensorLabel?: string
  geometry?: string
  draft: Draft
  result: string
  ok: boolean
  speed?: number
  safety?: string
}
export default function Matrix({
  draft: d,
  edit,
  template,
  runPrepared,
}: Props & { runPrepared: (id: string) => void }) {
  const [created, remember] = useState('')
  const [rows, set] = useState<Row[]>([]),
    [busy, wait] = useState(false)
  const saved: MatrixPlan = d.matrix_plan ?? {
    all: false,
    nav: true,
    axes: [
      [0, 0, 25],
      [0, 0, 25],
      [0, 0, 25],
    ],
  }
  const closedLoop = !!d.structure?.values.mounted_navigation
  const supported = !closedLoop && d.vehicle_source !== 'supplier' && !d.vendor && d.model !== 'original'
  const sensors = saved.sensor_layouts != null
  const current = Object.fromEntries(sensorKeys.map((key) => [key, d.structure?.values[key] === true]))
  const plan: MatrixPlan = sensors ? { ...saved, sensor_layouts: current } : saved
  function compareSensors(enabled: boolean) {
    const next: MatrixPlan = enabled
      ? {
          all: false,
          nav: false,
          loads: plan.loads,
          axes: [
            [0, 0, 1],
            [0, 0, 1],
            [0, 0, 1],
          ],
          sensor_layouts: current,
        }
      : { ...plan, sensor_layouts: null }
    edit({ matrix_plan: next })
  }
  const fields = Object.fromEntries(
    Object.entries(template.nav_fields)
      .filter(([, f]) => f.sweep && (!f.owner || f.owner === d.controller || f.owner === d.planner))
      .map(([key, f]) => [key, `${f.label} ${f.unit}`.trim()]),
  )
  const [parameter, setParameter] = useState('')
  const [entries, changeEntries] = useState('')
  const requested = parameter || plan.sweep?.key || ''
  const key = requested in fields ? requested : Object.keys(fields)[0]
  const sweep = plan.sweep
  const secondary = plan.secondary
  const [second, chooseSecond] = useState('')
  const [secondInput, changeSecond] = useState('')
  const secondValues = secondInput
    .trim()
    .split(/[，,、\s]+/)
    .map(Number)
  function withinRange(name: string, n: number) {
    const field = template.nav_fields[name]
    return field && n >= field.bounds[0] && n <= field.bounds[1] && (field.step < 1 || n % field.step === 0)
  }
  const secondValid =
    !second ||
    (second in fields &&
      second !== key &&
      secondValues.length >= 2 &&
      secondValues.length <= 16 &&
      secondValues.every((n) => withinRange(second, n)) &&
      new Set(secondValues).size === secondValues.length)
  const [editingSweep, configure] = useState(false)
  const limits = template.nav_fields[key]?.bounds
  const values = entries
    .trim()
    .split(/[，,、\s]+/)
    .map(Number)
  const valid =
    secondValid &&
    values.length >= 2 &&
    values.length <= 16 &&
    values.every((n) => withinRange(key, n)) &&
    new Set(values).size === values.length
  const physical = d.vehicle_source === 'supplier' && d.robot_plan?.physical
  const { nav, axes } = plan
  const all = !physical && plan.all
  const matrixModels = all
    ? ['differential', 'mecanum', 'orthogonal_omni', 'dual_steer']
    : [d.model === 'original' ? template.original : d.model]
  const catalogOptions = matrixModels.flatMap((m) => template.strategy_catalog?.[m] ?? [])
  const plannerOptions = catalogOptions.length
    ? [...new Set(catalogOptions.map((s) => s.planner))]
    : ['navfn', 'smac']
  const controllerOptions = catalogOptions.length
    ? [...new Set(catalogOptions.map((s) => s.controller).filter((c) => c !== 'graceful'))]
    : ['dwb', 'mppi', 'rpp']
  const multi = (all: boolean) => edit({ matrix_plan: { ...plan, all } })
  const combine = (nav: boolean) => edit({ matrix_plan: { ...plan, nav } })
  const delta = (axes: number[][]) => edit({ matrix_plan: { ...plan, axes } })
  const [selected, choose] = useState<number[]>([]),
    [note, report] = useState(''),
    [working, submit] = useState(false)
  const generation = useRef(0)
  type Coverage = {
    variant: string
    passed: number
    total: number
    failures: { target: string; reason: string }[]
  }
  const [coverage, cover] = useState<Record<number, Coverage>>({})
  function chips(key: 'models' | 'planners' | 'controllers', options: string[]) {
    const active = plan[key] ?? options
    return (
      <div className="choiceChips">
        {options.map((val) => (
          <button
            key={val}
            aria-pressed={active.includes(val)}
            disabled={active.length === 1 && active.includes(val)}
            onClick={() =>
              edit({
                matrix_plan: {
                  ...plan,
                  [key]: active.includes(val) ? active.filter((x) => x !== val) : [...active, val],
                },
              })
            }
          >
            {models[val] ?? val.toUpperCase()}
          </button>
        ))}
      </div>
    )
  }
  async function prepare(screen: boolean, input = rows) {
    const version = generation.current
    const candidates = screen ? input.filter((r) => r.ok) : selected.map((i) => rows[i])
    submit(true)
    remember('')
    report('')
    try {
      const v = await api<{
        id: string
        total: number
        eligible: string[]
        coverage: Coverage[]
        rejected: { variant: string; target: string; reason: string }[]
      }>('matrix', { screen, drafts: candidates.map((r) => r.draft) })
      if (version !== generation.current) return
      if (!screen && v.eligible.length) {
        remember(v.id)
        const current: Record<number, Coverage> = {}
        candidates.forEach((r, i) => {
          current[input.indexOf(r)] = v.coverage[i]
        })
        cover(current)
      }
      if (screen) {
        const mapped: Record<number, Coverage> = {}
        candidates.forEach((r, i) => {
          mapped[input.indexOf(r)] = v.coverage[i]
        })
        cover(mapped)
        choose(
          Object.keys(mapped)
            .map(Number)
            .filter((i) => mapped[i].passed === mapped[i].total),
        )
      }
      report(
        (screen ? '预筛' : '批次') +
          ' ' +
          v.id +
          ' · ' +
          v.eligible.length +
          '/' +
          v.total +
          ' 项可用。' +
          (screen
            ? '仅自动勾选全部目标均通过的方案。'
            : v.eligible.length
              ? '请到仿真运行选择该批次。'
              : '没有可执行的目标，请调整方案。') +
          v.rejected
            .slice(0, 5)
            .map((r) => r.variant + ' / ' + r.target + ' ' + r.reason)
            .join('；'),
      )
    } catch (e) {
      if (version === generation.current) report(message(e))
    } finally {
      submit(false)
    }
  }
  const both = !physical && !!plan.loads && d.model !== 'original'
  type Variant = Pick<Draft, 'model' | 'planner' | 'controller' | 'size'> & {
    sensor_label?: string
    sensor_values?: Record<string, boolean>
    loaded: boolean | null
    nav_tuning?: Draft['nav_tuning']
  }
  const [grid, setGrid] = useState<{
    rows: Variant[]
    count_exceeded: boolean
  }>()
  const count = grid?.count_exceeded ? 97 : (grid?.rows.length ?? 0)
  useEffect(() => {
    const c = new AbortController()
    setGrid(undefined)
    if (sensors && !supported) return
    const timer = setTimeout(
      () =>
        api<{ rows: Variant[]; count_exceeded: boolean }>(
          'comparison-grid',
          { ...d, matrix_plan: plan },
          c.signal,
        )
          .then((data) => {
            if (!c.signal.aborted) setGrid(data)
          })
          .catch((e) => {
            if (!c.signal.aborted) report(message(e))
          }),
      150,
    )
    return () => {
      clearTimeout(timer)
      c.abort()
    }
  }, [d])
  const task = useRef<AbortController | null>(null)
  useEffect(() => {
    set([])
    cover({})
    choose([])
    remember('')
    report('')
    wait(false)
    return () => {
      generation.current++
      task.current?.abort()
    }
  }, [d])
  async function scan(auto = false) {
    const tested: Row[] = []
    const c = new AbortController()
    task.current = c
    wait(true)
    set([])
    cover({})
    choose([])
    remember('')
    report('')
    try {
      for (const {
        model,
        planner,
        controller,
        size,
        loaded,
        nav_tuning,
        sensor_label,
        sensor_values,
      } of grid?.rows ?? []) {
        if (c.signal.aborted) return
        const draft: Draft = {
          ...d,
          nav_tuning: nav_tuning ?? d.nav_tuning,
          model,
          planner,
          controller,
          size,
          ...(model !== d.model ? { vendor: null, structure: null, motion: {} } : {}),
        }
        if (loaded !== null) {
          const values = Object.fromEntries(
            Object.entries(d.structure?.values ?? {}).filter(
              ([k]) => model === d.model || k.startsWith('load_'),
            ),
          )
          draft.structure = { model, values: { ...values, loaded } }
          if (draft.design_physics && !loaded) draft.design_physics = { ...draft.design_physics, cargo_kg: 0 }
        }
        if (sensor_values) {
          draft.matrix_plan = plan
          draft.structure = {
            model,
            values: { ...draft.structure?.values, ...sensor_values },
          }
        }
        let geometry: string | undefined
        let safety: string | undefined
        let speed: number | undefined
        let result = '',
          ok = false
        try {
          const info = await api<Check & { sensor_coverage?: SensorCoverage }>('check', draft, c.signal)
          if (sensor_label) geometry = coverageText(info.sensor_coverage, !!sensor_values?.roof_lidar)
          speed = info.controller_speed
          safety = JSON.stringify(info.safety_limits)
          result =
            `前进设定 ${speed} m/s · 包络 ` +
            [info.envelope_length_mm, info.envelope_width_mm, info.envelope_height_mm]
              .map((v) => Number(v.toFixed(1)))
              .join(' × ') +
            ` mm · 停车估算 ${info.estimated_stop_m.toFixed(2)} m`
          ok = true
        } catch (e) {
          result = message(e)
        }
        if (!c.signal.aborted) {
          tested.push({
            draft,
            result,
            ok,
            speed,
            safety,
            sensorLabel: sensor_label,
            geometry,
          })
          set([...tested])
        }
      }
      if (auto && !c.signal.aborted && tested.some((r) => r.ok)) await prepare(true, tested)
    } finally {
      if (task.current === c) wait(false)
    }
  }
  return (
    <section className="card padded matrixFlow">
      {d.vehicle_source === 'supplier' && !d.robot_plan?.physical && (
        <p className="flowNote">
          各方案沿用 {d.robot_plan?.name}{' '}
          的外观。尺寸和底盘变化用于等效对比，不能改变厂商模型。外观超出设定车体时无法挂载。
        </p>
      )}
      <h3><span className="trialStepNo">2</span>选择比较项</h3>
      <p>未勾选的项目沿用当前车辆设置。首次尝试可只比较导航策略。</p>
      <fieldset disabled={busy || working}>
        {!sweep && !editingSweep && (
          <>
            <label>
              <input
                type="checkbox"
                checked={sensors}
                disabled={!supported && !sensors}
                onChange={(e) => compareSensors(e.target.checked)}
              />
              传感器布局对比 · 几何覆盖研究
            </label>
            {!supported ? (
              <p>布局对照仅支持自研底盘的三层虚拟基准模式。闭环不能与无扫描器方案混用。</p>
            ) : (
              sensors && (
                <p className="flowNote">
                  固定底盘、尺寸、目标和导航参数，比较无建模传感器、前后低位双扫描器和当前草稿，重复布局自动合并。导航仍使用虚拟扫描环，原生传感器不参与导航。地图预筛只检查通行条件。
                </p>
              )
            )}
          </>
        )}
        <div className="sweepSetup" style={sensors ? { display: 'none' } : undefined}>
          <strong>
            {sweep
              ? `${secondary ? '双参数' : '单参数'}对比 · ${fields[sweep.key] ?? sweep.key}`
              : '参数对比'}
          </strong>
          {sweep && (
            <p>
              {sweep.values.join(' / ')}{' '}
              {secondary && (
                <>
                  × {fields[secondary.key]}：{secondary.values.join(' / ')}
                </>
              )}{' '}
              · {d.planner} / {d.controller}
            </p>
          )}
          <p>
            固定当前车型、尺寸、载荷、路线与算法，扫描一项参数，或选择第二项生成所有配对。试验值由你指定，不会改写车辆默认值。
          </p>
          {!editingSweep ? (
            <>
              <button
                onClick={() => {
                  setParameter(sweep && fields[sweep.key] ? sweep.key : Object.keys(fields)[0])
                  changeEntries(sweep?.values.join(', ') ?? '')
                  chooseSecond(secondary?.key ?? '')
                  changeSecond(secondary?.values.join(', ') ?? '')
                  configure(true)
                }}
              >
                {sweep ? '修改扫描值' : '设置参数对比'}
              </button>
              {sweep && (
                <button
                  onClick={() =>
                    edit({
                      matrix_plan: { ...plan, sweep: null, secondary: null },
                    })
                  }
                >
                  退出参数对比
                </button>
              )}
            </>
          ) : (
            <>
              <label>
                扫描参数
                <select
                  value={key}
                  onChange={(e) => {
                    setParameter(e.target.value)
                    changeEntries('')
                    chooseSecond('')
                    changeSecond('')
                  }}
                >
                  {Object.entries(fields).map(([id, text]) => (
                    <option key={id} value={id}>
                      {text}
                    </option>
                  ))}
                </select>
              </label>
              <label>
                扫描值（2–16 个，用逗号分隔）
                <input value={entries} onChange={(e) => changeEntries(e.target.value)} />
              </label>
              <label>
                第二个参数（可选）
                <select
                  value={second}
                  onChange={(e) => {
                    chooseSecond(e.target.value)
                    changeSecond('')
                  }}
                >
                  <option value="">不选 · 单参数</option>
                  {Object.entries(fields)
                    .filter(
                      ([id]) =>
                        id !== key &&
                        !(
                          d.controller === 'rpp' &&
                          [id, key].includes('rpp_lookahead_m') &&
                          [id, key].some((k) => ['rpp_time_s', 'rpp_min_m', 'rpp_max_m'].includes(k))
                        ),
                    )
                    .map(([id, text]) => (
                      <option key={id} value={id}>
                        {text}
                      </option>
                    ))}
                </select>
              </label>
              {second && (
                <label>
                  第二组扫描值 · 范围 {template.nav_fields[second]?.bounds.join('–')}
                  <input value={secondInput} onChange={(e) => changeSecond(e.target.value)} />
                  {valid && (
                    <small>
                      {values.length} × {secondValues.length} = {values.length * secondValues.length} 组 ·
                      每批最多 96 组
                    </small>
                  )}
                </label>
              )}
              <p>
                {limits && `主参数范围 ${limits.join('–')} · `}
                应用后将取消其他扫描维度。
                {[key, second].some((k) => ['rpp_time_s', 'rpp_min_m', 'rpp_max_m'].includes(k))
                  ? '各组均使用速度自适应前视。'
                  : ''}
              </p>
              <button
                disabled={!valid || (!!second && values.length * secondValues.length > 96)}
                onClick={() => {
                  edit({
                    matrix_plan: {
                      all: false,
                      nav: false,
                      axes: [
                        [0, 0, 1],
                        [0, 0, 1],
                        [0, 0, 1],
                      ],
                      sweep: { key, values },
                      secondary: second ? { key: second, values: secondValues } : null,
                    },
                  })
                  configure(false)
                }}
              >
                应用扫描值
              </button>
              <button onClick={() => configure(false)}>取消</button>
            </>
          )}
        </div>
        {!sweep && !editingSweep && (
          <>
            {!sensors && (
              <>
                {physical ? (
                  <p className="flowNote">
                    使用 {d.robot_plan?.name} 的原车机构比较导航策略。车型、尺寸和载荷由原车文件确定。
                  </p>
                ) : (
                  <label>
                    <input type="checkbox" checked={all} onChange={(e) => multi(e.target.checked)} />
                    跨车型对比（其他底盘使用默认结构）
                  </label>
                )}
                {all && chips('models', ['differential', 'mecanum', 'orthogonal_omni', 'dual_steer'])}
                <label>
                  <input type="checkbox" checked={nav} onChange={(e) => combine(e.target.checked)} />
                  遍历规划器和控制器
                </label>
                {nav && (
                  <>
                    {chips('planners', plannerOptions)}
                    {chips('controllers', controllerOptions)}
                    <small>仅显示所选车型可用的组合；RPP 仅适用于差速和 Carter，Graceful 为实验预设，不参与批量对比。</small>
                  </>
                )}
              </>
            )}
            {!physical && d.model !== 'original' && (
              <label>
                <input
                  type="checkbox"
                  checked={both}
                  onChange={(e) => edit({ matrix_plan: { ...plan, loads: e.target.checked } })}
                />
                同时测试空载和带载（沿用车辆设计的货物尺寸及偏移，未指定时为 500 × 350 × 240 mm）
              </label>
            )}
            {!!d.stops?.length && (
              <label>
                正式批次每站重复次数
                <select
                  value={d.station_repeats ?? 1}
                  onChange={(e) => edit({ station_repeats: +e.target.value })}
                >
                  {Array.from({ length: 10 }, (_, i) => (
                    <option key={i} value={i + 1}>
                      {i + 1} 趟
                    </option>
                  ))}
                </select>
                <small>与单车逐站复位共用。地图预筛每站只检查一次。</small>
              </label>
            )}
            {!sensors && !physical && (all || d.model !== 'original') && (
              <>
                <details className="flowExtra" open={axes.some(([l, h]) => !!l || !!h)}>
                  <summary>
                    尺寸扫描 ·{' '}
                    {axes
                      .map(([l, h, step], i) =>
                        l === h ? d.size[i] + l : d.size[i] + l + '–' + (d.size[i] + h),
                      )
                      .join(' × ')}{' '}
                    mm
                  </summary>
                  <p>按当前尺寸增减（mm）。例如 −50 到 50、步长 25，共五档。上下限相同只测一档。</p>
                  {axes.map((row, i) => (
                    <div className="fields" key={i}>
                      {row.map((n, j) => (
                        <label key={j}>
                          {['车长', '车宽', '车高'][i]} · {['下限偏移', '上限偏移', '步长'][j]}
                          <input
                            type="number"
                            min={j === 2 ? 1 : -5000}
                            max={5000}
                            defaultValue={n}
                            onChange={(e) =>
                              delta(
                                axes.map((r, k) =>
                                  k !== i ? r : r.map((v, m) => (m === j ? e.target.valueAsNumber : v)),
                                ),
                              )
                            }
                          />
                        </label>
                      ))}
                    </div>
                  ))}
                </details>
              </>
            )}
          </>
        )}
        <p className="matrixCount">
          {sensors && !supported
            ? '当前车辆不支持布局对比'
            : count > 96
              ? '超过上限'
              : count
                ? count + ' 组参数'
                : '正在核对扫描范围'}{' '}
          · 每批最多 96 组{count > 96 ? '，请缩小范围或增大步长' : ''}
        </p>
      </fieldset>
      {count > 0 && count <= 96 && (
        <p className="flowNote matrixPlan">
          计划上限 · {count} 组 × {d.stops?.length || 1} 个目标 ×{' '}
          {d.stops?.length ? (d.station_repeats ?? 1) : 1} 次，共{' '}
          {count * (d.stops?.length || 1) * (d.stops?.length ? (d.station_repeats ?? 1) : 1)}{' '}
          趟。预筛每个目标只检查一次。
        </p>
      )}
      {!editingSweep && (
        <>
          <h3><span className="trialStepNo">3</span>筛选并准备</h3>
          <p>自动筛选会检查车辆和地图，只勾选全部目标通过的组合。确认入围方案后再准备正式批次。</p>
          <div className="matrixActions">
            <button
              disabled={working || !count || count > 96}
              onClick={() => (busy ? task.current?.abort() : scan())}
            >
              {busy ? '停止筛选' : '生成并预检'}
            </button>
            {!busy && (
              <button
                className="primary"
                disabled={working || !count || count > 96}
                onClick={() => scan(true)}
              >
                自动预检并筛选
              </button>
            )}
          </div>
          {!rows.length && note && <p className="alert">{note}</p>}
          {!!rows.length && (
            <>
              {new Set(
                rows.filter((r, i) => r.ok && (!selected.length || selected.includes(i))).map((r) => r.speed),
              ).size > 1 && (
                <p className="alert" role="alert">
                  所比较方案的主控制器前进设定不同，耗时差异不能单独归因于算法。
                </p>
              )}
              {new Set(
                rows
                  .filter((r, i) => r.ok && (!selected.length || selected.includes(i)))
                  .map((r) => r.safety),
              ).size > 1 && (
                <p className="alert">
                  入选方案的代价地图或运动安全配置不同（含自动计算的窗口与膨胀半径），请核对后再比较。
                </p>
              )}
              <p role="status">
                已检查 {rows.length} / {count} 组 · {rows.filter((r) => r.ok).length} 组输入通过 · 已选{' '}
                {selected.length} 组
              </p>
              <div className="matrixActions matrixResultActions">
                <button onClick={() => download(new Blob([JSON.stringify(rows, null, 2)]), 'matrix.json')}>
                  导出 {rows.length} 项
                </button>
                <button disabled={busy || working || !rows.some((r) => r.ok)} onClick={() => prepare(true)}>
                  地图几何预筛
                </button>
                <button
                  className={created ? '' : 'primary'}
                  disabled={busy || working || !selected.length}
                  onClick={() => prepare(false)}
                >
                  准备入围批次 · {selected.length} 方案
                </button>
                {created && (
                  <button className="primary" onClick={() => runPrepared(created)}>
                    前往仿真运行 · {created}
                  </button>
                )}
              </div>
              <p>{working ? '正在生成试验目录，请勿切换或修改项目…' : note}</p>
              <div className="matrixCandidates">
                {rows.map(({ draft: a, result, ok, sensorLabel, geometry }, i) => (
                  <p key={i}>
                    <input
                      type="checkbox"
                      aria-label={'选择方案 ' + (i + 1)}
                      disabled={working || busy || !ok}
                      checked={selected.includes(i)}
                      onChange={(e) => {
                        remember('')
                        report('')
                        choose(e.target.checked ? [...selected, i] : selected.filter((n) => n !== i))
                      }}
                    />
                    <button
                      disabled={busy || working || !ok}
                      onClick={async () => {
                        if (
                          await confirmAction(
                            '应用到单车',
                            '将替换当前单车草稿的车型、尺寸、结构、传感器和导航配置。',
                            '应用方案',
                          )
                        )
                          edit({ ...a, mode: 'single' })
                      }}
                    >
                      应用到单车
                    </button>{' '}
                    {sensorLabel && <strong>{sensorLabel} · </strong>}
                    {models[a.model] || '原车'}{' '}
                    {a.model === 'original' ? '' : a.structure?.values.loaded ? '带载' : '空载'} ·{' '}
                    {sweep && (
                      <strong>
                        {fields[sweep.key]} = {a.nav_tuning?.[sweep.key]} ·{' '}
                        {secondary && (
                          <>
                            {fields[secondary.key]} = {a.nav_tuning?.[secondary.key]} ·{' '}
                          </>
                        )}
                      </strong>
                    )}
                    {a.size.join(' × ')} mm · {a.planner} / {a.controller} · {result}
                    {geometry && <small> · {geometry}</small>}
                    {coverage[i] && (
                      <small>
                        　{coverage[i].variant} · 可用目标 {coverage[i].passed}/{coverage[i].total}{' '}
                        {coverage[i].failures.map((f) => f.target + ' ' + f.reason).join(' / ')}
                      </small>
                    )}
                  </p>
                ))}
              </div>
            </>
          )}
        </>
      )}
    </section>
  )
}
