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
  const sensorPrev = useRef<MatrixPlan | null>(null)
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
    if (enabled) {
      sensorPrev.current = { ...plan, sensor_layouts: null }
      edit({
        matrix_plan: {
          ...plan,
          all: false,
          nav: false,
          loads: plan.loads,
          axes: [
            [0, 0, 1],
            [0, 0, 1],
            [0, 0, 1],
          ],
          sensor_layouts: current,
        },
      })
      return
    }
    const previous = sensorPrev.current
    sensorPrev.current = null
    edit({
      matrix_plan: previous
        ? { ...previous, sensor_layouts: null }
        : { ...plan, sensor_layouts: null, all: false, nav: true },
    })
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
  const parseNumbers = (text: string) =>
    text.trim() ? text.trim().split(/[，,、\s]+/).filter(Boolean).map(Number) : []
  const secondValues = parseNumbers(secondInput)
  function withinRange(name: string, n: number) {
    const field = template.nav_fields[name]
    return (
      !!field &&
      Number.isFinite(n) &&
      n >= field.bounds[0] &&
      n <= field.bounds[1] &&
      (field.step < 1 || n % field.step === 0)
    )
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
  const limits = key ? template.nav_fields[key]?.bounds : undefined
  const values = parseNumbers(entries)
  const valid =
    secondValid &&
    values.length >= 2 &&
    values.length <= 16 &&
    values.every((n) => withinRange(key, n)) &&
    new Set(values).size === values.length
  const valueError = !entries.trim()
    ? '请输入 2–16 个扫描值'
    : values.length < 2 || values.length > 16
      ? '扫描值需要 2–16 个'
      : !values.every((n) => withinRange(key, n))
        ? `扫描值需为 ${limits?.join('–') ?? ''} 范围内的数字${template.nav_fields[key]?.step >= 1 ? `，且为步长 ${template.nav_fields[key].step} 的倍数` : ''}`
        : new Set(values).size !== values.length
          ? '扫描值不能重复'
          : ''
  const secondError = !second
    ? ''
    : !(second in fields)
      ? '第二个参数不可用'
      : second === key
        ? '两个参数不能相同'
        : !secondInput.trim()
          ? '请输入第二组扫描值'
          : secondValues.length < 2 || secondValues.length > 16
            ? '第二组扫描值需要 2–16 个'
            : !secondValues.every((n) => withinRange(second, n))
              ? `第二组扫描值需为 ${template.nav_fields[second]?.bounds.join('–')} 范围内的数字`
              : new Set(secondValues).size !== secondValues.length
                ? '第二组扫描值不能重复'
                : ''
  function openSweep() {
    setParameter(sweep && fields[sweep.key] ? sweep.key : Object.keys(fields)[0])
    changeEntries(sweep?.values.join(', ') ?? '')
    chooseSecond(secondary?.key ?? '')
    changeSecond(secondary?.values.join(', ') ?? '')
    configure(true)
  }
  function pick(next: number[]) {
    remember('')
    report('')
    choose(next)
  }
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
  const okIndexes = rows.flatMap((r, i) => (r.ok ? [i] : []))
  const selectedRows = rows.filter((_, i) => selected.includes(i))
  const sweepKeyLabel = sweep ? fields[sweep.key] ?? sweep.key : ''
  const secondaryLabel = secondary ? fields[secondary.key] ?? secondary.key : ''
  const scopeChips: string[] = []
  if (sensors) scopeChips.push('传感器布局')
  else {
    if (all) scopeChips.push('跨车型')
    if (nav) scopeChips.push('规划器 / 控制器')
    if (both) scopeChips.push('空载 / 带载')
    if (sweep) scopeChips.push(secondary ? '双参数扫描' : '参数扫描')
    if (axes.some(([l, h]) => !!l || !!h)) scopeChips.push('尺寸扫描')
    if (d.stops?.length && (d.station_repeats ?? 1) > 1)
      scopeChips.push(`每站 ${d.station_repeats ?? 1} 趟`)
  }
  if (!scopeChips.length) scopeChips.push('仅当前车辆')
  const countLabel =
    sensors && !supported
      ? '当前车辆不支持布局对比'
      : !grid
        ? '正在核对扫描范围'
        : grid.count_exceeded
          ? '超过上限'
          : count
            ? `${count} 组参数`
            : '没有可比较的组合'
  const sweepGroups = values.length * (second ? secondValues.length : 1)
  return (
    <section className="card padded matrixFlow">
      {d.vehicle_source === 'supplier' && !d.robot_plan?.physical && (
        <p className="flowNote matrixSupplierNote">
          各方案沿用 {d.robot_plan?.name}{' '}
          的外观。尺寸和底盘变化用于等效对比，不能改变厂商模型。外观超出设定车体时无法挂载。
        </p>
      )}

      <div className="matrixHead">
        <div>
          <h3>
            <span className="trialStepNo">2</span>选择比较项
          </h3>
          <p>未勾选的项目沿用当前车辆设置。首次尝试可只比较导航策略。</p>
        </div>
        <div className="matrixScope" aria-label="当前比较范围">
          {scopeChips.map((chip) => (
            <span key={chip}>{chip}</span>
          ))}
        </div>
      </div>

      <fieldset disabled={busy || working}>
        {editingSweep ? (
          <div className="sweepSetup matrixSweepEditor">
            <div className="matrixSectionHead">
              <strong>设置参数对比</strong>
              <small>扫描参数由你指定，不会改写车辆默认值。</small>
            </div>
            <div className="matrixFieldGrid">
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
                <input
                  value={entries}
                  placeholder="例如 0.2, 0.4, 0.6"
                  onChange={(e) => changeEntries(e.target.value)}
                />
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
                  <input
                    value={secondInput}
                    placeholder="例如 0.3, 0.6"
                    onChange={(e) => changeSecond(e.target.value)}
                  />
                </label>
              )}
            </div>
            {valid ? (
              <p className="matrixValidation ok">
                {values.length} × {second ? secondValues.length : 1} = {sweepGroups} 组
              </p>
            ) : (
              <p className="matrixValidation">{valueError || secondError}</p>
            )}
            <p className="matrixEditorHint">
              {limits && `主参数范围 ${limits.join('–')} · `}
              应用后将取消其他扫描维度。
              {[key, second].some((k) => ['rpp_time_s', 'rpp_min_m', 'rpp_max_m'].includes(k))
                ? '各组均使用速度自适应前视。'
                : ''}
            </p>
            <div className="matrixEditorActions">
              <button
                className="primary"
                disabled={!valid || (!!second && sweepGroups > 96)}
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
            </div>
          </div>
        ) : (
          <>
            <div className="matrixBlock">
              <div className="matrixBlockHead">
                <strong>比较维度</strong>
                <small>
                  {sensors
                    ? '固定底盘和导航，只比较传感器布局'
                    : '勾选要纳入对比的车型、算法、载荷与传感器'}
                </small>
              </div>
              <div className="matrixOptions">
                {!sweep && (
                  <div className={`matrixOptionCard${sensors ? ' wide' : ''}`}>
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
                      <p className="matrixOptionHint">
                        布局对照仅支持自研底盘的三层虚拟基准模式。闭环不能与无扫描器方案混用。
                      </p>
                    ) : (
                      sensors && (
                        <p className="matrixOptionHint">
                          固定底盘、尺寸、目标和导航参数，比较无建模传感器、前后低位双扫描器和当前草稿，重复布局自动合并。导航仍使用虚拟扫描环，原生传感器不参与导航。地图预筛只检查通行条件。
                        </p>
                      )
                    )}
                  </div>
                )}
                {!sweep && !sensors && (
                  <>
                    {physical ? (
                      <p className="matrixOptionHint">
                        使用 {d.robot_plan?.name} 的原车机构比较导航策略。车型、尺寸和载荷由原车文件确定。
                      </p>
                    ) : (
                      <div className="matrixOptionCard">
                        <label>
                          <input
                            type="checkbox"
                            checked={all}
                            onChange={(e) => multi(e.target.checked)}
                          />
                          跨车型对比（其他底盘使用默认结构）
                        </label>
                        {all && (
                          <div className="matrixChipGroup">
                            <span>车型</span>
                            {chips('models', ['differential', 'mecanum', 'orthogonal_omni', 'dual_steer'])}
                          </div>
                        )}
                      </div>
                    )}
                    <div className="matrixOptionCard">
                      <label>
                        <input
                          type="checkbox"
                          checked={nav}
                          onChange={(e) => combine(e.target.checked)}
                        />
                        遍历规划器和控制器
                      </label>
                      {nav && (
                        <>
                          <div className="matrixChipGroups">
                            <div className="matrixChipGroup">
                              <span>规划器</span>
                              {chips('planners', plannerOptions)}
                            </div>
                            <div className="matrixChipGroup">
                              <span>控制器</span>
                              {chips('controllers', controllerOptions)}
                            </div>
                          </div>
                          <small className="matrixOptionHint">
                            仅显示所选车型可用的组合；RPP 仅适用于差速和 Carter，Graceful 为实验预设，不参与批量对比。
                          </small>
                        </>
                      )}
                    </div>
                    {!physical && d.model !== 'original' && (
                      <div className="matrixOptionCard">
                        <label>
                          <input
                            type="checkbox"
                            checked={both}
                            onChange={(e) => edit({ matrix_plan: { ...plan, loads: e.target.checked } })}
                          />
                          同时测试空载和带载（沿用车辆设计的货物尺寸及偏移，未指定时为 500 × 350 × 240 mm）
                        </label>
                      </div>
                    )}
                    {!!d.stops?.length && (
                      <div className="matrixOptionCard wide">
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
                          <small className="matrixOptionHint">
                            与单车逐站复位共用。地图预筛每站只检查一次。
                          </small>
                        </label>
                      </div>
                    )}
                  </>
                )}
              </div>
            </div>

            {!sensors && (
              <div className="matrixBlock">
                <div className="matrixBlockHead">
                  <strong>参数扫描</strong>
                  <small>可选：固定其他条件，只改变指定参数或车辆尺寸</small>
                </div>
                <div className="matrixSweepRow">
                  <div className="matrixSweep">
                  <div className="sweepSetup">
                    <strong>
                      {sweep
                        ? `${secondary ? '双参数' : '单参数'}对比 · ${sweepKeyLabel}`
                        : '参数对比'}
                    </strong>
                    {sweep ? (
                      <>
                        <p className="matrixSweepValues">
                          {sweepKeyLabel}：{sweep.values.join(' / ')}
                          {secondary && (
                            <>
                              <br />
                              {secondaryLabel}：{secondary.values.join(' / ')}
                            </>
                          )}
                        </p>
                        <p>
                          固定当前车型、尺寸、载荷与路线 · {d.planner} / {d.controller}
                        </p>
                        <div className="matrixSweepActions">
                          <button onClick={openSweep}>修改扫描值</button>
                          <button
                            onClick={() =>
                              edit({
                                matrix_plan: { ...plan, sweep: null, secondary: null },
                              })
                            }
                          >
                            退出参数对比
                          </button>
                        </div>
                      </>
                    ) : (
                      <>
                        <p>
                          固定当前车型、尺寸、载荷、路线与算法，扫描一项参数，或选择第二项生成所有配对。试验值由你指定，不会改写车辆默认值。
                        </p>
                        <button onClick={openSweep}>设置参数对比</button>
                      </>
                    )}
                  </div>
                  </div>

                  {!sensors && !physical && (all || d.model !== 'original') && (
                    <details
                      className="flowExtra matrixSizeScan"
                open={axes.some(([l, h]) => !!l || !!h)}
              >
                <summary>
                  尺寸扫描 ·{' '}
                  {axes
                    .map(([l, h], i) =>
                      l === h ? d.size[i] + l : d.size[i] + l + '–' + (d.size[i] + h),
                    )
                    .join(' × ')}{' '}
                  mm
                </summary>
                <div className="matrixSizeBody">
                  <p>按当前尺寸增减（mm）。例如 −50 到 50、步长 25，共五档。上下限相同只测一档。</p>
                  <div className="matrixSizeGrid">
                    {axes.map((row, i) => (
                      <div className="matrixSizeDim" key={i}>
                        <strong>{['车长', '车宽', '车高'][i]}</strong>
                        <div className="fields">
                          {row.map((n, j) => (
                            <label key={j}>
                              {['下限', '上限', '步长'][j]}
                              <input
                                type="number"
                                min={j === 2 ? 1 : -5000}
                                max={5000}
                                value={Number.isFinite(n) ? n : 0}
                                onChange={(e) => {
                                  const next = e.target.value === '' ? 0 : e.target.valueAsNumber
                                  if (!Number.isFinite(next)) return
                                  delta(
                                    axes.map((r, k) =>
                                      k !== i ? r : r.map((v, m) => (m === j ? next : v)),
                                    ),
                                  )
                                }}
                              />
                            </label>
                          ))}
                        </div>
                      </div>
                    ))}
                  </div>
                </div>
              </details>
                  )}
                </div>
              </div>
            )}

            <div className="matrixPlanBar">
              <span className={`matrixCount${grid?.count_exceeded ? ' over' : ''}`}>
                {countLabel} · 每批最多 96 组
                {grid?.count_exceeded ? '，请缩小范围或增大步长' : ''}
              </span>
              {count > 0 && count <= 96 && (
                <span className="matrixPlanText">
                  计划上限 · {count} 组 × {d.stops?.length || 1} 个目标 ×{' '}
                  {d.stops?.length ? (d.station_repeats ?? 1) : 1} 次，共{' '}
                  {count * (d.stops?.length || 1) * (d.stops?.length ? (d.station_repeats ?? 1) : 1)}{' '}
                  趟。预筛每个目标只检查一次。
                </span>
              )}
            </div>
          </>
        )}
      </fieldset>

      {!editingSweep && (
        <div className="matrixStage">
          <div className="matrixSectionHead">
            <h3>
              <span className="trialStepNo">3</span>筛选并准备
            </h3>
            <p>自动筛选会检查车辆和地图，只勾选全部目标通过的组合。确认入围方案后再准备正式批次。</p>
          </div>
          <div className="matrixActions">
            <button
              className={busy ? 'matrixStop' : ''}
              disabled={working || (!busy && (!count || count > 96))}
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
          {busy && (
            <div className="matrixProgress" role="status">
              <span>
                正在预检 {rows.length} / {count || '…'} 组
              </span>
              <div>
                <i
                  style={{
                    width: count
                      ? `${Math.min(100, Math.round((rows.length / count) * 100))}%`
                      : '0%',
                  }}
                />
              </div>
            </div>
          )}
          {!rows.length && note && <p className="alert">{note}</p>}
          {!!rows.length && (
            <>
              <div className="matrixResultSummary">
                <span>
                  已检查 <b>{rows.length}</b> / {count} 组
                </span>
                <span>
                  输入通过 <b>{okIndexes.length}</b> 组
                </span>
                <span>
                  已选 <b>{selected.length}</b> 组
                </span>
                <div className="matrixSelectionActions">
                  <button
                    disabled={busy || working || !okIndexes.length || selected.length === okIndexes.length}
                    onClick={() => pick(okIndexes)}
                  >
                    全选通过
                  </button>
                  <button disabled={busy || working || !selected.length} onClick={() => pick([])}>
                    清空选择
                  </button>
                </div>
              </div>
              {new Set(selectedRows.filter((r) => r.ok).map((r) => r.speed)).size > 1 && (
                <p className="alert" role="alert">
                  所比较方案的主控制器前进设定不同，耗时差异不能单独归因于算法。
                </p>
              )}
              {new Set(selectedRows.filter((r) => r.ok).map((r) => r.safety)).size > 1 && (
                <p className="alert">
                  入选方案的代价地图或运动安全配置不同（含自动计算的窗口与膨胀半径），请核对后再比较。
                </p>
              )}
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
              <p className="matrixNote">
                {working ? '正在生成试验目录，请勿切换或修改项目…' : note}
              </p>
              <div className="matrixCandidates">
                {rows.map(({ draft: a, result, ok, sensorLabel, geometry }, i) => {
                  const picked = selected.includes(i)
                  const cov = coverage[i]
                  const sweepValue = sweep
                    ? `${fields[sweep.key] ?? sweep.key} = ${a.nav_tuning?.[sweep.key]}`
                    : ''
                  const secondaryValue = secondary
                    ? `${fields[secondary.key] ?? secondary.key} = ${a.nav_tuning?.[secondary.key]}`
                    : ''
                  return (
                    <div
                      key={i}
                      className={`matrixCandidate${picked ? ' picked' : ''}${ok ? '' : ' failed'}`}
                    >
                      <label className="matrixCandidateCheck">
                        <input
                          type="checkbox"
                          aria-label={'选择方案 ' + (i + 1)}
                          disabled={working || busy || !ok}
                          checked={picked}
                          onChange={(e) =>
                            pick(e.target.checked ? [...selected, i] : selected.filter((n) => n !== i))
                          }
                        />
                      </label>
                      <div className="matrixCandidateBody">
                        <div className="matrixCandidateTitle">
                          <strong>{models[a.model] || '原车'}</strong>
                          <span className="matrixTag">
                            {a.model === 'original'
                              ? '原车'
                              : a.structure?.values.loaded
                                ? '带载'
                                : '空载'}
                          </span>
                          <span className="matrixTag">
                            {a.planner} / {a.controller}
                          </span>
                          {sensorLabel && <span className="matrixTag">{sensorLabel}</span>}
                          <span className={`matrixStatus ${ok ? 'ok' : 'fail'}`}>
                            {ok ? '输入通过' : '不可用'}
                          </span>
                        </div>
                        <div className="matrixCandidateMeta">
                          <span>{a.size.join(' × ')} mm</span>
                          {sweepValue && <span className="matrixSweepTag">{sweepValue}</span>}
                          {secondaryValue && <span className="matrixSweepTag">{secondaryValue}</span>}
                          {cov && (
                            <span className="matrixCoverage">
                              {cov.variant} · 可用目标 {cov.passed}/{cov.total}
                            </span>
                          )}
                        </div>
                        <p className="matrixCandidateResult">{result}</p>
                        {geometry && <small className="matrixCandidateGeometry">{geometry}</small>}
                        {cov && cov.failures.length > 0 && (
                          <small className="matrixCandidateFailures">
                            {cov.failures.map((f) => f.target + ' ' + f.reason).join(' / ')}
                          </small>
                        )}
                      </div>
                      <button
                        className="matrixApply"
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
                      </button>
                    </div>
                  )
                })}
              </div>
            </>
          )}
        </div>
      )}
    </section>
  )
}
