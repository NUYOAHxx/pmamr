import { confirmAction } from './confirmAction'
import { useState, useRef, useEffect } from 'react'
import { api, download, message, models, type Draft, type Check } from './api'
import type { Props } from './Workspace'
type Row = { draft: Draft; result: string; ok: boolean }
export default function Matrix({
  draft: d,
  edit,
  runPrepared,
}: Props & { runPrepared: (id: string) => void }) {
  const [created, remember] = useState('')
  const [rows, set] = useState<Row[]>([]),
    [busy, wait] = useState(false)
  const plan: NonNullable<Draft['matrix_plan']> = d.matrix_plan ?? {
    all: false,
    nav: true,
    axes: [
      [0, 0, 25],
      [0, 0, 25],
      [0, 0, 25],
    ],
  }
  const physical = d.vehicle_source === 'supplier' && d.robot_plan?.physical
  const { nav, axes } = plan
  const all = !physical && plan.all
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
  type Variant = Pick<Draft, 'model' | 'planner' | 'controller' | 'size'> & { loaded: boolean | null }
  const [grid, setGrid] = useState<{ rows: Variant[]; count_exceeded: boolean }>()
  const count = grid?.count_exceeded ? 97 : (grid?.rows.length ?? 0)
  useEffect(() => {
    const c = new AbortController()
    setGrid(undefined)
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
      for (const { model, planner, controller, size, loaded } of grid?.rows ?? []) {
        if (c.signal.aborted) return
        const draft: Draft = {
          ...d,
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
        let result = '',
          ok = false
        try {
          const info = await api<Check>('check', draft, c.signal)
          result = '包络 ' + info.envelope_width_mm.toFixed(1) + ' mm'
          ok = true
        } catch (e) {
          result = message(e)
        }
        if (!c.signal.aborted) {
          tested.push({ draft, result, ok })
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
      <h3>2 · 选择比较项</h3>
      <p>未勾选的项目沿用当前车辆设置。首次尝试可只比较导航策略。</p>
      <fieldset disabled={busy || working}>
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
            {chips('planners', ['navfn', 'smac'])}
            {chips('controllers', ['dwb', 'mppi', 'rpp'])}
            <small>RPP 仅适用于差速和 Carter，自动跳过不兼容组合。</small>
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
        {!physical && (all || d.model !== 'original') && (
          <>
            <details className="flowExtra" open={axes.some(([l, h]) => !!l || !!h)}>
              <summary>
                尺寸扫描 ·{' '}
                {axes
                  .map(([l, h, step], i) => (l === h ? d.size[i] + l : d.size[i] + l + '–' + (d.size[i] + h)))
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
        <p>
          {count > 96 ? '超过上限' : count ? count + ' 组参数' : '正在核对扫描范围'} · 每批最多 96 组
          {count > 96 ? '，请缩小范围或增大步长' : ''}
        </p>
      </fieldset>
      {count > 0 && count <= 96 && (
        <p className="flowNote">
          计划上限 · {count} 组 × {d.stops?.length || 1} 个目标 ×{' '}
          {d.stops?.length ? (d.station_repeats ?? 1) : 1} 次，共{' '}
          {count * (d.stops?.length || 1) * (d.stops?.length ? (d.station_repeats ?? 1) : 1)}{' '}
          趟。预筛每个目标只检查一次。
        </p>
      )}
      <h3>3 · 筛选并准备</h3>
      <p>自动筛选会检查车辆和地图，只勾选全部目标通过的组合。确认入围方案后再准备正式批次。</p>
      <button
        disabled={working || !count || count > 96}
        onClick={() => (busy ? task.current?.abort() : scan())}
      >
        {busy ? '停止筛选' : '生成并预检'}
      </button>
      {!busy && (
        <button disabled={working || !count || count > 96} onClick={() => scan(true)}>
          自动预检并筛选
        </button>
      )}
      {!rows.length && note && <p className="alert">{note}</p>}
      {!!rows.length && (
        <>
          <p role="status">
            已检查 {rows.length} / {count} 组 · {rows.filter((r) => r.ok).length} 组输入通过 · 已选{' '}
            {selected.length} 组
          </p>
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
          <p>{working ? '正在生成试验目录，请勿切换或修改项目…' : note}</p>
          {created && (
            <button className="primary" onClick={() => runPrepared(created)}>
              前往仿真运行 · {created}
            </button>
          )}
          <div className="matrixCandidates">
            {rows.map(({ draft: a, result, ok }, i) => (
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
                    if (await confirmAction('应用到单车', '将替换当前单车草稿的车型、尺寸和导航配置。', '应用方案'))
                      edit({ ...a, mode: 'single' })
                  }}
                >
                  应用到单车
                </button>{' '}
                {models[a.model] || '原车'}{' '}
                {a.model === 'original' ? '' : a.structure?.values.loaded ? '带载' : '空载'} ·{' '}
                {a.size.join(' × ')} mm · {a.planner} / {a.controller} · {result}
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
    </section>
  )
}
