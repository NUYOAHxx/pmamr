import { lazy, Suspense, useEffect, useMemo, useRef, useState } from 'react'
import { useNavigationPreview } from './NavigationPreview'
import { Box } from 'lucide-react'
import { pointArrivalText, standardSize, models, type Draft, type StrategyOption, type Template } from './api'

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
  digits,
  bounds,
  inputId,
}: {
  label: string
  value: number
  set: (n: number) => void
  step?: number
  digits?: number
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
        step={digits != null || (bounds && step < 1) ? 'any' : step}
        value={text ?? Number(value.toFixed(digits ?? 5))}
        onChange={(e) => {
          markInvalid(false)
          change(e.target.value)
        }}
        onKeyDown={(e) => {
          if (e.key === 'Enter') e.currentTarget.blur()
          // Imported poses may be off the step grid. Nudge relative to the current value.
          if (digits != null && (e.key === 'ArrowUp' || e.key === 'ArrowDown')) {
            e.preventDefault()
            const current = text ? Number(text) : value
            change(String(Number((current + (e.key === 'ArrowUp' ? step : -step)).toFixed(digits))))
          }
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

function siteSetting(t: Template, key: string) {
  return ['局部代价地图', '全局代价地图', '雷达观测', '运动安全'].includes(t.nav_fields[key]?.group)
}

function resetApproach(d: Draft): Partial<Draft> {
  if (d.mode === 'fleet') return {}
  return {
    ...(d.hybrid_approach && { hybrid_approach: null }),
    ...(d.align_before_goal && { align_before_goal: false, straighten_pivot: false }),
    ...(d.link_grid_goal && { link_grid_goal: false }),
  }
}

export function strategyTuning(t: Template, d: Draft, strategy?: StrategyOption) {
  const tuning: Record<string, number> = {}
  for (const [key, value] of Object.entries(strategy?.nav_tuning ?? {})) {
    if (!siteSetting(t, key)) tuning[key] = value
  }
  for (const [key, value] of Object.entries(d.nav_tuning ?? {})) {
    if (siteSetting(t, key)) tuning[key] = value
  }
  return tuning
}

export function VehicleForm({ draft: d, edit, template: t }: Props) {
  const original = d.model === 'original'
  const choose = (model: string) => {
    if (
      (d.structure ||
        d.vendor ||
        (d.robot_plan?.physical && Object.keys(d.robot_plan.joints ?? {}).length)) &&
      !confirm('切换底盘将重置自定义结构、规格表关联和关节映射，是否继续？')
    )
      return
    const resolved = model === 'original' ? t.original : model
    // Synthetic FAB projects use the same point/station recommendation as the navigation tab.
    const strategy = t.synthetic ? recommendedStrategy(t, d, resolved) : defaultStrategy(t, resolved)
    edit({
      model,
      ...(d.robot_plan?.physical ? { robot_plan: { ...d.robot_plan, joints: {} } } : {}),
      structure: null,
      vendor: null,
      motion: {},
      ...resetApproach(d),
      nav_tuning: strategyTuning(t, d, strategy),
      ...(t.synthetic && strategy?.precision_stop && d.precision_stop == null ? { precision_stop: true } : {}),
      ...(!t.synthetic
        ? model === 'original'
          ? { size: t.draft.size, speed: t.draft.speed }
          : original
            ? { size: standardSize, speed: Number(t.profiles?.[model]?.forward ?? t.draft.speed) }
            : {}
        : {}),
      planner: strategy?.planner ?? d.planner,
      controller:
        strategy?.controller ??
        (d.controller === 'rpp' && !['differential', 'carter'].includes(resolved) ? 'dwb' : d.controller),
    })
  }
  const options = [
    ...(!t.synthetic ? [{ value: 'original', label: `沿用现场标定 · ${models[t.original]}` }] : []),
    ...Object.entries(models)
      .filter(([v]) => v !== 'carter')
      .map(([value, label]) => ({ value, label })),
  ]
  const supplier = d.vehicle_source === 'supplier'
  return (
    <div className="chassisForm">
      <h3>
        <Box /> 车辆参数
      </h3>
      <div className="chassisChoices" role="group" aria-label="底盘方案">
        {options.map((o) => (
          <button key={o.value} aria-pressed={o.value === d.model} onClick={() => choose(o.value)}>
            {o.label}
          </button>
        ))}
      </div>
      {original ? (
        <p className="chassisNote">保留原始轮组、载荷和限速。切换到标准底盘会替换整车配置。</p>
      ) : (
        <>
          <div className="fields chassisDims">
            {['长', '宽', '高'].map((v, i) => (
              <Numeric
                key={v}
                label={v + ' mm'}
                value={d.size[i]}
                set={(n) => edit({ size: d.size.map((x, k) => (k === i ? n : x)) })}
              />
            ))}
          </div>
          <div className="chassisMeta">
            {!d.vendor && !supplier && (
              <button
                disabled={d.size.every((v, i) => v === standardSize[i])}
                onClick={() => edit({ size: standardSize })}
              >
                使用预设 840 × 510 × 612 mm
              </button>
            )}
            <div className="chassisStatusRow">
              {supplier ? (
                <p className="chassisNote">按厂商数据填写导航外廓。尺寸用于通行和停靠计算，不缩放模型。</p>
              ) : (
                <p className="chassisStatus">
                  <i aria-hidden="true" />
                  {d.structure?.values.loaded ? '已安装载荷' : '空载'} ·{' '}
                  {d.structure ? '使用自定义结构' : '轮位随尺寸联动'}
                </p>
              )}
              {(() => {
                const control = t.structures?.[d.model]?.controls.loaded
                if (!control) return null
                const values = d.structure?.values ?? {}
                return (
                  <label className="loadToggle">
                    <input
                      type="checkbox"
                      checked={Boolean(values.loaded ?? control.value)}
                      onChange={(e) =>
                        edit({
                          structure: {
                            model: d.model,
                            values: { ...values, loaded: e.target.checked },
                          },
                        })
                      }
                    />
                    {control.label}
                  </label>
                )
              })()}
            </div>
          </div>
        </>
      )}
    </div>
  )
}

export const controllerLabel = (id: string) =>
  id === 'graceful' ? 'Graceful' : id === 'nmpc' ? 'NMPC' : id.toUpperCase()

export function plannerLabel(planner: string, model: string, controller?: string) {
  if (planner === 'navfn') return 'NavFn'
  if (planner === 'smac2d') return 'Smac 2D'
  if (planner === 'lattice') {
    if (['mecanum', 'orthogonal_omni'].includes(model)) return 'State Lattice Omni'
    if (model === 'dual_steer') return 'State Lattice'
    return 'State Lattice Diff'
  }
  if (planner === 'smac')
    return controller === 'graceful' || ['differential', 'carter'].includes(model) ? 'Smac Hybrid' : 'Smac 2D'
  return planner
}

export function defaultStrategy(template: Template, model: string): StrategyOption | undefined {
  const entries = template.strategy_catalog?.[model] ?? []
  return entries.find((entry) => entry.default) ?? entries.find((entry) => entry.role === 'recommended') ?? entries[0]
}

export function isPointGoal(d: Draft) {
  return (d.mode ?? 'single') === 'single' && !d.route && (d.single_goal || !d.stops?.length)
}

function pointJobs(source: Draft) {
  const fleet = source.mode === 'fleet' && source.fleet_plan
  if (!fleet || fleet.zones?.length || fleet.supply || fleet.routes?.some(Boolean) || (fleet.auto && fleet.standby)) return
  return fleet
}

export function supportsFleetPrecision(source: Draft) {
  const count = pointJobs(source)?.jobs.length ?? 0
  return count >= 2 && count <= 4
}

// The map compiler and the parameter inspector must use the same isolated job.
export function isolatedJob(source: Draft, index: number): Draft | undefined {
  const fleet = pointJobs(source)
  if (!fleet) return
  const job = fleet.jobs[index]
  if (!job) return
  return {
    ...source, ...fleet.profiles?.[index], mode: 'single', fleet_plan: null,
    hybrid_approach: null, align_before_goal: false, straighten_pivot: false, link_grid_goal: false,
    start: job.slice(0, 3), goal: job.slice(3, 6),
    missing_start: fleet.missing_starts?.includes(index),
    missing_goal: fleet.missing_goals?.includes(index),
    route: null, single_goal: true, stops: [], entry_mm: null,
  }
}

function stationGoal(d: Draft) {
  if ((d.mode ?? 'single') !== 'single' || !d.stops?.length || (d.single_goal && !d.route)) return false
  const tour = d.route && (d.route.ids.length > 1 || d.route.return_home || d.route.cycles > 1)
  return !!(d.entry_mm || tour || d.stops.some(s => !s.goal_center_map && (!d.route || d.route.ids.includes(s.id))))
}

export function navigationStrategies(t: Template, d: Draft, model: string, fleetRadius?: number) {
  if (stationGoal(d) && t.station_strategies?.[model]?.length) return t.station_strategies[model]
  const options = isPointGoal(d) && t.point_strategies?.[model]
  const catalog = options && options.length ? options : (t.strategy_catalog?.[model] ?? [])
  if (d.mode !== 'fleet' || model !== 'differential' || !fleetRadius || fleetRadius > 3) return catalog
  return catalog.map(s => s.controller !== 'graceful' ? s : {
    ...s, nav_tuning: { ...s.nav_tuning, graceful_slowdown_m: Math.max(fleetRadius, s.nav_tuning?.graceful_slowdown_m ?? 0) },
  })
}

function recommendedStrategy(t: Template, d: Draft, model: string) {
  const strategies = navigationStrategies(t, d, model)
  return (stationGoal(d) && strategies.find((s) => s.default)) ||
    (isPointGoal(d) && strategies.find((s) => s.point_default)) || defaultStrategy(t, model)
}

type StrategySample = { passed: number; total: number; detail?: string }
function strategySample(evidence: StrategyOption['evidence'], station: boolean, precision: boolean): StrategySample | undefined {
  if (!evidence) return
  const sample = station
    ? precision && evidence.basis === '六工位连续巡回' ? evidence : undefined
    : evidence[precision ? 'on' : 'off']
  if (sample?.total && sample.passed != null) return { passed: sample.passed, total: sample.total, detail: sample.detail }
}

const compactPresetCount = 3
const presetKey = (s: StrategyOption) => `${s.planner}/${s.controller}`

function PendingGoal({ next, result }: { next: Draft; result: ReturnType<typeof useNavigationPreview> }) {
  const goal = result?.data?.goal
  if (!goal) return <p role="status">{result?.error ?? '正在计算预演停止判据…'}</p>
  const precision = next.mode === 'fleet' ? `全队精停${next.fleet_plan?.precision_stop ? '开启' : '关闭'}` :
    next.precision_stop == null && stationGoal(next) ? '按项目自动决定精停' :
    next.precision_stop ? '精停开启' : '精停关闭'
  return <p>{precision} · 应用后 Nav2 停止判据（底盘参考点）≤ {+(goal.xy_goal_tolerance * 1000).toPrecision(6)} mm / {+(goal.yaw_goal_tolerance * 180 / Math.PI).toFixed(6)}°。
    最终车身中心与航向另验 {pointArrivalText(result?.data?.arrival_mm, result?.data?.arrival_yaw_rad, result?.data?.arrival_profile)}，连续停稳 ≥ 0.5 秒。</p>
}

type StrategyPreview = {
  draft: Draft
  template: Template
  key: string
  title: string
  text: string
  changes: string[]
  action: string
  patch: Partial<Draft>
}

export function NavigationChoices({ draft: d, edit, template: t, precisionSlot, precisionLocked, fleetRadius }: Props & {
  fleetRadius?: number
  precisionSlot?: (node: HTMLDivElement | null) => void
  precisionLocked?: boolean
}) {
  const model = d.model === 'original' ? t.original : d.model
  const lateral = !['differential', 'carter'].includes(model)
  const graceful = d.controller === 'graceful'
  const hybrid = !lateral || graceful
  const strategies = navigationStrategies(t, d, model, fleetRadius)
  const radiusPending = (s: StrategyOption) => d.mode === 'fleet' && model === 'differential' &&
    s.controller === 'graceful' && (fleetRadius == null || fleetRadius > 3)
  const gate = stationGoal(d)
  const pointTask = isPointGoal(d)
  const precision = d.mode === 'fleet' ? !!d.fleet_plan?.precision_stop : d.precision_stop ?? (gate && (!graceful || !!d.entry_mm))
  const stationEntry = gate && precision && (d.precision_stop === true || !!d.entry_mm)
  const showSamples = pointTask || stationEntry
  const siteTour = t.site && stationEntry
  // Sort display rows only. Keep the catalog order for defaults, ties and unmeasured combinations.
  const rows = strategies.map(strategy => ({
    strategy,
    sample: showSamples ? strategySample(strategy.evidence, gate, precision) : undefined,
  })).sort((a, b) => {
    // Old synthetic six-stop scores do not rank the new site preset.
    if (siteTour && !!a.strategy.default !== !!b.strategy.default) return a.strategy.default ? -1 : 1
    if (!a.sample || !b.sample) return Number(!!b.sample) - Number(!!a.sample)
    return b.sample.passed / b.sample.total - a.sample.passed / a.sample.total
  })
  const [expanded, setExpanded] = useState(false)
  const visibleRows = expanded ? rows : rows.slice(0, compactPresetCount)
  // On omni models the smac alias denotes 2D unless Graceful is active.
  const plannerId = (planner: string, controller: string) =>
    lateral && planner === 'smac' && controller !== 'graceful' ? 'smac2d' : planner
  const findStrategy = (planner: string, controller: string) => strategies.find(s =>
    s.controller === controller && plannerId(s.planner, controller) === plannerId(planner, controller))
  const currentPlanner = plannerId(d.planner, d.controller)
  const activeStrategy = findStrategy(d.planner, d.controller)
  const before = d.nav_tuning ?? {}
  const reset = resetApproach(d)
  const resetsPath = Object.keys(reset).length > 0
  const lockedLateral = lateral && !graceful && before.travel_mode === 2
  const [preview, setPreview] = useState<StrategyPreview | null>(null)
  // A confirmation belongs to the exact immutable draft and catalog it was computed from.
  const pending = preview?.draft === d && preview.template === t ? preview : null
  const candidate = useMemo(() => pending ? { ...d, ...pending.patch } : d, [d, pending])
  const checked = useNavigationPreview(candidate, !!pending)
  const pendingRef = useRef<HTMLElement | null>(null)
  useEffect(() => {
    if (pending) pendingRef.current?.scrollIntoView({ block: 'nearest' })
    else if (preview) setPreview(null)
  }, [pending, preview])

  function describe(planner: string, controller: string, tuning: Record<string, number>) {
    const changes: string[] = []
    const nextPlanner = plannerId(planner, controller)
    if (currentPlanner !== nextPlanner) {
      changes.push(`全局规划器  ${plannerLabel(currentPlanner, model, d.controller)} → ${plannerLabel(nextPlanner, model, controller)}`)
    }
    if (controller !== d.controller) changes.push(`局部控制器  ${controllerLabel(d.controller)} → ${controllerLabel(controller)}`)
    for (const key of new Set([...Object.keys(before), ...Object.keys(tuning)])) {
      if (before[key] === tuning[key]) continue
      if (key === 'travel_mode') {
        const modes = ['直道车头向前', '自由全向', '禁止横移']
        changes.push(`行驶方式  ${modes[before[key]] ?? '自动'} → ${modes[tuning[key]] ?? '自动'}`)
      } else {
        changes.push(`${t.nav_fields[key]?.label ?? key}  ${before[key] ?? '自动'} → ${tuning[key] ?? '自动'}`)
      }
    }
    if (resetsPath) changes.push('单点路径处理  开启 → 关闭')
    return changes
  }
  function presetTuning(strategy: StrategyOption) {
    const tuning = strategyTuning(t, d, strategy)
    if (lateral && strategy.controller === 'graceful') tuning.travel_mode = 2
    return tuning
  }
  const matches = activeStrategy && !radiusPending(activeStrategy) && !describe(d.planner, d.controller, presetTuning(activeStrategy)).length
  const baseline = strategyTuning(t, d)
  if (lateral && (graceful || before.travel_mode === 2)) baseline.travel_mode = 2
  const resetChanges = describe(d.planner, d.controller, baseline)
  function restoreCombination() {
    setPreview({
      draft: d, template: t, key: 'combo',
      title: '还原当前组合的参数？',
      text: '清除下列预设和手动覆盖，按车辆和任务重新生成平台默认值。保留规划器、控制器、精停开关、地图、感知、安全及禁止横移限制。可用顶部撤销恢复。',
      changes: resetChanges, action: '确认还原', patch: { ...reset, nav_tuning: baseline },
    })
  }
  function choosePreset(s: StrategyOption) {
    if (!visibleRows.some(row => row.strategy === s)) setExpanded(true)
    const { planner, controller } = s
    const nav_tuning = presetTuning(s)
    const changes = describe(planner, controller, nav_tuning)
    const unlock = lockedLateral && nav_tuning.travel_mode !== 2
    setPreview({
      draft: d, template: t, key: presetKey(s),
      title: unlock ? `解除横移限制并应用「${s.name}」？` : `组合预设「${s.name}」`,
      text: changes.length
        ? (d.mode === 'fleet' && s.controller === 'graceful' && fleetRadius
            ? '减速半径按当前底盘的巡航速度和减速度估算。只修改所选车辆列出的参数，保留全队精停开关。'
            : '只修改草稿中列出的设置，保留到站精停、地图、雷达和安全设置。')
        : '当前规划器、控制器和参数已经与该组合预设一致。',
      changes,
      action: !changes.length ? '' : unlock ? '解除并应用' : '应用组合预设',
      patch: { ...reset, planner, controller, nav_tuning },
    })
  }

  function changeCombination(planner: string, controller: string) {
    if (controller === 'graceful' && !graceful) planner = currentPlanner
    const plannerChanged = plannerId(planner, controller) !== currentPlanner
    const next = findStrategy(planner, controller)
    const inherited = activeStrategy?.nav_tuning ?? {}
    // A manual switch clears carried overrides, but never opts into a new parameter bundle.
    const nav_tuning = strategyTuning(t, d)
    for (const [key, value] of Object.entries(before)) {
      if (siteSetting(t, key) || key === 'travel_mode' || inherited[key] === value) continue
      const owner = t.nav_fields[key]?.owner
      if (owner === d.controller && controller !== d.controller) continue
      if (plannerChanged && (owner === 'hybrid' || owner === 'smac' || owner === 'lattice' || owner === 'navfn')) continue
      if (key.startsWith('terminal_') && controller !== d.controller) continue
      if (plannerChanged && (key === 'path_xy_reserve_m' || key === 'path_yaw_reserve_rad')) continue
      nav_tuning[key] = value
    }
    const unlock = lockedLateral && controller === 'nmpc'
    if (lateral && controller === 'graceful') nav_tuning.travel_mode = 2
    else if (lateral && (graceful || unlock)) nav_tuning.travel_mode = next?.nav_tuning?.travel_mode ?? 0
    else if (before.travel_mode != null) nav_tuning.travel_mode = before.travel_mode

    const patch = { ...reset, controller, planner, nav_tuning }
    // Older drafts do not record provenance. Confirm any value that might be user-entered.
    if (resetsPath || Object.keys(before).some(k => nav_tuning[k] !== before[k])) {
      setPreview({
        draft: d, template: t, key: 'combo',
        title: unlock ? '解除横移限制并切换组合？' : '切换规划与控制组合？',
        text: '保留到站精停、地图、雷达、安全设置和适用的自定义值。切换后可单独应用新组合的参数预设。',
        changes: describe(planner, controller, nav_tuning),
        action: unlock ? '解除并切换' : '切换组合',
        patch,
      })
      return
    }
    apply(patch)
  }

  function apply(patch: Partial<Draft>) {
    setPreview(null)
    edit(patch)
  }
  const inlinePanel = pending && (
    <section ref={pendingRef} className="strategyInlinePanel" role="region" aria-label={pending.title} aria-live="polite">
      <strong>{pending.title}</strong>
      <p>{pending.text}</p>
      <PendingGoal next={candidate} result={checked} />
      {pending.changes.length > 0 && (
        <ul className="strategyInlineChanges">
          {pending.changes.map((row) => <li key={row}>{row}</li>)}
        </ul>
      )}
      <div className="strategyInlineActions">
        {pending.action && (
          <button type="button" className="primary" disabled={precisionLocked || !checked?.data?.goal} onClick={() => apply(pending.patch)}>{pending.action}</button>
        )}
        <button type="button" onClick={() => setPreview(null)}>{pending.action ? '取消' : '收起'}</button>
      </div>
    </section>
  )
  const hasGraceful = strategies.some((s) => s.controller === 'graceful') || graceful || !!t.base_strategies?.[model]
  const hasNmpc = strategies.some((s) => s.controller === 'nmpc') || d.controller === 'nmpc'
  return (
    <>
      <div className="strategySectionTitle"><strong>规划与控制组合</strong>
        <span>{!resetChanges.length ? '平台默认参数' : matches ? '当前组合 · 参数与预设一致' : '当前组合 · 含自定义设置'}</span>
      </div>
      <div className="customCombo">
        <div className="navAlgorithms">
          <label>
            全局规划器
            <select disabled={precisionLocked} value={d.planner} onChange={(e) => changeCombination(e.target.value, d.controller)}>
              <option value="navfn">NavFn</option>
              <option value="lattice">{plannerLabel('lattice', model)}</option>
              {hybrid && <option value="smac">Smac Hybrid</option>}
              <option value={hybrid || d.planner === 'smac2d' ? 'smac2d' : 'smac'}>Smac 2D</option>
            </select>
          </label>
          <label>
            局部控制器
            <select disabled={precisionLocked} value={d.controller} onChange={(e) => changeCombination(d.planner, e.target.value)}>
              <option value="dwb">DWB</option>
              <option value="mppi">MPPI</option>
              {!lateral && <option value="rpp">RPP</option>}
              {hasNmpc && <option value="nmpc">NMPC</option>}
              {hasGraceful && <option value="graceful">Graceful</option>}
            </select>
          </label>
          {precisionSlot && <div className="precisionSlot" ref={precisionSlot} />}
        </div>
        {!!resetChanges.length && <button type="button" disabled={precisionLocked}
          onClick={restoreCombination}>还原当前组合参数</button>}
        {pending?.key === 'combo' && inlinePanel}
        {activeStrategy && !matches && (
          <button type="button" disabled={radiusPending(activeStrategy)} onClick={() => choosePreset(activeStrategy)}>
            查看当前组合的预设差异
          </button>
        )}
        {!graceful && Object.keys(d.nav_tuning ?? {}).some(k => k.startsWith('graceful_')) &&
          <p className="strategyNote" role="status">草稿保留了 Graceful 的参数。切换后，通用到位容差和停稳门槛仍生效。请核对参数清单或重新应用此组合预设。</p>}
        {graceful ? (
          <p className="strategyNote">Graceful 导航只前进和转向。{(d.mode !== 'fleet' || precision) && '平台精停阶段可独立倒车。'}{d.mode !== 'fleet' && d.link_grid_goal ? '平台将检查补线，再按需加密。' : '末段按需加密，保留规划终点。'}</p>
        ) : lateral && (d.nav_tuning?.travel_mode === 2 ? (
          <div className="strategyTravel">
            <p className="strategyNote">本项目保留了旧设置「禁止横移」。导航和靠站都不能侧移，仍可倒车。</p>
            <button type="button" id="strategy-travel_mode"
              onClick={() => setPreview({
                draft: d, template: t, key: 'combo',
                title: '解除旧项目的横移限制？',
                text: '解除后导航和靠站都允许横移，其他导航参数保持不变。',
                changes: ['行驶方式  禁止横移 → 直道车头向前'],
                action: '恢复横移并开启直道车头向前',
                patch: { nav_tuning: { ...before, travel_mode: 0 } },
              })}>
              恢复横移并开启直道车头向前
            </button>
          </div>
        ) : (
          <div className="strategyTravel">
            <label>
              <input type="checkbox" id="strategy-travel_mode" aria-describedby="travel-heading-help"
                checked={!d.nav_tuning?.travel_mode}
                onChange={(e) => apply({ nav_tuning: { ...before, travel_mode: e.currentTarget.checked ? 0 : 1 } })} />
              直道车头向前
            </label>
            <p id="travel-heading-help" className="strategyNote">
              {d.nav_tuning?.travel_mode ? '车头可保持原朝向，沿通道侧行或倒行。' : '在长直道上优先调头正行。'}
              转弯、避障和靠站都可以横移或倒车。
            </p>
          </div>
        ))}
      </div>
      {stationEntry && <p className="strategyNote">
        先检查进出空间，再低速入位。自由点巡回自动切入最多 250 mm，空间不足会缩短或提示冲突。先规划下一段，规划成功才退站。
      </p>}
      {gate && precision && !stationEntry && <p className="strategyNote">
        当前项目沿用旧版工位设置，直接导航至站点。重新开启到站精停可检查切入和退站空间。
      </p>}
      {rows.length > 0 && (
        <div className="strategyPresetBlock">
          {fleetRadius != null && fleetRadius > 3 && <p role="alert">Graceful 的估算减速半径为 {fleetRadius} m，超过 3 m 上限。请降低车辆速度后再应用预设。</p>}
          <div className="strategyPresetHead">
            <strong>{gate ? '工位' : pointTask ? '单点' : '平台'}组合预设</strong>
            <small>{d.mode === 'fleet' ? '仅应用到当前车辆，保留全队精停开关' : '点选比较参数，应用后保留精停开关'}</small>
          </div>
          {showSamples && (
            <p className="strategyPresetLegend">
              {siteTour ? '首项为工位建议组合，其余按历史六站完成数排序。' : gate ? '精停开启 · 按一次巡回完成的站数排序，未执行站计入六站总数。' : `精停${precision ? '开启' : '关闭'} · 按历史四个目标的通过数排序（固定两点、切片两点）。`}
              历史合成场和切片样本仅供对照，不能代表当前地图的成功率。
            </p>
          )}
          {gate && !precision && <p className="strategyPresetLegend">六站巡回样本仅适用于开启精停的工位任务。</p>}
          <div className="strategyPresetList" role="group" aria-label="组合预设">
            {visibleRows.map(({ strategy: s, sample }) => {
              const chosen = activeStrategy === s
              const key = presetKey(s)
              const open = pending?.key === key
              return (
                <div className="strategyPresetRow" key={key}>
                  <button
                    type="button"
                    className={`strategyPresetItem${chosen ? ' is-selected' : ''}`}
                    disabled={radiusPending(s)}
                    aria-pressed={chosen}
                    aria-expanded={open}
                    title={[s.name, !pointTask && s.note, sample?.detail].filter(Boolean).join('\n')}
                    onClick={() => open ? setPreview(null) : choosePreset(s)}
                  >
                    <span className="presetMain">
                      <strong>{s.name}</strong>
                      {siteTour && s.default && <em className="presetTag">工位建议</em>}
                      {chosen && <em className="presetTag">{matches ? '参数一致' : '当前组合'}</em>}
                    </span>
                    {showSamples && (sample ? (
                      <em className="presetEvidence">{gate ? '六站' : '单点'} {sample.passed}/{sample.total}</em>
                    ) : (
                      <em className="presetEvidence is-none">{gate ? '无同参数六站样本' : '暂无单点样本'}</em>
                    ))}
                  </button>
                  {open && sample && <p className="strategyPresetLegend">{sample.detail}</p>}
                  {open && inlinePanel}
                </div>
              )
            })}
          </div>
          {rows.length > compactPresetCount && (
            <button type="button" className="strategyPresetToggle" aria-expanded={expanded}
              onClick={() => {
                if (expanded && rows.slice(compactPresetCount).some(row => presetKey(row.strategy) === pending?.key)) {
                  setPreview(null)
                }
                setExpanded(!expanded)
              }}>
              {expanded ? '收起预设' : `展开全部 ${rows.length} 个预设`}
            </button>
          )}
        </div>
      )}
    </>
  )
}

const VehicleEditor = lazy(() => import('./VehicleEditor'))
export function Assembly(props: Props & { member: boolean }) {
  return (
    <Suspense fallback={<p>载入车辆设计器…</p>}>
      <VehicleEditor
        key={[props.draft.source, props.draft.model, props.draft.vendor?.product].join(':')}
        {...props}
      />
    </Suspense>
  )
}
