import { lazy, Suspense, useState } from 'react'
import { Box } from 'lucide-react'
import { standardSize, models, type Draft, type StrategyOption, type Template } from './api'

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
    const strategy = defaultStrategy(t, resolved)
    edit({
      model,
      ...(d.robot_plan?.physical ? { robot_plan: { ...d.robot_plan, joints: {} } } : {}),
      structure: null,
      vendor: null,
      motion: {},
      nav_tuning: strategy?.nav_tuning ? { ...strategy.nav_tuning } : {},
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

const strategyRoleLabel: Record<StrategyOption['role'], string> = {
  recommended: '推荐',
  baseline: '基准',
  alternative: '可选',
  experimental: '实验',
}

export function NavigationChoices({ draft: d, edit, template: t }: Props) {
  const model = d.model === 'original' ? t.original : d.model
  const lateral = !['differential', 'carter'].includes(model)
  const graceful = d.controller === 'graceful'
  const hybrid = !lateral || graceful
  const strategies = t.strategy_catalog?.[model] ?? []
  const samePlanner = (planner: string) =>
    planner === d.planner ||
    (lateral &&
      ((planner === 'smac' && d.planner === 'smac2d') || (planner === 'smac2d' && d.planner === 'smac')))
  const activeStrategy = strategies.find((s) => s.controller === d.controller && samePlanner(s.planner))
  function applyStrategy(s: StrategyOption) {
    // A strategy card is a complete preset: do not keep stale tuning from the previous controller.
    const nav_tuning = { ...(s.nav_tuning ?? {}) }
    if (s.controller === 'graceful' && lateral) nav_tuning.travel_mode = 2
    edit({ planner: s.planner, controller: s.controller, nav_tuning })
  }
  function changeController(controller: string) {
    const nav_tuning = { ...d.nav_tuning }
    if (controller === 'graceful' && lateral) nav_tuning.travel_mode = 2
    // Graceful on a holonomic chassis uses the Smac Hybrid experimental preset.
    const planner = lateral && controller === 'graceful' && d.planner === 'smac2d' ? 'smac' : d.planner
    edit({ controller, planner, nav_tuning })
  }
  const hasGraceful = strategies.some((s) => s.controller === 'graceful') || graceful || !!t.base_strategies?.[model]
  const hasNmpc = strategies.some((s) => s.controller === 'nmpc') || d.controller === 'nmpc'
  return (
    <>
      {strategies.length > 0 && (
        <div className="strategyCombos" role="group" aria-label="车型控制组合">
          <div className="strategyCombosHead">
            <b>车型控制组合</b>
            <span>
              {activeStrategy
                ? activeStrategy.name
                : `自定义 · ${plannerLabel(d.planner, model, d.controller)} + ${controllerLabel(d.controller)}`}
            </span>
          </div>
          <div className="strategyComboGrid">
            {strategies.map((s) => {
              const active = activeStrategy === s
              return (
                <button
                  key={`${s.planner}-${s.controller}`}
                  type="button"
                  className={`strategyCombo${active ? ' selected' : ''}`}
                  aria-pressed={active}
                  data-role={s.role}
                  title={s.note}
                  onClick={() => applyStrategy(s)}
                >
                  <span className="strategyComboTop">
                    <b>{s.name}</b>
                    <em>{strategyRoleLabel[s.role] ?? s.role}</em>
                  </span>
                  <small>{s.note}</small>
                  {s.docking && <small>精确对接：{s.docking}</small>}
                </button>
              )
            })}
          </div>
        </div>
      )}
      <div className="navAlgorithms">
        <label>
          全局规划器
          <select value={d.planner} onChange={(e) => edit({ planner: e.target.value })}>
            <option value="navfn">NavFn</option>
            <option value="lattice">{plannerLabel('lattice', model)}</option>
            {hybrid && <option value="smac">Smac Hybrid</option>}
            <option value={hybrid || d.planner === 'smac2d' ? 'smac2d' : 'smac'}>Smac 2D</option>
          </select>
        </label>
        <label>
          局部控制器
          <select value={d.controller} onChange={(e) => changeController(e.target.value)}>
            <option value="dwb">DWB</option>
            <option value="mppi">MPPI</option>
            {!lateral && <option value="rpp">RPP</option>}
            {hasNmpc && <option value="nmpc">NMPC</option>}
            {hasGraceful && <option value="graceful">Graceful</option>}
          </select>
        </label>
      </div>
      {graceful ? (
        <p className="strategyNote">Graceful 仅用于二维单车点到点，不横移。路径末段按需补点，不修改终点。</p>
      ) : (
        lateral && (
          <label>
            行驶策略
            <select
              value={d.nav_tuning?.travel_mode ?? 0}
              onChange={(e) => edit({ nav_tuning: { ...d.nav_tuning, travel_mode: +e.target.value } })}
            >
              <option value={0}>直行优先 · 正式运行自动切换</option>
              <option value={1}>自由全向 · 允许横移</option>
              <option value={2}>全程禁止横移</option>
            </select>
          </label>
        )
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
