import { memo, useLayoutEffect, useRef, useState } from 'react'
import { RotateCcw, Route as RouteIcon, Layers, SlidersHorizontal, Crosshair } from 'lucide-react'
import { NavigationChoices, Numeric, controllerLabel, defaultStrategy, plannerLabel, type Props } from './Workspace'
import { Tuning } from './Tuning'
import NavigationSafety from './NavigationSafety'
import NavigationPreview, { useNavigationPreview } from './NavigationPreview'
import PlanarLab, { chassis } from './PlanarLab'
import NavPresets from './NavPresets'
import PlanarResults from './PlanarResults'
import { confirmAction } from './confirmAction'
import './navigationWorkbench.css'

const safety = '感知与安全',
  presets = '策略预设'
function NavigationWorkbench({
  task,
  memberIndex,
  selectCar,
  projectDraft,
  visible,
  flat,
  toggleFlat,
  ...props
}: Props & {
  projectDraft: Props['draft']
  visible: boolean
  flat: boolean
  toggleFlat: (flat: boolean) => void
  member?: boolean
  memberIndex: number
  selectCar: (index: number) => void
  task: string
}) {
  const { draft: d, template: t, edit } = props
  const desk = useRef<HTMLElement>(null)
  useLayoutEffect(() => {
    const el = desk.current
    if (!visible || !el) return
    // The main toolbar and the workflow steps wrap independently on smaller screens.
    const fit = () =>
      el.style.setProperty('--desk-top', `${Math.ceil(el.getBoundingClientRect().top + window.scrollY)}px`)
    fit()
    const observer = new ResizeObserver(fit)
    el.closest('main')
      ?.querySelectorAll('header, .workspaceHeading')
      .forEach((node) => {
        if (!el.contains(node)) observer.observe(node)
      })
    window.addEventListener('resize', fit)
    return () => {
      observer.disconnect()
      window.removeEventListener('resize', fit)
    }
  }, [visible])
  const model = d.model === 'original' ? t.original : d.model
  const profile = t.profiles?.[model]
  const preview = useNavigationPreview(d)
  const generated = preview?.data
  const catalogStrategy = defaultStrategy(t, model)
  const legacyBase = t.base_strategies?.[model]
  const base = catalogStrategy
    ? {
        planner: catalogStrategy.planner,
        controller: catalogStrategy.controller,
        nav_tuning: catalogStrategy.nav_tuning ?? {},
        name: catalogStrategy.name,
      }
    : legacyBase
      ? {
          ...legacyBase,
          name: `${plannerLabel(legacyBase.planner, model, legacyBase.controller)} + ${controllerLabel(legacyBase.controller)}`,
        }
      : undefined
  const [scope, setScope] = useState<'fleet' | 'one'>('fleet')
  const [page, select] = useState('局部控制')
  const [runSlot, setRunSlot] = useState<HTMLElement | null>(null)
  const [query, search] = useState('')
  const values = d.nav_tuning ?? {}
  const straight = model === 'differential' && d.controller === 'rpp' && d.planner === 'navfn'
  const experiments = straight ? [t.native_rpp_straight, t.native_rpp_turn] : [t.native_target]
  const set = (key: string, n: number) => edit({ nav_tuning: { ...values, [key]: n } })
  function clear(key: string) {
    const next = { ...values }
    delete next[key]
    if (key === 'rpp_min_m' && next.rpp_max_m < Number(profile?.rpp_min_m)) delete next.rpp_max_m
    if (key === 'rpp_max_m' && next.rpp_min_m > Number(profile?.rpp_max_m)) delete next.rpp_min_m
    edit({ nav_tuning: next })
  }
  const planner = plannerLabel(d.planner, model, d.controller)
  const isBase =
    !!base &&
    d.planner === base.planner &&
    d.controller === base.controller &&
    Object.keys(values).length === Object.keys(base.nav_tuning ?? {}).length &&
    Object.entries(base.nav_tuning ?? {}).every(([k, v]) => values[k] === v)
  async function applyBase() {
    if (!base || isBase) return
    const accepted = await confirmAction(
      '应用推荐组合？',
      `将${props.member ? `车 ${memberIndex + 1} ` : '当前车辆'}的策略改为 ${base.name}，替换原有导航参数（含感知与安全覆盖）。保留车辆、起终点和项目净距。${base.controller === 'graceful' ? '仅用于二维单车点到点预演。' : ''}`,
      '应用组合',
    )
    if (!accepted) return
    edit({ planner: base.planner, controller: base.controller, nav_tuning: { ...base.nav_tuning } })
    if (base.controller === 'graceful') setScope('one')
    select('局部控制')
    search('')
  }
  const hybrid = planner === 'Smac Hybrid'
  const family = d.planner === 'smac2d' ? 'smac' : d.planner
  const fixed = values.rpp_lookahead_m !== undefined
  const groups = [
    '全局规划',
    '局部控制',
    '到达与停车',
    '精确对接',
    ...(['rpp', 'graceful'].includes(d.controller) ? [] : ['轨迹评分']),
  ]
  const follow = generated?.controllers.FollowPath
  const terminalRequested = Boolean(values.terminal_range_m)
  const terminalRange = typeof follow?.terminal_range === 'number' ? follow.terminal_range : undefined
  const terminalOn = generated
    ? typeof terminalRange === 'number' && terminalRange > 0
    : terminalRequested
  const terminalMismatch = !!generated && terminalRequested && !terminalOn
  const dockingPlan = d.controller === 'nmpc'
    ? {
        title: 'NMPC 舵轮控制',
        plugin: 'mrp_terminal::NmpcController',
        note: '采样非线性 MPC · 舵角/转向速率约束 · 末段位姿精调',
      }
    : ['mecanum', 'orthogonal_omni', 'dual_steer'].includes(model)
      ? {
          title: '三轴位姿 PD',
          plugin: 'mrp_terminal::OmniController',
          note: '全向三轴联动 · 低速位姿收敛与精停',
        }
      : {
          title: '非线性位姿控制',
          plugin: 'mrp_terminal::Controller',
          note: '差速末段跟踪 · 低增益位姿收敛',
        }
  const docking = terminalOn
    ? dockingPlan
    : {
        title: terminalMismatch ? '末段参数未生效' : '原生 Nav2 控制器',
        plugin: generated?.controllers.FollowPath.plugin ?? 'nav2',
        note: terminalMismatch ? '当前生成值未启用连续控制插件' : '未启用精确对接',
      }
  const current = page === '轨迹评分' && !groups.includes(page) ? '局部控制' : page
  const lattice = family === 'lattice'
  const fields = Object.entries(t.nav_fields).map(
    ([key, f]) => [key, key.startsWith('terminal_') ? { ...f, group: '精确对接' } : f] as const,
  )
  const rows = fields.filter(([key, f]) => {
    if (!groups.includes(f.group)) return false
    const ownerAllowed =
      !f.owner ||
      f.owner === d.controller ||
      f.owner === family ||
      (f.owner === 'hybrid' && hybrid) ||
      (lattice && f.owner === 'smac') ||
      (d.controller === 'nmpc' && f.owner === 'mppi')
    if (!ownerAllowed) return false
    if (lattice && f.owner === 'hybrid' && !['reverse_penalty', 'smac_non_straight'].includes(key)) return false
    if (['vy_samples', 'mppi_vy_std'].includes(key) && (!profile?.lateral || values.travel_mode === 2))
      return false
    if (values.hybrid_forward && key === 'reverse_penalty') return false
    if (!values.goal_stopped && ['goal_linear_mps', 'goal_angular_rps'].includes(key)) return false
    if (fixed && ['rpp_min_m', 'rpp_max_m', 'rpp_time_s'].includes(key)) return false
    return true
  })
  const needle = query.trim().toLowerCase()
  const matches = rows.filter(([k, f]) =>
    needle ? `${k} ${f.label} ${f.group} ${f.binding}`.toLowerCase().includes(needle) : f.group === current,
  )
  return (
    <section ref={desk} className="navStudio projectNavigation" aria-labelledby="navTitle">
      <header>
        <div className="navHeadMain">
          <span className="navHeadIcon">
            <RouteIcon />
          </span>
          <div>
            <h2 id="navTitle">
              {t.name} · {task}
            </h2>
          </div>
        </div>
        <div className="navHeadTools">
          <div className="navRunSlot" ref={setRunSlot} />
        </div>
      </header>
      <div className="navLayout unifiedNav">
        <section className="navEditor runCanvas" aria-label="项目地图与运行">
          <PlanarLab
            {...props}
            draft={projectDraft}
            projectMode
            visible={visible}
            flat={flat}
            toggleFlat={toggleFlat}
            runSlot={runSlot}
            memberIndex={memberIndex}
            scope={scope}
            setScope={setScope}
            previewResult={preview}
            configPanel={
              <NavigationPreview
                result={preview}
                clear={clear}
                onOpenTerminal={() => {
                  select('精确对接')
                  search('')
                }}
              />
            }
          />
        </section>
        <aside key={memberIndex} className="navEditor strategyInspector" aria-label="导航策略编辑">
          <div className="strategyHeading">
            <strong>
              <SlidersHorizontal size={16} />
              当前策略
            </strong>
            {props.member && projectDraft.fleet_plan ? (
              <select
                aria-label="配置车辆"
                value={memberIndex}
                onChange={(e) => {
                  selectCar(+e.target.value)
                  search('')
                }}
              >
                {projectDraft.fleet_plan.jobs.map((_, i) => {
                  const name = projectDraft.fleet_plan?.profiles?.[i]?.model ?? projectDraft.model
                  return (
                    <option key={i} value={i}>
                      车 {i + 1} · {chassis[name] ?? name}
                    </option>
                  )
                })}
              </select>
            ) : (
              <span>{chassis[model] ?? model}</span>
            )}
          </div>
          {base && (
            <div className="basicStrategy">
              <Layers size={18} />
              <div>
                <strong>车型推荐组合</strong>
                <span>{base.name}</span>
              </div>
              <button type="button" onClick={applyBase} disabled={isBase}>
                {isBase ? '已应用' : '应用推荐'}
              </button>
            </div>
          )}
          <NavigationChoices
            {...props}
            edit={(patch) => {
              if (patch.controller === 'graceful') setScope('one')
              edit(patch)
            }}
          />
          <div className={`terminalCard${terminalOn ? ' is-on' : ''}${terminalMismatch ? ' is-off' : ''}`}>
            <div className="terminalCardHead">
              <span className="terminalCardIcon">
                <Crosshair size={15} />
              </span>
              <div>
                <strong>精确对接 · {docking.title}</strong>
                <small>{docking.plugin}</small>
              </div>
              <em>{terminalOn ? '本次预演已启用' : terminalMismatch ? '参数未生效' : '未启用'}</em>
            </div>
            <p>
              {terminalMismatch
                ? '当前组合生成的是原生 Nav2 控制器，terminal_* 参数不会生效；可在“精确对接”页还原，或应用推荐组合。'
                : terminalOn
                  ? `${docking.note}${terminalRange ? ` · ${Number(terminalRange.toFixed(2))} m 内接管` : ''}`
                  : terminalMismatch
                    ? '当前生成值仍由原生 Nav2 到达；请移除未生效参数，或应用带精确对接的推荐组合。'
                    : '到站精停关闭或未配置接管距离时，由原生 Nav2 完成到达。'}
            </p>
            <div className="terminalCardFacts">
              <span>
                <b>接管距离</b>
                {terminalRange !== undefined ? `${Number(terminalRange.toFixed(2))} m` : '—'}
              </span>
              <span>
                <b>横向通道</b>
                {follow?.terminal_lateral ? '三轴联动' : '纵向跟踪'}
              </span>
              {d.controller === 'nmpc' && follow?.terminal_nmpc_lookahead !== undefined && (
                <span>
                  <b>NMPC</b>
                  前视 {Number(follow.terminal_nmpc_lookahead)} m ·{' '}
                  {follow.terminal_nmpc_horizon ?? 30} 步
                </span>
              )}
            </div>
            <button
              type="button"
              className="terminalCardLink"
              onClick={() => {
                select('精确对接')
                search('')
              }}
            >
              查看精确对接参数 →
            </button>
          </div>
          <section className="navParams" aria-label="策略参数">
            <div className="paramHeading">
              <strong>策略参数</strong>
              <span>{Object.keys(values).length} 项已设置</span>
            </div>
            <div className="navGroupTabs" role="tablist" aria-label="参数分组">
              {['运动约束', ...groups, safety, presets].map((g) => (
                <button
                  key={g}
                  type="button"
                  role="tab"
                  aria-selected={current === g}
                  className={current === g ? 'on' : ''}
                  onClick={() => {
                    select(g)
                    search('')
                  }}
                >
                  {g}
                </button>
              ))}
            </div>
            {groups.includes(current) && (
              <input
                type="search"
                aria-label="搜索规划与控制参数"
                placeholder="搜索名称、参数键或 ROS 路径"
                value={query}
                onChange={(e) => search(e.target.value)}
              />
            )}
            {current === '运动约束' ? (
              <>
                <Tuning {...props} />
              </>
            ) : !needle && current === safety ? (
              <NavigationSafety {...props} />
            ) : !needle && current === presets ? (
              <>
                <NavPresets {...props} />
                {!props.member && (d.mode ?? 'single') === 'single' && (
                  <details>
                    <summary>导入历史对照结果</summary>
                    <PlanarResults {...props} />
                  </details>
                )}
              </>
            ) : (
              <>
                <div className="navCategoryHead">
                  {needle && <h3>搜索结果 · {matches.length}</h3>}
                  {current === '到达与停车' && d.controller !== 'graceful' && !needle && (
                    <>
                      <p className="navCategoryNote">
                        导航到达与到站精停统一按当前最终位置容差核对；是否执行精停可在预演运行栏切换。
                      </p>
                      {experiments.map(
                        (native, index) =>
                          native && (
                            <button
                              key={index}
                              type="button"
                              onClick={async () => {
                                const updated = { ...values, ...native }
                                const reset =
                                  straight && !index
                                    ? Object.keys(t.native_rpp_turn).filter(
                                        (k) => !(k in native) && k in values,
                                      )
                                    : []
                                reset.forEach((k) => delete updated[k])
                                const changes = Object.entries(native)
                                  .map(([k, v]) => `${t.nav_fields[k].label}：${v} ${t.nav_fields[k].unit}`)
                                  .join('；')
                                if (
                                  await confirmAction(
                                    '应用原生 Nav2 严格目标？',
                                    `${changes}。${index ? '转弯实验：100 Hz 控制，二维理想反馈 200 Hz，参考点与航向分配位置预算，不保证达标。' : '仅作对照，不保证收敛。'}${reset.length ? `还原转弯参数：${reset.join('、')}。` : ''}切换为原生 Nav2 目标判据；连续控制插件仅保留在推荐组合中。`,
                                    '应用参数',
                                  )
                                )
                                  edit({ nav_tuning: updated })
                              }}
                            >
                              {index
                                ? '原生 RPP 转弯实验'
                                : straight
                                  ? '原生 RPP 直线对照'
                                  : '原生 Nav2 目标'}{' '}
                              · 0.01 mm / 0.01°
                            </button>
                          ),
                      )}
                    </>
                  )}
                </div>
                {current === '精确对接' && !needle && (
                  <div className={`terminalPanel${terminalOn ? ' is-on' : ''}`}>
                    <div className="terminalPanelHead">
                      <span>
                        <Crosshair size={15} />
                      </span>
                      <div>
                        <strong>{docking.title}</strong>
                        <small>{docking.plugin}</small>
                      </div>
                      <em>{terminalOn ? '预演已启用' : terminalMismatch ? '参数未生效' : '未启用'}</em>
                    </div>
                    <p>
                      {terminalMismatch
                        ? '当前生成的 FollowPath 为原生控制器，terminal_* 参数被保留但不会生效。恢复各项默认值，或返回上方策略组合切换推荐配置。'
                        : d.controller === 'nmpc'
                          ? '双舵轮由 State Lattice 提供全局路径，NMPC 在舵角与转向速率约束下滚动优化；进入末段后切换位姿精调，并发布两轮舵角/轮速目标。'
                          : terminalOn
                            ? '到达接管距离后由连续控制插件接管，按低速位姿收敛完成最终对正；下方参数随当前项目草稿保存。'
                            : `设置接管距离 > 0 后将启用${dockingPlan.title}：${dockingPlan.note}。当前未启用时由原生 Nav2 控制器完成到达。`}
                    </p>
                    {d.controller === 'nmpc' && terminalOn && (
                      <dl>
                        <div>
                          <dt>预测时域</dt>
                          <dd>
                            {follow?.terminal_nmpc_horizon ?? 30} 步 ×{' '}
                            {follow?.terminal_nmpc_dt ?? 0.05} s
                          </dd>
                        </div>
                        <div>
                          <dt>采样 / 迭代</dt>
                          <dd>
                            {follow?.terminal_nmpc_samples ?? 96} 个样本 ·{' '}
                            {follow?.terminal_nmpc_iterations ?? 2} 轮 CEM
                          </dd>
                        </div>
                        <div>
                          <dt>前视 / 精调切换</dt>
                          <dd>
                            {follow?.terminal_nmpc_lookahead ?? 0.45} m /{' '}
                            {follow?.terminal_fine_switch ?? 0.25} m
                          </dd>
                        </div>
                        <div>
                          <dt>舵轮限幅</dt>
                          <dd>±105° · 速率 90°/s · 轮速 18 rad/s</dd>
                        </div>
                      </dl>
                    )}
                  </div>
                )}
                {!profile ? (
                  <p role="alert">缺少车型参数，请重新加载项目。</p>
                ) : (
                  <table>
                    <tbody>
                      {matches.map(([key, f]) => {
                        const defaultKey =
                          key === 'tolerance'
                            ? (planner === 'Smac 2D' ? 'smac2d' : d.planner) + '_tolerance'
                            : key === 'max_planning_time' && d.planner === 'smac2d'
                              ? 'smac2d_max_planning_time'
                              : key
                        const change = generated?.review.changes.find((c) => c.key === key)
                        const hybridDefaults = hybrid ? t.profiles?.differential : undefined
                        const initial = Number(
                          (f.owner === 'hybrid' ||
                          ['tolerance', 'max_planning_time'].includes(key)
                            ? hybridDefaults?.[defaultKey]
                            : undefined) ?? profile[defaultKey],
                        )
                        const bounds: [number, number] = [...f.bounds]
                        if (key === 'rpp_min_m') bounds[1] = values.rpp_max_m ?? Number(profile.rpp_max_m)
                        if (key === 'rpp_max_m') bounds[0] = values.rpp_min_m ?? Number(profile.rpp_min_m)
                        const mode = key === 'rpp_lookahead_m'
                        const choices =
                          key === 'hybrid_forward'
                            ? ['前进与倒车 · Reeds-Shepp', '仅前进 · Dubins']
                            : key === 'goal_stopped'
                              ? ['位置与朝向', '位置、朝向与速度']
                              : key === 'use_astar'
                                ? ['Dijkstra', 'A*']
                                : key === 'navfn_final_heading'
                                  ? ['目标朝向', '末段切线']
                                  : null
                        const id = 'strategy-' + key
                        const label =
                          (key === 'vy_samples' || key === 'mppi_vy_std') && !values.travel_mode
                            ? '机动时' + f.label
                            : f.label
                        return (
                          <tr
                            key={key}
                            data-edited={key in values}
                            data-compact={(!choices && !mode) || undefined}
                          >
                            <th scope="row">
                              <label htmlFor={mode ? id + '-mode' : id}>{mode ? '前视方式' : label}</label>
                              {(key.startsWith('terminal_') ||
                                [
                                  'travel_mode',
                                  'hybrid_forward',
                                  'goal_stopped',
                                  'dwb_forward_ratio',
                                  'rpp_center_budget',
                                  'rpp_control_hz',
                                  'navfn_final_heading',
                                  'window_m',
                                  'mark_range_m',
                                  'clear_range_m',
                                ].includes(key)) && (
                                <em
                                  className="paramTag"
                                  title={
                                    key.startsWith('terminal_')
                                      ? 'mrp_terminal 平台扩展参数，由连续末段控制插件消费，不是 Nav2 官方原生参数'
                                      : '平台生成器封装或映射参数，不是 Nav2 官方原生参数名'
                                  }
                                >
                                  平台扩展
                                </em>
                              )}
                              {change && (
                                <small>
                                  生成值 {change.actual} · {change.reason}
                                </small>
                              )}
                              <details className="navHelp">
                                <summary>默认 {choices ? choices[initial] : `${initial} ${f.unit}`}</summary>
                                <p>
                                  {key} · {f.source}
                                  {f.sweep ? ' · 可扫描' : ''}
                                </p>
                                {!choices && (
                                  <p>
                                    范围 {bounds.join('–')} {f.unit}
                                    {f.step === 2 ? ' · 偶数' : f.step === 1 ? ' · 整数' : ''}
                                  </p>
                                )}
                                <p>{f.effect}</p>
                                <code>{f.binding}</code>
                                {f.binding.includes('FollowPath') &&
                                  profile.lateral &&
                                  !values.travel_mode && (
                                    <p>机动插件另见 Maneuver，横移参数以机动配置为准。</p>
                                  )}
                              </details>
                            </th>
                            <td>
                              {mode && (
                                <select
                                  id={id + '-mode'}
                                  value={fixed ? 'fixed' : 'auto'}
                                  onChange={(e) =>
                                    e.target.value === 'auto' ? clear(key) : set(key, initial)
                                  }
                                >
                                  <option value="auto">随速度</option>
                                  <option value="fixed">固定距离</option>
                                </select>
                              )}
                              {choices ? (
                                <select
                                  id={id}
                                  value={values[key] ?? initial}
                                  onChange={(e) => set(key, +e.target.value)}
                                >
                                  <option value={0}>{choices[0]}</option>
                                  <option value={1}>{choices[1]}</option>
                                </select>
                              ) : (
                                (!mode || fixed) && (
                                  <div className="navValue">
                                    <Numeric
                                      inputId={id}
                                      label={label}
                                      bounds={bounds}
                                      step={f.step}
                                      digits={key === 'goal_yaw_rad' || f.step < 0.00001 ? 10 : undefined}
                                      value={values[key] ?? initial}
                                      set={(n) => set(key, n)}
                                    />
                                    <span>{f.unit}</span>
                                  </div>
                                )
                              )}
                            </td>
                            <td>
                              <button
                                type="button"
                                className="navRowReset"
                                aria-label={'恢复默认：' + label}
                                disabled={!(key in values)}
                                onClick={() => clear(key)}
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
                )}
                {!matches.length && <p>当前策略没有匹配项。请检查选择的算法或切换模块。</p>}
                {d.controller === 'rpp' && current === '局部控制' && (
                  <p>
                    随速度：按纵向速率 × 前视时间计算，受最小和最大距离限制。还原固定距离将恢复随速度模式。
                  </p>
                )}
              </>
            )}
            <button
              className="navRestoreAll"
              disabled={!Object.keys(values).length}
              onClick={async () => {
                if (
                  await confirmAction(
                    '还原导航参数？',
                    '将清除导航参数覆盖，包括感知与安全设置。保留运动限制、算法选择和预设。',
                    '还原',
                    true,
                  )
                )
                  edit({ nav_tuning: {} })
              }}
            >
              <RotateCcw />
              <span>还原导航参数</span>
            </button>
          </section>
        </aside>
      </div>
    </section>
  )
}

// Pause once on hide, then leave the cached canvas untouched until the next visit.
export default memo(NavigationWorkbench, (prev, next) => !prev.visible && !next.visible)
