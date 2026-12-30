import { memo, useCallback, useLayoutEffect, useMemo, useRef, useState } from 'react'
import { RotateCcw, Route as RouteIcon, SlidersHorizontal, Crosshair, PanelRightClose, PanelRightOpen, ListChecks, FlaskConical, Waypoints } from 'lucide-react'
import { isolatedJob, isPointGoal, NavigationChoices, navigationStrategies, Numeric, plannerLabel, controllerLabel, supportsFleetPrecision, type Props } from './Workspace'
import { pointArrivalText } from './api'
import { Tuning } from './Tuning'
import NavigationSafety from './NavigationSafety'
import { NavigationInventory, TurningInfo } from './NavigationInventory'
import { NavigationTuning } from './NavigationTuning'
import NavigationPreview, { useNavigationPreview } from './NavigationPreview'
import FleetTour from './FleetTour'
import PlanarLab, { chassis } from './PlanarLab'
import NavPresets from './NavPresets'
import PlanarResults from './PlanarResults'
import './navigationWorkbench.css'

// Opening a parameter group must not rebuild the live map and historical evidence.
const Rehearsal = memo(PlanarLab)
const Inventory = memo(NavigationInventory)
const safety = '感知与安全',
  presets = '参数方案库'
function NavigationWorkbench({
  task,
  memberIndex,
  selectCar,
  projectDraft,
  editProject,
  visible,
  flat,
  toggleFlat,
  ...props
}: Props & {
  projectDraft: Props['draft']
  editProject: Props['edit']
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
  const [scope, setScope] = useState<'fleet' | 'one'>('fleet')
  const isolated = useMemo(() => scope === 'one' ? isolatedJob(projectDraft, memberIndex) : undefined,
    [scope, projectDraft, memberIndex])
  const touring = t.site && projectDraft.mode === 'fleet' &&
    (projectDraft.fleet_plan?.supply || projectDraft.fleet_plan?.routes?.some(Boolean))
  const preview = useNavigationPreview(isolated ?? d)
  const generated = preview?.data
  const canCorridor = isPointGoal(d) && model === 'differential' && d.planner === 'smac' && d.controller === 'graceful'
  const canAlign = isPointGoal(d) && d.planner === 'navfn' && (d.controller === 'graceful' ||
    (d.model === 'differential' && ['mppi', 'dwb'].includes(d.controller)))
  const canLink = generated?.arrival_profile === 'point-1mm-v2' &&
    generated.planner.plugin === 'nav2_smac_planner::SmacPlanner2D'
  const [page, select] = useState('局部控制')
  const [strategy, showStrategy] = useState(true)
  const [keepInventory, retainInventory] = useState(false)
  const [inspector, showInspector] = useState(true)
  const body = useRef<HTMLDivElement>(null)
  const openPage = useCallback((group: string) => {
    showInspector(true)
    showStrategy(group === '行驶策略')
    if (group === '参数清单') retainInventory(true)
    if (group !== '行驶策略') select(group)
    search('')
  }, [])
  const showParameter = useCallback((key: string) => {
    const group = key.startsWith('terminal_') ? '精确对接' : t.nav_fields[key].group
    const security = ['局部代价地图', '雷达观测', '全局代价地图', '运动安全'].includes(group)
    openPage(security && group !== '局部代价地图' ? safety : key === 'travel_mode' ? '行驶策略' : group)
    search(security || key === 'travel_mode' ? '' : key)
    const id = (security ? 'safety-' : 'strategy-') + key + (key === 'rpp_lookahead_m' ? '-mode' : '')
    requestAnimationFrame(() => desk.current?.querySelector<HTMLElement>('#' + id)?.focus())
  }, [openPage, t.nav_fields])
  const section = strategy ? '行驶策略' : ['参数清单', '自动调参'].includes(page) ? page : '参数设置'
  useLayoutEffect(() => {
    if (body.current) body.current.scrollTop = 0
  }, [section, page, memberIndex])
  const [runSlot, setRunSlot] = useState<HTMLElement | null>(null)
  const [precisionSlot, setPrecisionSlot] = useState<HTMLDivElement | null>(null)
  const [precisionLocked, setPrecisionLocked] = useState(true)
  const [query, search] = useState('')
  const [prompt, setInlinePrompt] = useState<{
    draft: Props['draft']
    slot: string
    title: string
    text: string
    action: string
    apply: () => void
  } | null>(null)
  const inlinePrompt = prompt?.draft === d ? prompt : null
  const values = d.nav_tuning ?? {}
  const mapResolution = typeof generated?.costmaps?.global?.resolution === 'number'
    ? generated.costmaps.global.resolution : undefined
  const shownValues = Object.entries(values).filter(([key, value]) =>
    !(key === 'local_resolution_m' && mapResolution !== undefined && value === mapResolution))
  const effective = useMemo(() => generated?.planar_overrides
    ? { ...values, ...generated.planar_overrides } : values, [values, generated?.planar_overrides])
  const preset = navigationStrategies(t, d, model, generated?.fleet_graceful_slowdown_m).find(s =>
    s.controller === d.controller && plannerLabel(s.planner, model, s.controller) === plannerLabel(d.planner, model, d.controller))
  const straight = model === 'differential' && d.controller === 'rpp' && d.planner === 'navfn'
  const experiments = straight ? [t.native_rpp_straight, t.native_rpp_turn] : [t.native_target]
  const set = (key: string, n: number) => edit({ nav_tuning: { ...values, [key]: n } })
  const clear = useCallback((key: string) => {
    const next = { ...values }
    delete next[key]
    if (key === 'rpp_min_m' && next.rpp_max_m < Number(profile?.rpp_min_m)) delete next.rpp_max_m
    if (key === 'rpp_max_m' && next.rpp_min_m > Number(profile?.rpp_max_m)) delete next.rpp_min_m
    edit({ nav_tuning: next })
  }, [values, profile, edit])
  const configPanel = useMemo(() => (
    <NavigationPreview result={preview} clear={clear} onOpenTerminal={() => openPage('精确对接')} />
  ), [preview, clear, openPage])
  const planner = plannerLabel(d.planner, model, d.controller)
  const hybrid = planner === 'Smac Hybrid'
  const family = d.planner === 'smac2d' ? 'smac' : d.planner
  const scaledKeys = ['rpp_time_s', 'rpp_min_m', 'rpp_max_m']
  const fixed = values.rpp_lookahead_m !== undefined || !scaledKeys.some(key => key in values)
  function setLookaheadMode(scaled: boolean, distance: number) {
    const next = { ...values }
    if (scaled) {
      delete next.rpp_lookahead_m
      next.rpp_time_s ??= Number(profile?.rpp_time_s)
    } else {
      for (const key of scaledKeys) delete next[key]
      next.rpp_lookahead_m = distance
    }
    edit({ nav_tuning: next })
  }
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
  const nmpc = follow ? follow.plugin === 'mrp_terminal::NmpcController' : d.controller === 'nmpc'
  const cruiseFirst = nmpc && follow?.terminal_cruise_first === true
  const dockingPlan = nmpc
    ? {
        title: '自研 NMPC 舵轮控制',
        plugin: 'mrp_terminal::NmpcController',
        note: '采样非线性 MPC · 舵角/转向速率约束 · 末段位姿精调',
      }
    : ['mecanum', 'orthogonal_omni', 'dual_steer'].includes(model)
      ? {
          title: follow?.terminal_damping ? '自研三轴位姿 PD' : '自研三轴位姿 P',
          plugin: 'mrp_terminal::OmniController',
          note: '全向三轴联动 · 低速位姿收敛与精停',
        }
      : {
          title: '自研非线性位姿控制',
          plugin: 'mrp_terminal::Controller',
          note: '差速末段跟踪 · 低增益位姿收敛',
        }
  const docking = terminalOn
    ? dockingPlan
    : {
        title: '末段参数未生效',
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
    if (['mppi_axis_weight', 'dwb_axis_scale'].includes(key) && (!profile?.lateral || !!values.travel_mode)) return false
    const ownerAllowed =
      !f.owner ||
      f.owner === d.controller ||
      f.owner === family ||
      (f.owner === 'hybrid' && (hybrid || (lattice && ['reverse_penalty', 'smac_non_straight'].includes(key)))) ||
      (lattice && f.owner === 'smac') ||
      (d.controller === 'nmpc' && f.owner === 'mppi')
    if (!ownerAllowed) return false
    if (nmpc && ['terminal_position_gain', 'terminal_heading_gain', 'terminal_lateral_gain', 'terminal_lateral_speed'].includes(key)) return false
    if (key === 'terminal_damping' && !['mecanum', 'orthogonal_omni'].includes(model)) return false
    if (['nmpc', 'graceful'].includes(d.controller) && key === 'terminal_range_m') return false
    if ((key.startsWith('terminal_nmpc_') || key === 'terminal_fine_switch') && !nmpc) return false
    if (key.startsWith('terminal_lateral_') && !['mecanum', 'orthogonal_omni'].includes(model)) return false
    if (['vy_samples', 'mppi_vy_std'].includes(key) && (!profile?.lateral || values.travel_mode === 2))
      return false
    if (key === 'reverse_penalty' && ((hybrid && values.hybrid_forward) ||
      (lattice && (d.controller === 'graceful' || planner === 'State Lattice Omni')))) return false
    if (values.goal_stopped === 0 && ['goal_linear_mps', 'goal_angular_rps'].includes(key)) return false
    if (fixed && scaledKeys.includes(key)) return false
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
              {t.name} · {t.site && projectDraft.fleet_plan?.auto && supportsFleetPrecision(projectDraft)
                ? `${projectDraft.fleet_plan.jobs.length} 辆车 · 点到点自动预约` : task}
            </h2>
          </div>
        </div>
        <div className="navHeadTools">
          <div className="navRunSlot" ref={setRunSlot} />
          <button className="inspectorToggle" type="button" aria-expanded={inspector}
            aria-controls="navInspector" title={inspector ? '收起配置栏' : '展开配置栏'}
            aria-label={inspector ? '收起配置栏' : '展开配置栏'} onClick={() => showInspector(!inspector)}>
            {inspector ? <PanelRightClose size={17} /> : <PanelRightOpen size={17} />}
          </button>
        </div>
      </header>
      <div className="navLayout unifiedNav" data-map-only={!inspector || undefined}>
        <section className="navEditor runCanvas" aria-label="项目地图与运行">
          {touring ? <FleetTour draft={projectDraft} edit={editProject} visible={visible} onLock={setPrecisionLocked} /> : <Rehearsal
            {...props}
            draft={projectDraft}
            edit={editProject}
            projectMode
            visible={visible}
            flat={flat}
            toggleFlat={toggleFlat}
            runSlot={runSlot}
            precisionSlot={precisionSlot}
            onPrecisionLock={setPrecisionLocked}
            memberIndex={memberIndex}
            scope={scope}
            setScope={setScope}
            previewResult={preview}
            configPanel={configPanel}
          />}
        </section>
        <aside id="navInspector" hidden={!inspector} key={memberIndex} className="navEditor strategyInspector" aria-label="导航策略编辑">
          <div className="inspectorContext">
            <div><small>当前草稿</small><strong>{planner} + {controllerLabel(d.controller)}</strong></div>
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
          <div className="inspectorSwitch" role="group" aria-label="导航配置">
            {([['行驶策略', Waypoints], ['参数设置', SlidersHorizontal], ['参数清单', ListChecks], ['自动调参', FlaskConical]] as const)
              .map(([label, Icon]) => <button type="button" key={label} aria-pressed={section === label}
                onClick={() => openPage(label === '参数设置' ? (['参数清单', '自动调参'].includes(page) ? '局部控制' : page) : label)}>
                <Icon size={15} aria-hidden="true" />{label}
              </button>)}
          </div>
          <div className="inspectorContent" ref={body}>
          {keepInventory && generated && <div hidden={section !== '参数清单'}>
            <Inventory data={generated.inventory} fields={t.nav_fields} values={effective} go={showParameter} />
          </div>}
          {strategy ? <>
          {!isolated && <NavigationChoices {...props} edit={edit} precisionLocked={precisionLocked}
            fleetRadius={generated?.fleet_graceful_slowdown_m}
            precisionSlot={projectDraft.mode !== 'fleet' || supportsFleetPrecision(projectDraft) ? setPrecisionSlot : undefined} />}
          {isolated && <p className="strategyNote arrivalRule">
            仅车 {memberIndex + 1} 按单车单点核对，精停{isolated.precision_stop ? '开启' : '关闭'}。切回全队可调整车队组合预设。单车结果不能代替全队验收。
          </p>}
          {props.member && !isolated && !touring && <p className="strategyNote arrivalRule">
            全队预演支持 2–4 辆车点到点任务。{supportsFleetPrecision(projectDraft) && (projectDraft.fleet_plan?.precision_stop
              ? '全队精停开启，各车导航达标后独立精停。'
              : '全队精停关闭，按车队交通与停稳合同运行，普通单点连续末段只适用于单车自由目的地。')}
            当前单车草稿精停{d.precision_stop ? '开启' : '关闭'}，关闭时普通单点默认使用 Nav2 原生导航 + 平台连续末段收敛。切换组合时可能采用该组合的预设。全队开关不改写单车。每车最终中心误差 ≤ 0.01 mm，航向误差 ≤ 0.01°，连续停稳至少 0.5 秒。
            {(d.hybrid_approach || d.align_before_goal || d.link_grid_goal || d.straighten_pivot) && '单车草稿的路径实验已保留，不参与车队预演。'}
          </p>}
          {generated && (!props.member || isolated) && <p className="strategyNote arrivalRule">
            {generated.arrival_profile ? '关闭精停 · Nav2 原生导航 + 平台连续末段收敛' : '最终到位'} · 车身中心 / 航向 ≤ {pointArrivalText(generated.arrival_mm, generated.arrival_yaw_rad, generated.arrival_profile)}，连续停稳至少 0.5 秒，静态净距至少 100 mm。
          </p>}
          {!props.member && t.site && generated?.arrival_profile === 'point-1mm-v2' && !d.align_before_goal && !d.hybrid_approach &&
            !values.terminal_range_m && !values.rpp_center_budget && !values.path_xy_reserve_m && !values.path_yaw_reserve_rad &&
            !values.navfn_final_heading && ((model === 'differential' && d.controller === 'rpp') ||
              (['mecanum', 'differential', 'orthogonal_omni', 'dual_steer'].includes(model) && ['dwb', 'mppi'].includes(d.controller))) &&
            <section className="terminalCard">
              <strong>普通单点 · 末段试验</strong>
              <p>{d.controller === 'rpp' ? '按车身中心分配误差，降低 RPP 接近速度。' :
                '保留巡航控制器，在 0.2 m 内满足条件时转入自研末段跟踪。平台默认启用，结果仍须与纯 Nav2 对照分列。'}
                {canLink && ' 同时启用 Smac 2D 末段补线，保留原路径和净距检查。'}
                仅在现场图直线补测，应用将覆盖相关参数，可撤销。到站精停保持关闭。</p>
              <button type="button" onClick={() => edit({ link_grid_goal: canLink, nav_tuning: d.controller === 'rpp'
                ? { ...values, rpp_center_budget: 1, rpp_approach_mps: .009, rpp_rotate_speed: .3,
                    rpp_rotate_accel: .45, goal_angular_rps: .015, rpp_approach_dist_m: .2, rpp_speed_mps: .45, goal_stopped: 1 }
                : { ...values, terminal_range_m: .2, goal_stopped: 1, goal_linear_mps: .0001,
                    goal_angular_rps: .002, terminal_position_gain: 1.5, terminal_heading_gain: 4 } })}>
                {d.controller === 'rpp' ? '应用 RPP 减速参数' : '试用连续末段跟踪'}
              </button>
            </section>}
          {!props.member && canLink && !d.link_grid_goal && <p className="strategyNote">
            Smac 2D 路径可能停在栅格角点，动作成功仍可能超出 1 mm。可在高级选项启用补线并复核净距。
          </p>}
          {!props.member && (canAlign || canLink || canCorridor || d.hybrid_approach || d.align_before_goal || d.link_grid_goal) &&
            <details className="approachOptions" open={!!(d.hybrid_approach || d.align_before_goal || d.link_grid_goal) || undefined}>
            <summary>高级选项 · 单点路径处理{(d.hybrid_approach || d.align_before_goal || d.link_grid_goal) && '（已启用）'}</summary>
          {!props.member && (canCorridor || d.hybrid_approach) && <section className="terminalCard">
            <label htmlFor="hybridApproach">规划终点与交接方式</label>
            <select id="hybridApproach" aria-describedby="approachHint" value={d.hybrid_approach ?? ''}
              disabled={!canCorridor && !d.hybrid_approach}
              onChange={e => edit({ hybrid_approach: (e.target.value || null) as Props['draft']['hybrid_approach'] })}>
              <option value="">默认进场</option>
              {!d.precision_stop && <option value="reserve">允许规划终点的航向取整</option>}
              {d.precision_stop && <option value="handoff">导航交接容差 15 mm / 1.43°</option>}
              <option value="corridor">沿净空较长的方向接近，再转向</option>
              <option value="turn">先检查转向空间，再选接近方向</option>
            </select>
            <p id="approachHint">{!d.hybrid_approach ? (d.precision_stop ? '靠近障碍时自动检查短距离直线入位。' : '按指定目标和朝向规划。')
              : d.hybrid_approach === 'reserve' ? '规划器将航向取整到最近的 1°。允许路径末端与原目标间最多约 0.52° 的取整偏差，控制器仍需跟紧路径。最终按原目标验收。'
              : d.hybrid_approach === 'handoff' ? '保留目标朝向。15 mm / 0.025 rad 是导航请求值，实际判据见参数核对。低速停滞时还可走近点接管检查。'
              : d.precision_stop ? '平台先选可接近的方向，导航停稳后再由精停对正原目标。'
              : '平台只调整规划朝向。Graceful 在目标轮轴位置转回原朝向，全程不追加精停。'}</p>
          </section>}
          {!props.member && (canAlign || d.align_before_goal) && <section className="terminalCard">
            <label>
              <input id="alignBeforeGoal" type="checkbox" checked={!!d.align_before_goal}
                disabled={!d.align_before_goal && !d.precision_stop}
                onChange={e => edit({ align_before_goal: e.target.checked, ...(!e.target.checked ? { straighten_pivot: false } : {}) })} />
              扩大提前对正搜索范围
            </label>
            <p>替代默认的短距离进场。沿目标轴线寻找可整圈转向的接管点，支持前进或倒车入位。未找到时直接导航至原目标。</p>
            {d.align_before_goal && canAlign && d.controller === 'graceful' && <>
              <label>
                <input id="straightenPivot" type="checkbox" checked={!!d.straighten_pivot}
                  onChange={e => edit({ straighten_pivot: e.target.checked })} />
                拉直接管点前的急折线
              </label>
              <p>仅当末段短于或等于一格，且与直连方向夹角超过 45° 时尝试。最多处理四格且不超过 100 mm。沿线整圈转向空间不足时保留原路径。</p>
            </>}
            {d.align_before_goal && !canAlign
              ? <p role="alert">提前对正需使用 NavFn + Graceful，差速车还可配 MPPI 或 DWB。请关闭提前对正或恢复组合。</p>
              : !d.precision_stop && <p>请先开启到站精停。</p>}
          </section>}
          {!props.member && (canLink || d.link_grid_goal) && <section className="terminalCard">
            <label>
              <input id="linkGridGoal" type="checkbox" checked={!!d.link_grid_goal}
                onChange={e => edit({ link_grid_goal: e.target.checked })} />
              补齐 Smac 2D 栅格末段
            </label>
            <p>仅单车普通单点、关闭精停时可用。平台检查末段净距后，把跟踪参考线接到原目标。保留规划器原始终点，分开记录补线长度。</p>
            {d.link_grid_goal && generated && !canLink && <p role="alert">当前组合不适用，请关闭补线或恢复原组合。</p>}
          </section>}
          </details>}
          {(terminalOn || terminalMismatch) && (
            <div className={`terminalCard${terminalOn ? ' is-on' : ''}${terminalMismatch ? ' is-off' : ''}`}>
              <div className="terminalCardHead">
                <span className="terminalCardIcon">
                  <Crosshair size={15} />
                </span>
                <div>
                  <strong>{terminalOn ? `自研末段插件 · ${docking.title}` : '末段参数未生效'}</strong>
                  <small>{docking.plugin}</small>
                </div>
                <em>{terminalOn ? '已配置 · 触发以轨迹为准' : '参数未生效'}</em>
              </div>
              <p>
                {terminalMismatch
                  ? '当前组合使用 Nav2 官方控制器，terminal_* 自研插件参数不会生效；可在“精确对接”页还原，或应用推荐组合。'
                  : `${docking.note}${nmpc && !cruiseFirst ? ' · 全程由 NMPC 跟踪，末段可低速对正。关闭到站精停仍保留此控制，不追加停车后校正。' : ''}${terminalRange && (!nmpc || cruiseFirst) ? ` · ${d.controller.toUpperCase()} 巡航，${Number(terminalRange.toFixed(2))} m 内可接管` : ''}`}
              </p>
              <div className="terminalCardFacts">
                <span>
                  <b>接管距离</b>
                  {nmpc && !cruiseFirst ? '全程跟踪' : terminalRange !== undefined ? `${Number(terminalRange.toFixed(2))} m` : '—'}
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
                onClick={() => openPage('精确对接')}
              >
                查看精确对接参数 →
              </button>
            </div>
          )}
          <div className="strategyShortcuts" role="group" aria-label="常用参数">
            <strong>常用参数</strong>
            {['全局规划', '局部控制', '局部代价地图', '到达与停车'].map(g =>
              <button type="button" key={g} onClick={() => openPage(g)}>{g}<span aria-hidden="true">↗</span></button>)}
          </div>
          </> : <section className="navParams" aria-label="策略参数">
            {section === '参数设置' && <>
            <div className="paramHeading">
              <strong>策略参数</strong>
              <span>{shownValues.length} 项覆盖</span>
            </div>
            {shownValues.length > 0 && (
              <details className="navHelp">
                <summary>查看项目覆盖值（手动设置 + 组合参数预设写入）</summary>
                <p>
                  只列草稿里显式写入的覆盖值，可能来自手动设置或应用组合参数预设。局部栅格默认跟随静态地图
                  {mapResolution !== undefined ? `（当前 ${+(mapResolution * 1000).toPrecision(3)} mm）` : ''}
                  ，与地图一致时不算覆盖。实际生效情况请查看本次运行读回。
                </p>
                {shownValues.map(([key, value]) => {
                  const field = t.nav_fields[key]
                  const base = preset?.nav_tuning?.[key]
                  return (
                    <p key={key}>
                      <b>{field?.label ?? key} · {value} {field?.unit}</b><br />
                      {field?.kind ?? '未分类'} ·{' '}
                      {base == null
                        ? (key === 'local_resolution_m' ? '局部栅格单独指定' : '该组合参数预设未写入此值')
                        : base === value ? '与组合参数预设一致' : `组合参数预设 ${base}`}
                      <code>{field?.binding ?? key}</code>
                    </p>
                  )
                })}
              </details>
            )}
            <div className="parameterGroups" role="group" aria-label="参数分组">
              {['运动约束', ...groups, '局部代价地图', safety, presets].map((g) => (
                <button
                  key={g}
                  type="button"
                  aria-pressed={current === g}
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
            </>}
            {groups.includes(current) && (
              <input
                type="search"
                aria-label="搜索规划与控制参数"
                placeholder="搜索名称、参数键或 ROS 路径"
                value={query}
                onChange={(e) => search(e.target.value)}
              />
            )}
            {current === '全局规划' && generated && <TurningInfo turn={generated.inventory.turn} />}
            {current === '自动调参' ? <NavigationTuning draft={d} template={t} /> : current === '参数清单' ? (
              generated ? null : <p role="status">{preview?.error ?? '正在核对当前车辆参数…'}</p>
            ) : current === '运动约束' ? (
              <>
                <Tuning {...props} />
              </>
            ) : !needle && (current === safety || current === '局部代价地图') ? (
              <NavigationSafety key={current} {...props} localOnly={current !== safety} />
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
                        导航按底盘参考点判断交接。最终验收核对车身中心和航向。到站精停开关在「行驶策略」的局部控制器右侧。
                      </p>
                      <details className="navHelp">
                      <summary>高级对照 · 修改 Nav2 停止判据</summary>
                      <p>仅用于测试控制器的直接到位能力。过严的门槛可能让导航无法交给精停。</p>
                      {experiments.map(
                        (native, index) =>
                          native && (
                            <button
                              key={index}
                              type="button"
                              onClick={() => {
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
                                setInlinePrompt({
                                  draft: d, slot: 'native',
                                  title: '应用原生 Nav2 严格目标？',
                                  text: `${changes}。${index ? '转弯实验使用 100 Hz 控制和 60 Hz 二维仿真反馈，参考点与航向分配位置预算。' : ''}${reset.length ? `将还原转弯参数 ${reset.join('、')}。` : ''}切换为原生 Nav2 目标判据，仅作对照，不保证收敛。`,
                                  action: '应用参数',
                                  apply: () => { edit({ nav_tuning: updated }); setInlinePrompt(null) },
                                })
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
                      {inlinePrompt?.slot === 'native' && (
                        <section className="strategyInlinePanel" role="region" aria-live="polite">
                          <strong>{inlinePrompt.title}</strong>
                          <p>{inlinePrompt.text}</p>
                          <div className="strategyInlineActions">
                            <button type="button" className="primary" onClick={inlinePrompt.apply}>{inlinePrompt.action}</button>
                            <button type="button" onClick={() => setInlinePrompt(null)}>取消</button>
                          </div>
                        </section>
                      )}
                      </details>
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
                        ? '当前生成的 FollowPath 为 Nav2 官方控制器，terminal_* 自研插件参数被保留但不会生效。恢复各项默认值，或返回上方策略组合切换推荐配置。'
                        : nmpc
                          ? 'NMPC 在舵角与转向速率约束下滚动优化；进入末段后切换位姿精调，并发布两轮舵角/轮速目标。'
                          : terminalOn
                            ? '到达接管距离后由连续控制插件接管，按低速位姿收敛完成最终对正；下方参数随当前项目草稿保存。'
                            : `设置接管距离 > 0 后将启用${dockingPlan.title}：${dockingPlan.note}。当前未启用时由 Nav2 官方控制器直接到达。`}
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
                          <dd>{follow?.terminal_steer_min?.map((v, i) =>
                            <span key={i}>轮 {i+1} · {Math.round(180*v/Math.PI)}° 至 {Math.round(180*Number(follow.terminal_steer_max?.[i])/Math.PI)}° · {Math.round(180*Number(follow.terminal_steer_rate?.[i])/Math.PI)}°/s · {follow.terminal_wheel_max_speed?.[i]} rad/s </span>) ?? '等待读取'}</dd>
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
                            : key === 'max_planning_time' && lattice ? 'lattice_max_planning_time'
                            : key === 'max_planning_time' && planner === 'Smac 2D' ? 'smac2d_max_planning_time'
                            : lattice && key === 'reverse_penalty' ? 'lattice_reverse_penalty'
                            : lattice && key === 'smac_non_straight' ? 'lattice_non_straight'
                            : key
                        const change = generated?.review.changes.find((c) => c.key === key)
                        const hybridDefaults = hybrid ? t.profiles?.differential : undefined
                        const terminalDefault = key === 'terminal_lateral_speed' || key === 'terminal_lateral_gain'
                          ? follow?.[key] : undefined
                        const initial = Number(
                          (key in values ? undefined : terminalDefault) ??
                          generated?.inventory.defaults[key] ??
                          generated?.arrival_defaults?.[key] ?? (f.owner === 'hybrid' ||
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
                        const label = f.label
                        const override = generated?.planar_overrides?.[key]
                        if (override != null) return (
                          <tr key={key}><th scope="row">{label}<small>{props.member && !isolated ? '全队精停交接' : d.hybrid_approach ? '进场实验' : '单点精停交接'} · 仅预演</small></th>
                            <td colSpan={2}>{override} {f.unit}<small>{props.member && !isolated ? '关闭全队精停' : d.hybrid_approach ? '关闭进场实验' : '关闭精停'}后恢复 {values[key]}</small></td></tr>
                        )
                        return (
                          <tr
                            key={key}
                            data-edited={key in values}
                            data-compact={(!choices && !mode) || undefined}
                          >
                            <th scope="row">
                              <label htmlFor={mode ? id + '-mode' : id}>{mode ? '前视方式' : label}</label>
                              <small>{f.kind} · {key in values ? '项目覆盖' : '沿用默认'}</small>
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

                              </details>
                            </th>
                            <td>
                              {mode && (
                                <select
                                  id={id + '-mode'}
                                  value={fixed ? 'fixed' : 'auto'}
                                  onChange={(e) => setLookaheadMode(e.target.value === 'auto', initial)}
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
            {section === '参数设置' && <button
              className="navRestoreAll"
              disabled={!Object.keys(values).length}
              onClick={() => {
                setInlinePrompt({
                  draft: d, slot: 'reset-all',
                  title: '还原导航参数？',
                  text: '清除手动和组合预设写入的导航参数，包括感知与安全设置。保留运动限制和算法选择。' + (values.travel_mode === 2 ? '保留禁止横移。' : ''),
                  action: '还原',
                  apply: () => { edit({ nav_tuning: values.travel_mode === 2 ? { travel_mode: 2 } : {} }); setInlinePrompt(null) },
                })
              }}
            >
              <RotateCcw />
              <span>还原导航参数</span>
            </button>}
            {inlinePrompt?.slot === 'reset-all' && (
              <section className="strategyInlinePanel" role="region" aria-live="polite">
                <strong>{inlinePrompt.title}</strong>
                <p>{inlinePrompt.text}</p>
                <div className="strategyInlineActions">
                  <button type="button" className="primary" onClick={inlinePrompt.apply}>{inlinePrompt.action}</button>
                  <button type="button" onClick={() => setInlinePrompt(null)}>取消</button>
                </div>
              </section>
            )}
          </section>}
          </div>
        </aside>
      </div>
    </section>
  )
}

// Pause once on hide, then leave the cached canvas untouched until the next visit.
// While hidden, resume with the current draft on the next visibility change.
// Polling unrelated panels must not repaint a visible, unchanged workbench.
export default memo(NavigationWorkbench, (prev, next) =>
  (!prev.visible && !next.visible) ||
  (Object.keys(prev).length === Object.keys(next).length &&
    (Object.keys(next) as (keyof typeof next)[]).every(k => Object.is(prev[k], next[k]))))
