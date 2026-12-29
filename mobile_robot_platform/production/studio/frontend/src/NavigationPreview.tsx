import { useEffect, useState } from 'react'
import type { Inventory } from './NavigationInventory'
import { Crosshair, Gauge, Route, SlidersHorizontal } from 'lucide-react'
import { api, message, pointArrivalText, type Draft } from './api'

type Controller = {
  plugin: string
  cruise_plugin?: string
  motion_model?: string
  critics?: string[]
  v_linear_max?: number
  desired_linear_vel?: number
  vx_max?: number
  max_vel_x?: number
  vx_samples?: number
  vy_samples?: number
  vtheta_samples?: number
  time_steps?: number
  model_dt?: number
  iteration_count?: number
  batch_size?: number
  min_approach_linear_velocity?: number
  regulated_linear_scaling_min_speed?: number
  cost_scaling_dist?: number
  allow_reversing?: boolean
  terminal_range?: number
  terminal_cruise_first?: boolean
  terminal_band?: number
  terminal_speed?: number
  terminal_lateral?: boolean
  terminal_lateral_speed?: number
  terminal_lateral_gain?: number
  terminal_damping?: number
  terminal_position_gain?: number
  terminal_heading_gain?: number
  terminal_yaw_rate?: number
  terminal_nmpc_lookahead?: number
  terminal_fine_switch?: number
  terminal_nmpc_horizon?: number
  terminal_nmpc_dt?: number
  terminal_nmpc_samples?: number
  terminal_nmpc_iterations?: number
  terminal_wheel_x?: number[]
  terminal_wheel_y?: number[]
  terminal_steer_min?: number[]
  terminal_steer_max?: number[]
  terminal_steer_rate?: number[]
  terminal_wheel_radius?: number[]
  terminal_wheel_max_speed?: number[]
}
type Preview = {
  inventory: Inventory
  arrival_mm?: number
  arrival_yaw_rad?: number
  arrival_defaults?: Record<string, number>
  planar_overrides?: Record<string, number>
  arrival_profile?: string | null
  fleet_graceful_slowdown_m?: number
  formal_goal?: { xy_goal_tolerance: number; yaw_goal_tolerance: number }
  formal_goal_error?: string
  point_candidate?: { label: string; changes: Record<string, number> }
  safety?: { warnings: string[]; stopping_m: number; scan_hz: number }
  smoother: { max_velocity: number[] }
  review: {
    convergence?: { start: number; seconds: number; timeout: number } | null
    braking?: { distance: number; approach: number; explicit: boolean; decel: number } | null
    writes: { key: string; label: string; requested: number; generated: Record<string, unknown> }[]
    inactive: Record<string, string>
    changes: {
      key: string
      label: string
      source: string
      requested: number
      actual: number
      reason: string
    }[]
  }
  goal: {
    xy_goal_tolerance: number
    yaw_goal_tolerance: number
    trans_stopped_velocity?: number
    rot_stopped_velocity?: number
  }
  progress: { required_movement_radius: number; movement_time_allowance: number }
  forward: number
  planner: { plugin: string }
  controllers: {
    FollowPath: Controller
  }
  costmaps?: {
    local?: { resolution?: number }
    global?: { resolution?: number }
  }
}

const num = (v: unknown) => (typeof v === 'number' && Number.isFinite(v) ? v : undefined)
const fixed = (v: number | undefined, digits = 3) =>
  v === undefined ? '—' : Number(v.toFixed(digits)).toString()
const degrees = (v: number | undefined) => (v === undefined ? '—' : `${(v * 180 / Math.PI).toFixed(1)}°`)

function plannerName(plugin: string) {
  if (plugin.includes('Lattice')) return 'State Lattice'
  if (plugin.includes('Hybrid')) return 'Smac Hybrid'
  if (plugin.includes('SmacPlanner2D') || plugin.includes('Smac2D')) return 'Smac 2D'
  if (plugin.includes('Navfn')) return 'NavFn'
  return plugin.split('::').pop() || plugin
}

function controllerName(plugin: string, cruise?: string, damping = 0): string {
  const omni = damping > 0 ? '三轴位姿 PD' : '三轴位姿 P'
  if (plugin.includes('NmpcController')) return 'NMPC · 双舵轮局部控制'
  if (plugin.includes('MPPIController')) return 'MPPI'
  if (plugin.includes('DWBLocalPlanner')) return 'DWB'
  if (plugin.includes('RegulatedPurePursuit')) return 'RPP'
  if (plugin.includes('Graceful')) return 'Graceful'
  if (plugin.includes('mrp_terminal')) {
    const base: string = cruise ? controllerName(cruise) : '巡航'
    return plugin.includes('OmniController') ? `${base} + ${omni}` : `${base} + 非线性位姿控制`
  }
  if (plugin.includes('OmniController')) return omni
  return plugin.split('::').pop() || plugin
}

function terminalPlugin(controller?: Controller) {
  const plugin = controller?.plugin ?? ''
  if (plugin.includes('NmpcController'))
    return {
      key: 'nmpc',
      title: 'NMPC 舵轮控制',
      note: '采样非线性 MPC · 舵角与转向速率约束 · 末段位姿精调',
    }
  if (plugin.includes('OmniController'))
    return {
      key: 'omni',
      title: controller?.terminal_damping ? '三轴位姿 PD' : '三轴位姿 P',
      note: controller?.terminal_damping
        ? `纵向、横向和角速度负反馈 · 阻尼系数 ${controller.terminal_damping}`
        : '纵向、横向和航向比例控制 · 速度阻尼关闭',
    }
  if (plugin.includes('Controller') && plugin.startsWith('mrp_terminal::'))
    return {
      key: 'diff',
      title: '非线性位姿控制',
      note: '差速末段跟踪 · 二次横向误差收敛',
    }
  return { key: 'native', title: '未启用连续控制插件', note: controller?.critics?.some(k => k.startsWith('MrpAxis'))
    ? 'Nav2 控制器使用平台直道朝向评分，导航结束后按项目设置决定是否追加精停'
    : '由 Nav2 控制器跟踪路径，导航结束后按项目设置决定是否追加精停' }
}

export function useNavigationPreview(draft: Draft, enabled = true) {
  const [result, show] = useState<{
    input: Draft
    data?: Preview
    error?: string
  }>()
  useEffect(() => {
    if (!enabled) return
    const abort = new AbortController()
    const timer = setTimeout(() => {
      api<Preview>('navigation-preview', draft, abort.signal)
        .then((data) => {
          if (!abort.signal.aborted) show({ input: draft, data })
        })
        .catch((e) => {
          if (!abort.signal.aborted) show({ input: draft, error: message(e) })
        })
    }, result ? 120 : 0)
    return () => {
      clearTimeout(timer)
      abort.abort()
    }
  }, [draft, enabled])
  return enabled && result?.input === draft ? result : undefined
}

export default function NavigationPreview({
  result,
  clear,
  onOpenTerminal,
}: {
  result: ReturnType<typeof useNavigationPreview>
  clear: (key: string) => void
  onOpenTerminal?: () => void
}) {
  if (!result) {
    return (
      <p className="previewLoading" role="status">
        正在计算导航参数…
      </p>
    )
  }
  const draft = result.input
  const data = result.data
  if (!data) return <p role="alert">{result.error}</p>
  const { braking, convergence } = data.review
  const inactive = Object.entries(data.review.inactive)
  const c = data.controllers.FollowPath
  const terminal = terminalPlugin(c)
  const terminalRange = num(c.terminal_range) ?? num(draft.nav_tuning?.terminal_range_m)
  const terminalActive = terminal.key !== 'native' && (num(c.terminal_range) ?? 0) > 0
  const speed = c.v_linear_max ?? c.desired_linear_vel ?? c.vx_max ?? c.max_vel_x
  const xyMm = +(data.goal.xy_goal_tolerance * 1000).toPrecision(6)
  const yawDeg = +((data.goal.yaw_goal_tolerance * 180) / Math.PI).toFixed(6)
  const nm = terminal.key === 'nmpc'
  const fullNmpc = nm && !c.terminal_cruise_first
  const wheels = (c.terminal_wheel_x ?? []).map((x, i) => ({
    x,
    y: c.terminal_wheel_y?.[i] ?? 0,
    min: c.terminal_steer_min?.[i],
    max: c.terminal_steer_max?.[i],
  }))
  return (
    <div className="navDerived">
      <div className="previewHead">
        <div className="previewHeadTitle">
          <strong>预演前生成值</strong>
          <small>按当前草稿计算 · 非运行时节点读回</small>
        </div>
        <div className="previewHeadMeta">
          <span className="previewGoalChip" title="Nav2 控制器结束导航时对底盘参考点的要求，不是最终停车验收。最终按车身中心另行核对。">
            Nav2 停止判据 ≤ {xyMm} mm / {yawDeg}°
          </span>
          {data.safety && (
            <span className="previewSafetyChip" title="估算停车距离">
              雷达 {data.safety.scan_hz} Hz · 停车 {+data.safety.stopping_m.toFixed(2)} m
            </span>
          )}
          <span className={`previewState${terminalActive ? ' is-terminal' : ''}`}>
            {terminalActive ? '自研末段插件' : '仅官方 Nav2'}
          </span>
        </div>
      </div>
      {data.formal_goal && <p className="strategyNote">
        去掉二维预演的专用设置后，正式参数生成器算出的底盘参考点限值为 {+(data.formal_goal.xy_goal_tolerance * 1000).toPrecision(6)} mm / {+(data.formal_goal.yaw_goal_tolerance * 180 / Math.PI).toFixed(6)}°。
        这里只比较生成值，正式运行还需核对插件支持和节点读回。
      </p>}
      {data.formal_goal_error && <p role="alert">无法生成正式配置的停止判据。{data.formal_goal_error}</p>}
      {data.safety?.warnings.map((w) => (
        <p role="alert" key={w}>
          {w}
        </p>
      ))}
      <div className="previewSummary" data-segments={terminalActive ? 3 : 2} aria-label="策略链路摘要">
        <div>
          <span>
            <Route size={13} />
            全局规划
          </span>
          <strong>{plannerName(data.planner.plugin)}</strong>
          <small>{data.planner.plugin}</small>
        </div>
        <div>
          <span>
            <Gauge size={13} />
            局部控制
          </span>
          <strong>{c.terminal_cruise_first && c.cruise_plugin ? `${controllerName(c.cruise_plugin)} + NMPC 末段` : controllerName(c.plugin, c.cruise_plugin, c.terminal_damping)}</strong>
          <small>
            {c.cruise_plugin ? `${controllerName(c.cruise_plugin)} ${fullNmpc ? '备用' : '巡航'} · ` : ''}
            {c.motion_model ? `${c.motion_model} 运动模型` : c.plugin}
          </small>
        </div>
        {terminalActive && (
          <div data-on>
            <span>
              <Crosshair size={13} />
              精确对接
            </span>
            <strong>{terminal.title}</strong>
            <small>{fullNmpc ? '全程跟踪' : `${fixed(terminalRange, 2)} m 内接管`}</small>
          </div>
        )}
      </div>
      {terminalActive && (
      <section className="terminalPreview is-on" aria-label="精确对接设置">
        <header>
          <div>
            <strong>{terminal.title}</strong>
            <small>{terminal.note}</small>
          </div>
          <span>已启用</span>
        </header>
        <>
        <dl className="terminalFacts">
          <div>
            <dt>接管距离</dt>
            <dd>{fullNmpc ? '全程跟踪' : `${fixed(terminalRange, 2)} m`}</dd>
          </div>
          <div>
            <dt>末段位置带</dt>
            <dd>
              {num(c.terminal_band) !== undefined
                ? `${+(num(c.terminal_band)! * 1000).toPrecision(4)} mm`
                : '—'}
            </dd>
          </div>
          <div>
            <dt>末段速度 / 航向</dt>
            <dd>
              {fixed(num(c.terminal_speed), 2)} m/s · {degrees(num(c.terminal_yaw_rate))}
            </dd>
          </div>
          <div>
            <dt>横向通道</dt>
            <dd>{nm ? '按舵轮模型约束' : c.terminal_lateral ? `三轴 · ${fixed(num(c.terminal_lateral_speed), 2)} m/s` : '不启用'}</dd>
          </div>
          {!nm && (
            <>
              <div>
                <dt>纵向 / 航向增益</dt>
                <dd>
                  {fixed(num(c.terminal_position_gain), 2)} / {fixed(num(c.terminal_heading_gain), 2)} 1/s
                </dd>
              </div>
            </>
          )}
        </dl>
        {nm && (
          <div className="terminalNmpc">
            <div className="terminalNmpcHead">
              <strong>双舵轮约束模型</strong>
              <span>
                {num(c.terminal_nmpc_horizon) ?? 30} 步 × {fixed(num(c.terminal_nmpc_dt), 2)} s ·{' '}
                {num(c.terminal_nmpc_iterations) ?? 2} 轮 CEM · {num(c.terminal_nmpc_samples) ?? 96} 样本
              </span>
            </div>
            <dl className="terminalFacts">
              <div>
                <dt>前视 / 精调切换</dt>
                <dd>
                  {fixed(num(c.terminal_nmpc_lookahead), 2)} m / {fixed(num(c.terminal_fine_switch), 2)} m
                </dd>
              </div>
              {wheels.map((wheel, i) => (
                <div key={i}>
                  <dt>舵轮 {i + 1}</dt>
                  <dd>
                    ({fixed(wheel.x, 3)}, {fixed(wheel.y, 3)}) m · 舵角{' '}
                    {degrees(wheel.min)} ~ {degrees(wheel.max)} ·{' '}
                    {degrees(num(c.terminal_steer_rate?.[i]))}/s
                  </dd>
                </div>
              ))}
            </dl>
          </div>
        )}
        {onOpenTerminal && (
          <button type="button" className="previewLink" onClick={onOpenTerminal}>
            <SlidersHorizontal size={13} />
            调整精确对接参数
          </button>
        )}
        </>
      </section>
      )}
      <details className="navBrake">
        <summary>
          Nav2 停止判据（底盘参考点）· {xyMm} mm / {yawDeg}° · 位置{draft.nav_tuning?.goal_xy_m == null ? '默认' : '已设置'}
        </summary>
        <p>
          这是 Nav2 控制器结束导航（或交给精停）时对底盘参考点的要求，不是最终验收。停稳后预演会独立核对车身中心与航向，限值为{' '}
          {pointArrivalText(data.arrival_mm, data.arrival_yaw_rad, data.arrival_profile)}。
        </p>
        {draft.controller === 'rpp' && !!draft.nav_tuning?.rpp_center_budget && (
          <p>RPP 的中心误差预算已分配到该判据；车身中心仍按验收目标独立核对，航向误差会放大偏心位移。</p>
        )}
        {data.goal.trans_stopped_velocity !== undefined ? (
          <p>
            同步检查位置、朝向与里程计速度：≤ {data.goal.trans_stopped_velocity} m/s、≤{' '}
            {data.goal.rot_stopped_velocity} rad/s。
          </p>
        ) : (
          <p>只检查位置与朝向，不检查停车速度。转向期间位置可能漂移。</p>
        )}
        <small>
          进展要求：{data.progress.movement_time_allowance} s 内移动超过{' '}
          {data.progress.required_movement_radius} m。最终验收要求连续停稳至少 0.5 秒。
        </small>
      </details>
      {convergence && convergence.seconds >= convergence.timeout && (
        <section className="navBrake" data-short="true">
          <strong>末段可能触发无进展超时</strong>
          <p>
            按直线比例减速估算，从距目标 {Number((1000 * convergence.start).toFixed(2))} mm 到收敛半径约需{' '}
            {convergence.seconds.toFixed(2)} s，进展检查时限 {convergence.timeout} s。
            请核对最小进展距离与纵向增益。实际计时取决于上次进展位置。
          </p>
        </section>
      )}
      {braking && (
        <section className="navBrake" data-short={braking.approach < braking.distance}>
          <strong>{draft.controller === 'graceful' ? 'Graceful' : 'RPP'} 末段制动估算</strong>
          <p>
            末段减速距离 {braking.approach} m · {braking.explicit ? '明确写入' : '插件默认参考'}
          </p>
          <p>
            按减速度 {braking.decel} m/s²，从巡航上限刹停至少需要 {Number(braking.distance.toFixed(3))}{' '}
            m。
          </p>
          {braking.approach < braking.distance && (
            <p role="alert">
              减速距离短于理想制动距离，可能越过目标。请降低巡航速度或提前减速，复核停车后的位置。
            </p>
          )}
          <small>未计延迟和打滑。导航报告到达不等于已经停稳。</small>
        </section>
      )}
      <dl className="previewFacts">
        <dt>底盘前进上限</dt>
        <dd>{data.forward} m/s</dd>
        <dt>主控制器前进上限</dt>
        <dd>{speed} m/s</dd>
        <dt>速度平滑器前进上限</dt>
        <dd>{data.smoother.max_velocity[0]} m/s</dd>
        {c.vx_samples !== undefined && (
          <>
            <dt>纵向 / 横向 / 旋转采样</dt>
            <dd>
              {c.vx_samples} / {c.vy_samples} / {c.vtheta_samples}
            </dd>
          </>
        )}
        {c.batch_size !== undefined && (
          <>
            <dt>每轮轨迹</dt>
            <dd>{c.batch_size} 条</dd>
            {c.time_steps && c.model_dt && c.iteration_count && (
              <>
                <dt>预测时域</dt>
                <dd>{Number((c.time_steps * c.model_dt).toFixed(3))} s</dd>
                <dt>每周期采样步数估算</dt>
                <dd>{(c.batch_size * c.iteration_count * c.time_steps).toLocaleString()}</dd>
              </>
            )}
          </>
        )}
        {c.desired_linear_vel !== undefined && (
          <>
            <dt>接近目标最低速度</dt>
            <dd>{c.min_approach_linear_velocity} m/s</dd>
            <dt>调速下限</dt>
            <dd>{c.regulated_linear_scaling_min_speed} m/s</dd>
            <dt>障碍调速距离</dt>
            <dd>{c.cost_scaling_dist} m</dd>
            <dt>航向策略</dt>
            <dd>{c.allow_reversing ? '允许倒车' : '旋转对准'}</dd>
          </>
        )}
      </dl>
      <details className="previewAdvanced">
        <summary>
          参数写入与生成明细
          {!!(data.review.changes.length + data.review.writes.length + inactive.length) && (
            <span className="previewAdvancedCount">
              {data.review.changes.length + data.review.writes.length + inactive.length} 项
            </span>
          )}
        </summary>
        {data.review.changes.map((item) => (
          <p key={item.key}>
            {item.label}：{item.source} {item.requested} → 生成 {item.actual}（{item.reason}）
          </p>
        ))}
        {!!data.review.writes.length && (
          <details className="navHelp">
            <summary>核对参数写入 · {data.review.writes.length} 项</summary>
            {data.review.writes.map(({ key, label, requested, generated }) => (
              <section key={key}>
                <p>
                  <strong>{label}</strong> · 输入 {requested}
                </p>
                {Object.entries(generated).map(([name, value]) => (
                  <div key={name}>
                    <code>{name}</code> → {JSON.stringify(value)}
                  </div>
                ))}
                {!Object.keys(generated).length && <p role="alert">未找到对应生成值，请检查配置。</p>}
              </section>
            ))}
          </details>
        )}
        {!!inactive.length && (
          <details className="previewInactive" open>
            <summary>保留但未启用 · {inactive.length} 项</summary>
            {inactive.map(([key, reason]) => (
              <p key={key}>
                {key} = {draft.nav_tuning?.[key]} · {reason}{' '}
                <button type="button" onClick={() => clear(key)}>
                  移除
                </button>
              </p>
            ))}
          </details>
        )}
        <details className="previewJson">
          <summary>查看 Nav2 生成参数</summary>
          <p>当前车辆预览，非运行时读回。车队退让和任务约束以准备后的 nav2.yaml 为准。</p>
          <pre>{JSON.stringify(data, null, 2)}</pre>
        </details>
      </details>
    </div>
  )
}
