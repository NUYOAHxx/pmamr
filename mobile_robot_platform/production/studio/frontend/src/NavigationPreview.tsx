import { useEffect, useState } from 'react'
import { api, message, type Draft } from './api'
type Controller = {
  plugin: string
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
}
type Preview = {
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
    Maneuver?: Controller
  }
}
export default function NavigationPreview({ draft, clear }: { draft: Draft; clear: (key: string) => void }) {
  const [result, show] = useState<{
    input: Draft
    data?: Preview
    error?: string
  }>()
  useEffect(() => {
    const abort = new AbortController()
    const timer = setTimeout(() => {
      api<Preview>('navigation-preview', draft, abort.signal)
        .then((data) => {
          if (!abort.signal.aborted) show({ input: draft, data })
        })
        .catch((e) => {
          if (!abort.signal.aborted) show({ input: draft, error: message(e) })
        })
    }, 300)
    return () => {
      clearTimeout(timer)
      abort.abort()
    }
  }, [draft])
  if (result?.input !== draft) return <p>正在计算导航参数…</p>
  const data = result.data
  if (!data) return <p role="alert">{result.error}</p>
  const { braking, convergence } = data.review
  const inactive = Object.entries(data.review.inactive)
  const c = data.controllers.FollowPath
  const speed = c.desired_linear_vel ?? c.vx_max ?? c.max_vel_x
  return (
    <div className="navDerived">
      <strong>生成值 · 非节点读回</strong>
      <details className="navBrake" open={!!draft.nav_tuning?.goal_stopped}>
        <summary>
          Nav2 收敛条件 · {data.goal.xy_goal_tolerance * 1000} mm /{' '}
          {Number(((data.goal.yaw_goal_tolerance * 180) / Math.PI).toFixed(4))}°
        </summary>
        {draft.controller === 'rpp' && !!draft.nav_tuning?.rpp_center_budget && (
          <p>上方为 Nav2 参考点判据。车身中心按草稿目标独立核对，航向误差会放大偏心位移。</p>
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
          {data.progress.required_movement_radius} m。此处不是工位验收。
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
          <strong>RPP 末段制动估算</strong>
          <p>
            末段减速距离 {braking.approach} m · {braking.explicit ? '明确写入' : '插件默认参考'}
          </p>
          <p>
            按平滑器减速度 {braking.decel} m/s²，从巡航上限刹停至少需要 {Number(braking.distance.toFixed(3))}{' '}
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
      {data.review.changes.map((item) => (
        <p key={item.key}>
          {item.label}：{item.source} {item.requested} → 生成 {item.actual}（{item.reason}）
        </p>
      ))}
      {!!data.review.writes.length && (
        <details className="navHelp">
          <summary>核对草稿写入 · {data.review.writes.length} 项</summary>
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
        <details open>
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
      <dl>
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
            {data.controllers.Maneuver && (
              <>
                <dt>机动时横向采样</dt>
                <dd>{data.controllers.Maneuver.vy_samples}</dd>
              </>
            )}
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
      <details>
        <summary>查看 Nav2 生成参数</summary>
        <p>当前车辆预览，非运行时读回。车队退让和任务约束以准备后的 nav2.yaml 为准。</p>
        <pre>{JSON.stringify(data, null, 2)}</pre>
      </details>
    </div>
  )
}
