import { Numeric, type Props } from './Workspace'
export function Tuning({
  draft: d,
  template: t,
  edit,
  section,
}: { section: 'motion' | 'nav_tuning' } & Props) {
  const name = d.model === 'original' ? t.original : d.model
  const p = t.profiles?.[name]
  if (!p) return <p>请更新 Studio 服务以加载参数。</p>
  const motion = section === 'motion',
    values = d[section] ?? {}
  const set = (k: string, n: number) => edit({ [section]: { ...values, [k]: n } })
  const field = (k: string, label: string, defaultValue = Number(p[k]), step = 0.01) => (
    <Numeric key={k} label={label} step={step} value={values[k] ?? defaultValue} set={(v) => set(k, v)} />
  )
  if (motion && d.model === 'original') return <p>原车运动标定只读。切换参数化底盘后可调整。</p>
  return (
    <details className="tuning" open={motion}>
      <summary>
        {motion ? '运动控制参数' : '规划器与控制器参数'} · {Object.keys(values).length ? '已调整' : '默认'}
      </summary>
      {motion ? (
        <>
          <Numeric label="最大前进速度 m/s" step={0.1} value={d.speed} set={(speed) => edit({ speed })} />
          {field('reverse', '倒车限速 m/s')}
          {!!p.lateral && field('lateral', '底盘横移上限 m/s')}
          {field('yaw_rate', '最大角速度 rad/s')}
          {field('linear_accel', '线加速度 m/s²')}
          {field('angular_accel', '角加速度 rad/s²')}
          {field('fine_speed', '精停速度 m/s（≤ 0.05）', Number(p.fine_speed), 0.005)}
        </>
      ) : (
        <>
          {field('tolerance', '全局规划容差 m', 0.05)}
          {d.planner === 'smac' ? (
            field('max_planning_time', '最长规划时间 s', 4, 0.1)
          ) : (
            <label>
              NavFn 搜索方式
              <select
                value={values.use_astar ?? Number(!!p.lateral)}
                onChange={(e) => set('use_astar', +e.target.value)}
              >
                <option value={0}>Dijkstra</option>
                <option value={1}>A*</option>
              </select>
            </label>
          )}
          {field('progress_timeout_s', '无进展超时 s', Number(p.progress_timeout_s), 1)}
          {d.controller === 'dwb' ? (
            <>
              {field('dwb_sim_time_s', '轨迹预测时间 s')}
              {['纵向', '横向', '旋转'].map((label, i) =>
                i === 1 && (!p.lateral || values.travel_mode === 2)
                  ? null
                  : field(
                      ['vx_samples', 'vy_samples', 'yaw_samples'][i],
                      i === 1 && !values.travel_mode ? '机动时横向采样数' : label + '采样数',
                      p.dwb_samples[i],
                      1,
                    ),
              )}
            </>
          ) : d.controller === 'mppi' ? (
            <>
              {field('mppi_time_steps', '预测步数', Number(p.mppi_time_steps), 1)}
              {field('batch_size', '每轮采样轨迹数', 1000, 1)}
            </>
          ) : (
            field('rpp_lookahead_m', '前视距离 m')
          )}
          {d.low_rtf && <p>低实时率下 DWB 采样数上限为 15 / 7 / 13，MPPI 每轮最多 512 条。</p>}
        </>
      )}
      <button
        disabled={!Object.keys(values).length && (!motion || d.speed === Number(p.forward ?? t.draft.speed))}
        onClick={() =>
          edit({ [section]: {}, ...(motion ? { speed: Number(p.forward ?? t.draft.speed) } : {}) })
        }
      >
        恢复{motion ? '运动' : '导航'}默认参数
      </button>
    </details>
  )
}
