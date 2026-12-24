import { memo, useState } from 'react'
import { RotateCcw, Route as RouteIcon } from 'lucide-react'
import { NavigationChoices, Numeric, type Props } from './Workspace'
import { Tuning } from './Tuning'
import NavigationSafety from './NavigationSafety'
import NavigationPreview from './NavigationPreview'
import PlanarLab from './PlanarLab'
import PlanarResults from './PlanarResults'
import NavPresets from './NavPresets'
import { confirmAction } from './confirmAction'
import './navigationWorkbench.css'

const safety = '感知与安全',
  presets = '策略预设'
function NavigationWorkbench({
  task,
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
  task: string
}) {
  const { draft: d, template: t, edit } = props
  const model = d.model === 'original' ? t.original : d.model
  const profile = t.profiles?.[model]
  const [page, select] = useState('运动约束')
  const [runSlot, setRunSlot] = useState<HTMLElement | null>(null)
  const [extra, open] = useState('')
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
  const hybrid = d.planner === 'smac' && profile?.minimum_turning_radius !== undefined
  const planner = d.planner === 'navfn' ? 'NavFn' : hybrid ? 'Smac Hybrid' : 'Smac 2D'
  const fixed = values.rpp_lookahead_m !== undefined
  const groups = ['全局规划', '局部控制', '到达与停车', ...(d.controller === 'rpp' ? [] : ['轨迹评分'])]
  const current = page === '轨迹评分' && d.controller === 'rpp' ? '局部控制' : page
  const rows = Object.entries(t.nav_fields).filter(([key, f]) => {
    if (key === 'terminal_range_m' && (props.member || model !== 'differential') && !values[key]) return false
    if (key.startsWith('terminal_') && key !== 'terminal_range_m' && !values.terminal_range_m) return false
    if (!groups.includes(f.group)) return false
    if (f.owner && f.owner !== d.controller && f.owner !== d.planner && !(f.owner === 'hybrid' && hybrid))
      return false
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
    <section className="navStudio projectNavigation" aria-labelledby="navTitle">
      <header>
        <div className="navHeadMain">
          <span className="navHeadIcon">
            <RouteIcon />
          </span>
          <div>
            <h2 id="navTitle">
              {t.name} · {task}
            </h2>
            <small>{model}</small>
          </div>
        </div>
        <div className="navHeadTools">
          <div className="navRunSlot" ref={setRunSlot} />
          <span className="navHeadChip">
            {planner} / {d.controller.toUpperCase()}
          </span>
          <select aria-label="辅助工具" value="" onChange={(e) => open(e.target.value)}>
            <option value="">更多工具</option>
            <option>标准工况</option>
            <option>导入结果</option>
          </select>
        </div>
      </header>
      {visible && extra && (
        <dialog
          className="navAux"
          ref={(node) => {
            if (node && !node.open) node.showModal()
          }}
          onCancel={() => open('')}
        >
          <button style={{ float: 'right' }} onClick={() => open('')}>
            关闭
          </button>
          <h3>{extra}</h3>
          {extra === '标准工况' ? <PlanarLab {...props} /> : <PlanarResults {...props} />}
        </dialog>
      )}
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
          />
        </section>
        <aside className="navEditor strategyInspector">
          <NavigationChoices {...props} />
          <details className="navParams">
            <summary>
              <span>参数调整</span>
              <em data-on={Object.keys(values).length > 0 || undefined}>
                {Object.keys(values).length} 项覆盖
              </em>
            </summary>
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
                placeholder="搜索当前规划与控制参数 · 名称、参数键或 ROS 路径"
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
              <NavPresets {...props} />
            ) : (
              <>
                <div className="navCategoryHead">
                  <h3>{needle ? `搜索结果 · ${matches.length}` : current}</h3>
                  <p>回车或移出输入框写入当前草稿。范围是软件约束，不是实车标定。重新准备试验后生效。</p>
                  {current === '到达与停车' && !needle && (
                    <>
                      <p className="navCategoryNote">
                        按导航停稳时的车身中心与航向核对。工位切入、额外精停不计入原生结果。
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
                                    `${changes}。${index ? '转弯实验：100 Hz 控制，二维理想反馈 200 Hz，参考点与航向分配位置预算，不保证达标。' : '仅作对照，不保证收敛。'}${reset.length ? `还原转弯参数：${reset.join('、')}。` : ''}关闭自研末段插件，保留安全净距。`,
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
                {!profile ? (
                  <p role="alert">缺少车型参数，请重新加载项目。</p>
                ) : (
                  <table>
                    <tbody>
                      {matches.map(([key, f]) => {
                        const initial = Number(profile[key === 'tolerance' ? d.planner + '_tolerance' : key])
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
                          <tr key={key} data-edited={key in values}>
                            <th scope="row">
                              <label htmlFor={mode ? id + '-mode' : id}>{mode ? '前视方式' : label}</label>
                              <small>
                                {key}
                                {f.sweep ? ' · 可扫描' : ''}
                                {key in values ? ' · 草稿覆盖' : ''}
                              </small>
                              <small>
                                {mode ? '固定距离初值' : '默认参考'} · {f.source} ·{' '}
                                {choices ? choices[initial] : `${initial} ${f.unit}`}{' '}
                              </small>
                              {!choices && (
                                <small>
                                  范围 {bounds.join('–')}
                                  {f.step === 2 ? ' · 偶数' : f.step === 1 ? ' · 整数' : ''}
                                </small>
                              )}
                              <details className="navHelp">
                                <summary>调整影响与映射</summary>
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
          </details>
          <details className="navPreview">
            <summary>核对生成配置</summary>
            <NavigationPreview draft={d} clear={clear} />
          </details>
        </aside>
      </div>
    </section>
  )
}

// Pause once on hide, then leave the cached canvas untouched until the next visit.
export default memo(NavigationWorkbench, (prev, next) => !prev.visible && !next.visible)
