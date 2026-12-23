import { useEffect, useRef, useState } from 'react'
import { createPortal } from 'react-dom'
import { NavigationChoices, Numeric, type Props } from './Workspace'
import NavigationSafety from './NavigationSafety'
import NavigationPreview from './NavigationPreview'
import PlanarLab from './PlanarLab'
import PlanarResults from './PlanarResults'
import NavPresets from './NavPresets'
import { confirmAction } from './confirmAction'
import './navigationWorkbench.css'

const safety = '感知与安全',
  presets = '策略预设'
export default function NavigationWorkbench({
  close,
  ...props
}: Props & { member?: boolean; close: () => void }) {
  const { draft: d, template: t, edit } = props
  const model = d.model === 'original' ? t.original : d.model
  const profile = t.profiles?.[model]
  const dialog = useRef<HTMLDialogElement>(null)
  const [page, select] = useState('全局规划')
  const [query, search] = useState('')
  const values = d.nav_tuning ?? {}
  useEffect(() => {
    const el = dialog.current!
    el.showModal()
    return () => el.close()
  }, [])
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
  return createPortal(
    <dialog
      ref={dialog}
      className="navStudio"
      aria-labelledby="navTitle"
      onCancel={(e) => {
        e.preventDefault()
        close()
      }}
    >
      <header>
        <div>
          <h2 id="navTitle">导航策略工作台</h2>
          <small>
            {model} · {planner} / {d.controller.toUpperCase()} · {Object.keys(values).length}{' '}
            项覆盖（含保留项）
          </small>
        </div>
        <button className="primary" onClick={close}>
          返回车辆设计
        </button>
      </header>
      <div className="navLayout">
        <nav aria-label="策略模块">
          {[...groups, safety, presets, '二维试验场', '二维试验结果'].map((g) => (
            <button
              key={g}
              aria-pressed={!needle && current === g}
              onClick={() => {
                select(g)
                search('')
              }}
            >
              {g}
              {groups.includes(g) && <span>{rows.filter(([, f]) => f.group === g).length}</span>}
            </button>
          ))}
          <NavigationChoices {...props} />
          <button
            type="button"
            disabled={!Object.keys(values).length}
            onClick={async () => {
              if (
                await confirmAction(
                  '还原导航参数？',
                  '将清除当前车辆的全部参数覆盖，包括行驶模式、感知与安全、未启用项。保留算法选择、低实时率设置和已保存的预设。',
                  '全部还原',
                  true,
                )
              )
                edit({ nav_tuning: {} })
            }}
          >
            还原全部导航参数
          </button>
        </nav>
        <section className="navEditor" key={current}>
          <input
            type="search"
            aria-label="搜索规划与控制参数"
            placeholder="搜索当前规划与控制参数 · 名称、参数键或 ROS 路径"
            value={query}
            onChange={(e) => search(e.target.value)}
          />
          {!needle && current === '二维试验场' ? (
            <PlanarLab {...props} />
          ) : !needle && current === '二维试验结果' ? (
            <PlanarResults {...props} />
          ) : !needle && current === safety ? (
            <NavigationSafety {...props} />
          ) : !needle && current === presets ? (
            <NavPresets {...props} />
          ) : (
            <>
              <h3>{needle ? `搜索结果 · ${matches.length}` : current}</h3>
              <p>回车或移出输入框写入当前草稿。范围是软件约束，不是实车标定。重新准备试验后生效。</p>
              {current === '到达与停车' && !needle && (
                <p>
                  此处控制 Nav2
                  到达判定，不修改工位精停验收。停速模式会持续重查位置；动作返回后仍需核对稳定停车。
                </p>
              )}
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
                              {f.binding.includes('FollowPath') && profile.lateral && !values.travel_mode && (
                                <p>机动插件另见 Maneuver，横移参数以机动配置为准。</p>
                              )}
                            </details>
                          </th>
                          <td>
                            {mode && (
                              <select
                                id={id + '-mode'}
                                value={fixed ? 'fixed' : 'auto'}
                                onChange={(e) => (e.target.value === 'auto' ? clear(key) : set(key, initial))}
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
                              aria-label={'恢复默认：' + label}
                              disabled={!(key in values)}
                              onClick={() => clear(key)}
                            >
                              还原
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
                <p>随速度：按纵向速率 × 前视时间计算，受最小和最大距离限制。还原固定距离将恢复随速度模式。</p>
              )}
            </>
          )}
        </section>
        <aside className="navEditor">
          <h3>配置诊断</h3>
          <NavigationPreview draft={d} clear={clear} />
        </aside>
      </div>
    </dialog>,
    document.body,
  )
}
