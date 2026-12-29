import { lazy, Suspense, useState, useEffect } from 'react'
import { ArrowRight, ArrowLeft, FileBox, Box, Crosshair, Plus, RotateCcw, Trash2 } from 'lucide-react'
import {
  api,
  message,
  errors,
  type Layout,
  type Project,
  type Pair,
  type Scene,
  type Stop,
  type Route,
  type Check,
} from './api'
import { Numeric, type Props } from './Workspace'
import SliceMap from './SliceMap'
import StationFit, { StationGap } from './StationFit'
import './scene.css'
const Engineering = lazy(() => import('./Engineering'))
const UsdView = lazy(() => import('./UsdView'))
type View = 'engineering' | 'alignment' | 'usd'
const degrees = (v: number) => (v * 180) / Math.PI
const mm = (v: number) => v.toFixed(2) + ' mm'
const replace = <T,>(items: T[], index: number, item: T) => items.map((v, i) => (i === index ? item : v))
type Fit = { transform: number[]; errors: number[]; ok: boolean }
export type Survey = { prim: string; world: (number | null)[]; map_xy: number[] }

function StationRule({ stop, save }: { stop: Stop; save: (value: Stop['interface']) => void }) {
  const rule = stop.interface
  const fields = {
    offset_x_mm: '接口前向偏移 mm',
    offset_y_mm: '接口左向偏移 mm',
    normal_mm: '法向公差 mm',
    tangent_mm: '切向公差 mm',
    yaw_deg: '航向公差 °',
    gap_error_mm: '净距误差上限 mm',
  } as const
  const [editing, change] = useState(false)
  return (
    <details className="tuning">
      <summary>工位接口验收 · {rule ? '已配置' : '未标定'}</summary>
      <p>
        以目标车身中心为原点，前为 +X、左为
        +Y。比较同一接口在目标与实测姿态下的偏差，取静止窗口最差值。净距另按到站测量核对。
      </p>
      <p>工艺要求只会加严平台基线，不替代原有位置、航向和 3 mm 净距检查。参数来源由填写人负责核实。</p>
      {editing ? (
        <form
          onSubmit={(e) => {
            e.preventDefault()
            const data = new FormData(e.currentTarget)
            const numbers = Object.fromEntries(
              Object.keys(fields).map((k) => [k, Number(data.get(k))]),
            ) as Record<keyof typeof fields, number>
            save({ ...numbers, source: String(data.get('source')).trim() })
            change(false)
          }}
        >
          <label>
            依据及版本
            <input required pattern=".*\S.*" name="source" maxLength={160} defaultValue={rule?.source} />
          </label>
          {(Object.keys(fields) as (keyof typeof fields)[]).map((k) => (
            <label key={k}>
              {fields[k]}
              <input
                type="number"
                required
                name={k}
                step="any"
                min={k.startsWith('offset') ? -100000 : 0.000001}
                max={k === 'yaw_deg' ? 180 : 100000}
                defaultValue={rule?.[k]}
              />
            </label>
          ))}
          <button type="submit">应用工位要求</button>
          <button type="button" onClick={() => change(false)}>
            取消
          </button>
        </form>
      ) : (
        <>
          {rule && (
            <>
              <p>依据：{rule.source}</p>
              {(Object.keys(fields) as (keyof typeof fields)[]).map((k) => (
                <div key={k}>
                  {fields[k]}：{rule[k]}
                </div>
              ))}
            </>
          )}
          <button type="button" onClick={() => change(true)}>
            {rule ? '修改要求' : '填写工艺要求'}
          </button>
          {rule && (
            <button
              type="button"
              onClick={() => {
                if (confirm('移除该工位的附加验收要求？')) save(null)
              }}
            >
              移除要求
            </button>
          )}
        </>
      )}
    </details>
  )
}
export default function SceneEditor({
  draft: d,
  projects,
  edit,
  template: t,
  check,
  issue,
  survey,
  measure,
  reportScene,
  carIndex,
  selectCar,
  flat,
  toggleFlat,
  taskPanel,
  showTask,
  onShowTask,
  sceneTool,
  viewingUsd,
  useSlice,
  viewUsd,
}: Props & {
  projects: Project[]
  reportScene: (ok: boolean) => void
  carIndex: number
  selectCar: (i: number) => void
  flat: boolean
  toggleFlat: (v: boolean) => void
  taskPanel?: React.ReactNode
  showTask?: boolean
  onShowTask?: (v: boolean) => void
  sceneTool: string
  useSlice: (t: Props['template']) => void
  viewingUsd: boolean
  viewUsd: (v: boolean) => void
  check?: Check
  issue?: string
  survey: Survey[] | null
  measure: (rows: Survey[] | null) => void
}) {
  const [editorTab, setTab] = useState<View>(survey ? 'alignment' : 'engineering')
  const tab: View = viewingUsd ? 'usd' : editorTab
  const [asset, chooseAsset] = useState(t.draft.source)

  const [initial, setInitial] = useState(
    sceneTool === 'stations' || /^stop[0-9]+$/.test(sceneTool)
      ? sceneTool
      : (sceneTool === 'goal' ? 'goal' : 'car') + (d.mode === 'fleet' ? carIndex : 0),
  )
  const show = (dest: View) => {
    viewUsd(false)
    setTab(dest)
    window.scrollTo(0, 0)
  }
  const [scene, load] = useState<Scene>(),
    [loading, wait] = useState(true),
    [error, warn] = useState('')
  const [selected, pick] = useState('NXP01')
  const [pin, setPin] = useState(0),
    [resetFields, reset] = useState(0)
  const [fit, solve] = useState<Fit>(),
    [fitError, reject] = useState('')
  useEffect(() => {
    const ctrl = new AbortController()
    wait(true)
    warn('')
    const timer = setTimeout(
      () =>
        api<Scene>('scene/' + d.source, d.layout ?? null, ctrl.signal)
          .then((data) => {
            if (!ctrl.signal.aborted) {
              load(data)
              wait(false)
            }
          })
          .catch((e) => {
            if (!ctrl.signal.aborted) {
              warn(message(e))
              wait(false)
            }
          }),
      140,
    )
    return () => {
      ctrl.abort()
      clearTimeout(timer)
    }
  }, [d.source, d.layout])
  useEffect(() => {
    if (!scene) return
    const pairs =
      survey ?? d.anchors ?? (t.synthetic ? scene.anchors.map((a) => ({ ...a, world: a.map_xy })) : null)
    solve(undefined)
    reject('')
    if (!pairs || pairs.some((p) => p.world.some((v) => v == null))) return
    const ctrl = new AbortController()
    const id = setTimeout(
      () =>
        api<Fit>('registration', pairs, ctrl.signal)
          .then((result) => {
            if (!ctrl.signal.aborted) solve(result)
          })
          .catch((e) => {
            if (!ctrl.signal.aborted) reject(message(e))
          }),
      160,
    )
    return () => {
      ctrl.abort()
      clearTimeout(id)
    }
  }, [survey, d.anchors, scene, t.synthetic])
  const supplier = d.vehicle_source === 'supplier' && !(d.mode === 'fleet' && d.fleet_plan?.jobs.length)
  useEffect(() => {
    // Readiness depends on the loaded scene, not on which tab is open: staying in
    // alignment or USD must not silently freeze the next-step button.
    reportScene(!!scene && !loading && !error && (!supplier || !!d.robot_plan?.key))
  }, [scene, loading, error, supplier, d.robot_plan?.key, reportScene])

  const count = d.stops?.length ?? 0
  const navigation = (
    <>
      {' '}
      {supplier && (
        <p className="flowNote">
          厂商模型 · {d.robot_plan?.name || '请先在车辆设计中选择文件'}
          。预览显示底盘包络。
          {d.robot_plan?.physical
            ? '运行时由 Isaac Sim 驱动原车关节。'
            : '运行时加载厂商外观，使用等效驱动。'}
        </p>
      )}
      {tab !== 'engineering' && (
        <button onClick={() => show('engineering')}>
          <ArrowLeft />
          返回场景
        </button>
      )}
      {survey && <p role="status">配准尚未应用，请先完成或放弃试算</p>}
    </>
  )
  if (tab === 'usd')
    return (
      <div className="sceneEditor usdScene">
        <div className="usdPageHead">{navigation}<SliceMap key={asset} asset={asset} useMap={useSlice}/></div>
        <Suspense fallback={<p>载入三维引擎…</p>}>
          <UsdView
            asset={asset}
            openFiles={viewingUsd}
            chooseAsset={chooseAsset}
            template={t}
            carIndex={carIndex}
            selectCar={selectCar}
            project={{
              draft: d,
              edit: (patch) => {
                edit(patch)
                if (patch.stops && patch.stops.length > count) {
                  setInitial('stop' + (patch.stops.length - 1))
                  show('engineering')
                }
              },
              template: t,
            }}
            binding={
              !survey && !d.layout && scene && (!d.anchors || fit?.ok)
                ? { matrix: d.anchors ? fit?.transform : scene.map_from_world, grid: scene }
                : undefined
            }
            issue={issue}
            transfer={
              t.synthetic || !scene
                ? undefined
                : (anchors) => {
                    const rows =
                      survey ?? d.anchors ?? scene.anchors.map((a) => ({ ...a, world: [null, null] }))
                    if (!rows.every((p) => anchors[p.prim])) {
                      window.alert('根场景缺少审核锚点，无法带入全部坐标。')
                      return
                    }
                    if (
                      (survey || d.anchors) &&
                      !window.confirm(
                        '用源文件的世界坐标替换当前试算中的世界坐标？地图坐标保留，需另行应用。',
                      )
                    )
                      return
                    solve(undefined)
                    reject('')
                    measure(rows.map((p) => ({ ...p, world: anchors[p.prim] })))
                    show('alignment')
                  }
            }
          />
        </Suspense>
      </div>
    )
  if (!scene)
    return (
      <div className="sceneEditor">
        {navigation}
        <section className="card padded">
          <p>{error || '读取场景与地图…'}</p>
          {error && d.layout && <button onClick={() => edit({ layout: null })}>恢复 FAB 标准布局</button>}
        </section>
      </div>
    )
  const s = scene,
    layout = d.layout ?? s.defaults,
    stops = d.stops ?? []
  const pairs =
    survey ?? d.anchors ?? s.anchors.map((a) => ({ ...a, world: t.synthetic ? a.map_xy : [null, null] }))
  const missing = pairs.filter((p) => p.world.some((v) => v == null)).length
  const maxError = fit ? Math.max(...fit.errors) : 0
  const worst = fit?.errors.indexOf(maxError) ?? -1
  const pair = pairs[pin]
  const patch = (p: Partial<Layout>) => layout && edit({ layout: { ...layout, ...p } })
  const blockIndex = Number(selected.slice(5)) - 1,
    block = layout?.blocks[blockIndex],
    machine = Number(selected.slice(3)) - 1
  const change = (name: string, x: number, y: number, angle?: number) => {
    if (!layout || loading || error) return
    pick(name)
    if (!x && !y && angle === undefined) return
    if (name.startsWith('NXP')) {
      const i = Number(name.slice(3)) - 1,
        [a, b, c] = layout.offsets[i]
      patch({ offsets: replace(layout.offsets, i, [a + x, b + y, angle ?? c]) })
    } else {
      const i = Number(name.slice(5)) - 1,
        b = layout.blocks[i]
      patch({ blocks: replace(layout.blocks, i, { ...b, x: b.x + x, y: b.y + y, yaw: angle ?? b.yaw }) })
    }
  }

  const equipment = layout && (
    <div className="sceneProperties equipmentPanel">
      <section className="equipmentSection">
        <details open>
          <summary>
            <span>
              <b>车间尺寸与通道</b>
              <small>厂房尺寸随参数联动</small>
            </span>
          </summary>
          <div className="equipmentFields">
            <label>静态地图栅格
              <select value={layout.grid_mm ?? 10} onChange={(e) => patch({ grid_mm: e.target.value === '25' ? 25 : 10 })}>
                <option value={10}>10 mm</option>
                <option value={25}>25 mm</option>
              </select>
            </label>
            {(
              [
                ['opening_deg', '开口角 °'],
                ['aisle_mm', '前方通道 mm'],
                ['machine_spacing_mm', '机台间距 mm'],
              ] as const
            ).map(([key, title]) => (
              <Numeric
                key={key}
                label={title}
                value={layout[key]}
                step={key === 'opening_deg' ? 1 : 100}
                set={(n) => patch({ [key]: n })}
              />
            ))}
          </div>
          <p>起点和临时终点为绝对坐标，绑定的工位随机台移动。</p>
        </details>
      </section>
      <section className="equipmentSection">
        <div className="equipmentSectionHead">
          <b>机台与障碍物</b>
          <span>{layout.blocks.length} 个障碍物</span>
        </div>
        <label className="equipmentSelect">
          <span>编辑对象</span>
          <select value={selected} onChange={(e) => pick(e.target.value)}>
            {[
              'NXP01',
              'NXP02',
              'NXP03',
              ...layout.blocks.map((_, i) => 'Block' + String(i + 1).padStart(2, '0')),
            ].map((v) => (
              <option key={v}>{v}</option>
            ))}
          </select>
        </label>
        <div className="equipmentFields">
          {block
            ? (
                [
                  ['x', '中心 X mm'],
                  ['y', '中心 Y mm'],
                  ['w', '长度 mm'],
                  ['h', '宽度 mm'],
                  ['yaw', '旋转 °'],
                ] as const
              ).map(([key, title]) => (
                <Numeric
                  key={key}
                  label={title}
                  value={block[key]}
                  set={(n) =>
                    patch({ blocks: replace(layout.blocks, blockIndex, { ...block, [key]: n }) })
                  }
                />
              ))
            : layout.offsets[machine]?.map((v, j) => (
                <Numeric
                  label={['偏移 X mm', '偏移 Y mm', '旋转角度 °'][j]}
                  key={j}
                  value={v}
                  set={(n) =>
                    patch({
                      offsets: replace(layout.offsets, machine, replace(layout.offsets[machine], j, n)),
                    })
                  }
                />
              ))}
        </div>
        <div className="equipmentActions">
          {block && (
            <button
              className="wide remove"
              onClick={() => {
                patch({ blocks: layout.blocks.filter((_, i) => i !== blockIndex) })
                pick('NXP01')
              }}
            >
              <Trash2 />
              移除障碍物
            </button>
          )}
          <button
            className="wide"
            disabled={layout.blocks.length >= 24}
            onClick={() => {
              patch({
                blocks: [
                  ...layout.blocks,
                  { x: 1200 + layout.blocks.length * 660, y: 1050, w: 480, h: 420, yaw: 0 },
                ],
              })
              pick('Block' + String(layout.blocks.length + 1).padStart(2, '0'))
            }}
          >
            <Plus />
            添加障碍物
          </button>
          <button
            className="wide"
            disabled={!d.layout}
            onClick={() => {
              if (!confirm('恢复标准布局将重置机台并移除自定义障碍物，工位和车辆坐标会保留。继续？')) return
              edit({ layout: null })
              pick('NXP01')
            }}
          >
            <RotateCcw />
            恢复标准布局
          </button>
        </div>
        <p>机台与障碍物高 2 m。生成独立场景，不改原始文件。</p>
      </section>
    </div>
  )
  const stopPanel = (idx: number, index: (i: number) => void, center?: number[]) => {
    const stop = stops[idx]
    const single = (d.mode ?? 'single') === 'single'
    const route = single ? d.route : null
    const activeStops = route ? stops.filter((s) => route.ids.includes(s.id)) : stops
    const entryEnabled = stop && d.mode !== 'fleet' &&
      (route ? route.ids.includes(stop.id) : (!single || !d.single_goal)) &&
      activeStops.every((s) => !!s.goal_center_map || (s.side ?? 'front') === 'front')
    const referenced = (id: string) =>
      d.fleet_plan?.standby === id ||
      d.route?.ids.includes(id) ||
      d.fleet_plan?.routes?.some((r) => r?.ids.includes(id))
    const updateStop = (p: Partial<Stop>) => {
      const next = replace(stops, idx, { ...stop, ...p })
      if (p.id === undefined || !referenced(stop.id)) return edit({ stops: next })
      if (stops.some((s, k) => k !== idx && s.id === p.id)) return
      const rename = (r?: Route | null) =>
        r ? { ...r, ids: r.ids.map((id) => (id === stop.id ? p.id! : id)) } : null
      edit({
        stops: next,
        route: rename(d.route),
        fleet_plan: d.fleet_plan
          ? {
              ...d.fleet_plan,
              standby: d.fleet_plan.standby === stop.id ? p.id : d.fleet_plan.standby,
              routes: d.fleet_plan.routes?.map(rename),
            }
          : null,
      })
    }

    const fit = t.synthetic && (d.mode ?? 'single') === 'single' && stops.some((s) => s.face) && (
      <StationFit draft={d} edit={edit} />
    )
    const newStop = () => {
      if (stops.length >= 24 || !s.roots.length) return
      let i = 1
      while (stops.some((v) => v.id === 'S' + i)) i++
      const created = {
        id: 'S' + i,
        gap_mm: Math.max(150, (d.static_clearance_m ?? t.clearance) * 1000 + 50),
        side: 'front',
        machine_root: s.roots[0],
        station_map: [...d.goal],
      }
      index(stops.length)
      edit({ stops: [...stops, created] })
    }
    return (
      <div className="sceneProperties">
        {!stop && (
          <>
            {' '}
            {t.site && single ? (
              <p>搜索只使用现场二维地图，无需 USD。加入后可在地图上拖动自由工位，或在属性中修改名称和朝向。</p>
            ) : <p>自由点适合通道和等待区，机台工位适合对接设备。</p>}
            {t.synthetic || (t.site && single && !s.roots.length) ? null : !s.roots.length ? (
              <p>当前场景未配置已审核机台，不能添加表面工位。</p>
            ) : (
              <button className="wide" disabled={loading || !!error || stops.length >= 24} onClick={newStop}>
                新增机台工位
                <Plus />
              </button>
            )}
            {fit}
            {t.synthetic && !stops.length && (
              <div className="quickStops">
                <small>按机台面创建，初始间距 {s.faces[0]?.gap_mm} mm。添加后可核对进出空间。</small>
                <div className="fields">
                  {[6, 12].map((n) => (
                    <button
                      key={n}
                      disabled={loading || !!error}
                      onClick={() => {
                        const group = s.faces.filter((_, i) => n === 12 || i % 2 === 0)
                        index(0)
                        edit({
                          stops: group.map((f) => ({
                            id: f.id,
                            face: f.id,
                            side: 'front',
                            gap_mm: f.gap_mm,
                          })),
                        })
                      }}
                    >
                      添加 {n} 个工位
                    </button>
                  ))}
                </div>
              </div>
            )}
          </>
        )}
        {stop && (
          <>
            {' '}
            <label>
              工位名称或编号
              <input
                key={idx + stop.id}
                defaultValue={stop.id}
                maxLength={48}
                onKeyDown={(e) => {
                  if (e.key === 'Enter') e.currentTarget.blur()
                }}
                onBlur={(e) => {
                  const id = e.target.value.trim()
                  if (
                    !/^[一-鿿A-Za-z0-9_][一-鿿A-Za-z0-9_-]*$/.test(id) ||
                    stops.some((v, i) => i !== idx && v.id === id)
                  ) {
                    e.target.value = stop.id
                    alert('请使用不重复的中文、字母、数字或下划线，名称中间也可使用短横线。')
                    return
                  }
                  if (id !== stop.id) updateStop({ id })
                }}
              />
            </label>
            {stop.goal_center_map ? (
              <p>自由工位按车辆中心及朝向验收。</p>
            ) : (
              <>
                <button
                  disabled={!center}
                  onClick={() => {
                    if (confirm('改为自由点后仅验收停车位置和朝向，解除机台净距要求。继续？'))
                      edit({
                        stops: replace(stops, idx, {
                          id: stop.id,
                          gap_mm: stop.gap_mm,
                          goal_center_map: center!,
                        }),
                      })
                  }}
                >
                  改为自由停车点
                </button>
                {t.synthetic ? (
                  <label>
                    绑定机台面
                    <select
                      value={stop.face ?? ''}
                      onChange={(e) => updateStop({ face: e.target.value, interface: null })}
                    >
                      {s.faces.map((v) => (
                        <option key={v.id} value={v.id}>
                          {v.id} · {v.machine_root.split('/').slice(-2).join('/')}
                        </option>
                      ))}
                    </select>
                  </label>
                ) : (
                  <>
                    <label>
                      已审核机台
                      <select
                        value={stop.machine_root ?? ''}
                        onChange={(e) => updateStop({ machine_root: e.target.value, interface: null })}
                      >
                        {s.roots.map((r) => (
                          <option key={r}>{r}</option>
                        ))}
                      </select>
                    </label>
                    {stop.station_map?.map((v, i) => (
                      <Numeric
                        key={i}
                        label={['机台表面 X m', '机台表面 Y m', '车头朝向 °'][i]}
                        value={i === 2 ? degrees(v) : v}
                        step={i === 2 ? 1 : 0.001}
                        set={(n) =>
                          updateStop({
                            station_map: replace(stop.station_map!, i, i === 2 ? (n * Math.PI) / 180 : n),
                          })
                        }
                      />
                    ))}
                    <label>
                      停靠车面
                      <select
                        value={stop.side}
                        onChange={(e) => {
                          const side = e.target.value
                          edit({
                            stops: replace(stops, idx, { ...stop, side, interface: null }),
                            ...(entryEnabled && side !== 'front' ? { entry_mm: null } : {}),
                          })
                        }}
                      >
                        {Object.entries({ front: '前', rear: '后', left: '左', right: '右' }).map(
                          ([v, k]) => (
                            <option key={v} value={v}>
                              {k}侧
                            </option>
                          ),
                        )}
                      </select>
                    </label>
                  </>
                )}
                <StationRule key={stop.id} stop={stop} save={(value) => updateStop({ interface: value })} />
                <Numeric label="车体包络至机台面 mm" value={stop.gap_mm} set={(gap_mm) => updateStop({ gap_mm })} />
                <StationGap gap={stop.gap_mm} clearance={(d.static_clearance_m ?? t.clearance) * 1000} />
                {fit}
              </>
            )}
            {entryEnabled ? (
              <>
                <label className="toggle">
                  <input
                    type="checkbox"
                    checked={d.entry_mm != null}
                    onChange={(e) => edit(e.target.checked ? { entry_mm: 250, precision_stop: true } : { entry_mm: null })}
                  />
                  自定义首选切入距离（全项目共用，同时开启到站精停）
                </label>
                <p className="help">
                  {stop.goal_center_map && route && '二维精停巡回按车头方向直线进站，自动从 80 mm 起找最短可行距离，上限 250 mm。单独指定一站时默认直达。中途站另查倒车和转向空间，末站停留，返回起点直接导航。'}
                  {stop.goal_center_map && !route && '逐站复位时自由点默认直达。自定义后与机台工位共用切入和退站空间检查，每趟从起点出发，到站停留。'}
                  {!stop.goal_center_map && '二维预演开启到站精停后，前侧机台工位默认从 250 mm 开始检查切入和退站空间。'}
                  自定义距离为 80–600 mm，步长 10 mm，空间不足时会尝试缩短。
                </p>
                {d.entry_mm != null && (
                  <Numeric
                    label="首选切入距离 mm"
                    step={10}
                    bounds={[80, 600]}
                    value={d.entry_mm}
                    set={(entry_mm) => edit({ entry_mm })}
                  />
                )}
              </>
            ) : (
              <p className="help">
                请在工位任务中选择当前工位。自定义切入距离要求所选机台均为前侧停靠，车队不使用该设置。
              </p>
            )}
          </>
        )}
      </div>
    )
  }
  if (tab === 'engineering')
    return (
      <div className="sceneEditor">
        {navigation}
        {error ? (
          <>
            <p className="alert">{error} · 请修正设备参数</p>
            <section className="card inspector">{equipment}</section>
          </>
        ) : (
          <Suspense fallback={<p>读取画布…</p>}>
            <Engineering
              utilities={
                <>
                  <button
                    onClick={() => {
                      chooseAsset(t.draft.source)
                      show('usd')
                    }}
                  >
                    <FileBox />
                    查看 USD
                  </button>
                  {!t.synthetic && (
                    <button onClick={() => show('alignment')}>
                      <Crosshair />
                      地图配准
                    </button>
                  )}
                </>
              }
              carIndex={carIndex}
              selectCar={selectCar}
              flat={flat}
              toggleFlat={toggleFlat}
              taskPanel={taskPanel}
              showTask={showTask}
              onShowTask={onShowTask}
              addingCar={sceneTool === 'vehicle'}
              draft={d}
              edit={edit}
              template={t}
              projects={projects}
              scene={scene}
              initial={initial}
              equipment={equipment}
              moveEquipment={change}
              stopPanel={stopPanel}
              matrix={d.anchors ? (fit?.ok ? fit.transform : undefined) : scene.map_from_world}
            />
          </Suspense>
        )}
      </div>
    )
  const setPair = (p: Partial<Survey>) => {
    reject('')
    measure(replace(pairs, pin, { ...pair, ...p }))
    solve(undefined)
  }
  const {
      width: w,
      height: h,
      origin: [ox, oy],
    } = s,
    unit = w / 850
  const pos = (v: number[]) => `translate(${v[0] - ox} ${h - v[1] + oy})`
  return (
    <div className="sceneEditor">
      {navigation}
      <div className="workspace">
        <div>
          <section className="card">
            <div className="bar">
              <h3>
                <Box />
                锚点地图
              </h3>
              <small>
                {loading ? '更新中…' : error ? '上次有效布局' : `${(s.resolution * 1000).toFixed(1)} mm / 格`}
              </small>
            </div>
            <div className="board">
              {' '}
              <svg
                viewBox={`0 0 ${w} ${h}`}
                aria-label="场景平面图"
                onClick={(e) => {
                  const p = new DOMPoint(e.clientX, e.clientY).matrixTransform(
                    e.currentTarget.getScreenCTM()!.inverse(),
                  )
                  const x = +(p.x + ox).toFixed(5),
                    y = +(h - p.y + oy).toFixed(5)
                  if (loading || error) return
                  if (t.synthetic) return
                  if (tab === 'alignment' && pair) setPair({ map_xy: [x, y] })
                }}
              >
                <image
                  href={'data:image/png;base64,' + s.png}
                  width={w}
                  height={h}
                  preserveAspectRatio="none"
                />
                {tab === 'alignment' &&
                  pairs.map((a, i) => (
                    <g
                      key={a.prim}
                      transform={pos(a.map_xy)}
                      onClick={(e) => {
                        e.stopPropagation()
                        setPin(i)
                      }}
                      style={{ cursor: 'pointer' }}
                    >
                      <circle
                        r={unit * (i === pin ? 17 : 14)}
                        fill={i === pin ? '#0058b0' : '#86868b'}
                        stroke="white"
                        strokeWidth={unit * (i === pin ? 3 : 2)}
                      />
                      <text textAnchor="middle" fontSize={unit * 15} y={unit * 5} fill="white">
                        {i + 1}
                      </text>
                    </g>
                  ))}
              </svg>
            </div>
          </section>
          <section className="card preflight">
            <h3>
              {survey
                ? '配准尚未应用'
                : error
                  ? '布局未应用'
                  : d.mode === 'fleet'
                    ? '车队空间请在场景画布核对'
                    : check
                      ? '场景输入预检通过'
                      : issue
                        ? '请调整配置'
                        : '校验中…'}
            </h3>
            {(error || issue) && <div className="alert">{error || errors[issue!] || issue}</div>}
            {tab === 'alignment' && (
              <>
                <p>配准模型：地图坐标 = 旋转 × 世界坐标 + 平移。仅拟合平面刚体变换，所有点误差须 ≤ 2 mm。</p>
                {fit && (
                  <div className="blocks">
                    {['X 平移', 'Y 平移', '旋转', '最大残差'].map((name, i) => (
                      <div key={name}>
                        <small>{name}</small>
                        <strong>
                          {i === 3
                            ? mm(Math.max(...fit.errors))
                            : i === 2
                              ? degrees(fit.transform[2]).toFixed(4) + '°'
                              : fit.transform[i].toFixed(5) + ' m'}
                        </strong>
                      </div>
                    ))}
                  </div>
                )}
                {fitError && <p className="alert">{fitError}</p>}
                <div className="table">
                  <table>
                    <thead>
                      <tr>
                        <th>锚点</th>
                        <th>世界 X / Y</th>
                        <th>地图 X / Y</th>
                        <th>残差</th>
                      </tr>
                    </thead>
                    <tbody>
                      {pairs.map((v, i) => (
                        <tr key={i}>
                          <td>
                            <button onClick={() => setPin(i)}>
                              {i + 1} · {v.prim}
                            </button>
                          </td>
                          <td>{v.world.map((a) => a ?? '—').join(' / ')}</td>
                          <td>{v.map_xy.join(' / ')}</td>
                          <td>{fit ? mm(fit.errors[i]) : '—'}</td>
                        </tr>
                      ))}
                    </tbody>
                  </table>
                </div>
              </>
            )}
          </section>
        </div>
        <section className="card inspector">
          {tab === 'alignment' && (
            <div>
              {!t.synthetic && (
                <button className="wide" onClick={() => show('usd')}>
                  前往现场查看锚点 <ArrowRight />
                </button>
              )}
              <h3>
                <Crosshair />
                坐标配准
              </h3>
              <label>
                锚点
                <select value={pin} onChange={(e) => setPin(+e.target.value)}>
                  {pairs.map((a, i) => (
                    <option key={a.prim} value={i}>
                      {i + 1} · {a.prim}
                    </option>
                  ))}
                </select>
              </label>
              {t.synthetic ? (
                <p>FAB 的 USD 与栅格从同一几何生成，坐标系相同。此处为设计值自检，不是现场测量。</p>
              ) : (
                pair && (
                  <>
                    <p>输入该 Prim 的实测世界坐标，单位 m。地图点选仅作粗定位，请按测量值细调。</p>
                    {(['world', 'map_xy'] as const).map((k) => (
                      <div className="fields" key={pin + k + resetFields}>
                        {['X', 'Y'].map((axis, i) => (
                          <label key={axis}>
                            {k === 'world' ? '世界' : '地图'} {axis}
                            <input
                              type="number"
                              step="0.001"
                              defaultValue={pair[k][i] ?? ''}
                              key={k === 'map_xy' ? pair[k][i] : axis}
                              onKeyDown={(e) => {
                                if (e.key === 'Enter') e.currentTarget.blur()
                              }}
                              onBlur={(e) => {
                                const input = e.currentTarget
                                if (k === 'map_xy' && input.value === '') {
                                  input.value = String(pair.map_xy[i])
                                  return
                                }
                                const next = input.value === '' ? null : input.valueAsNumber
                                if (next === pair[k][i]) return
                                if (k === 'world') setPair({ world: replace(pair.world, i, next) })
                                else if (next !== null) setPair({ map_xy: replace(pair.map_xy, i, next) })
                              }}
                            />
                          </label>
                        ))}
                      </div>
                    ))}
                    {!survey ? (
                      <p>{d.anchors ? '配准已应用，请保存项目。' : '沿用原场景配准。'}</p>
                    ) : missing ? (
                      <p className="alert">
                        还有 {missing} 个锚点缺少世界坐标。请逐个填写，或返回现场从 USD 读取。
                      </p>
                    ) : fitError ? (
                      <p className="alert">{fitError}</p>
                    ) : !fit ? (
                      <p role="status">正在计算配准误差…</p>
                    ) : fit.ok ? (
                      <p className="fitReady" role="status">
                        最大误差 {mm(maxError)}，符合 ≤ 2 mm 要求，可以应用。
                      </p>
                    ) : (
                      <div className="alert" role="alert">
                        最大误差{' '}
                        {maxError > 2 && maxError < 2.005 ? '略高于 2 mm' : mm(maxError) + '，超过 2 mm'}
                        。请核对第 {worst + 1} 个锚点。
                        {pin !== worst && <button onClick={() => setPin(worst)}>定位误差最大的锚点</button>}
                      </div>
                    )}
                    <button
                      className="primary wide"
                      disabled={!fit?.ok || !survey}
                      onClick={() => {
                        edit({ anchors: survey as Pair[] })
                        measure(null)
                        show('engineering')
                      }}
                    >
                      应用配准
                    </button>
                    {survey && (
                      <button
                        className="wide"
                        onClick={() => {
                          measure(null)
                          reset((n) => n + 1)
                        }}
                      >
                        放弃本次试算
                      </button>
                    )}
                    <button
                      className="wide"
                      onClick={() => {
                        measure(null)
                        edit({ anchors: null })
                        setPin(0)
                        reset((n) => n + 1)
                      }}
                    >
                      恢复原配置
                    </button>
                    <p>
                      机台位置、起终点和审查探针均按地图坐标保存，变更后须重新核对。仿真启动时会复核场景对象。
                    </p>
                  </>
                )
              )}
            </div>
          )}
        </section>
      </div>
    </div>
  )
}
