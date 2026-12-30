import {removeVehicle} from './sceneActions'
import { Capacity } from './Capacity'
import { driveLabel, mappingIssue } from './JointMapping'
import { PhysicsFields, clean, defaults } from './PhysicalProfile'
import RouteEditor, { countVisits } from './RouteEditor'
import { Numeric } from './Workspace'
import { useState } from 'react'
import { Users, Pencil, Trash2, Route as RouteIcon } from 'lucide-react'
import { api, message, models, type Draft, type VehicleProfile } from './api'
function Prepare({
  url,
  body,
  runPrepared,
}: {
  url: string
  body: unknown
  runPrepared?: (id: string) => void
}) {
  const [created, remember] = useState('')
  const [failed, fail] = useState(false)
  const [result, set] = useState(''),
    [busy, wait] = useState(false)
  return (
    <>
      {url === 'fleet' && (
        <button
          disabled={busy}
          onClick={async () => {
            fail(false)
            remember('')
            wait(true)
            set('')
            try {
              const rows = await api<
                {
                  robot: string
                  model: string
                  planner: string
                  controller: string
                  visits?: number
                  wait_for: string[]
                }[]
              >('fleet/check', body)
              set(
                '全队预检通过，尚未创建试验。\n' +
                  rows
                    .map((r) =>
                      [
                        r.robot,
                        models[r.model],
                        r.planner.toUpperCase(),
                        r.controller.toUpperCase(),
                        r.visits ? r.visits + ' 段' : '',
                        r.wait_for.length ? '等待 ' + r.wait_for.join('、') : '',
                      ].join(' '),
                    )
                    .join('\n'),
              )
            } catch (e) {
              fail(true)
              set(
                message(e)
                  .replace('unsafe parking or staging positions:', '起点或终点空间重叠：')
                  .replace(
                    'RPP does not command lateral motion; use MPPI or DWB for holonomic vehicles',
                    '全向底盘请使用 MPPI 或 DWB',
                  ),
              )
            } finally {
              wait(false)
            }
          }}
        >
          全队预检
        </button>
      )}
      <p
        className={failed ? 'alert' : undefined}
        role="status"
        style={{ whiteSpace: 'pre-line', overflowWrap: 'anywhere' }}
      >
        {result}
      </p>
      {failed ? (
        <p>在「场景与任务」中核对位置与路线，然后重新预检。</p>
      ) : (
        <p>准备后前往「仿真运行」，确认后启动。</p>
      )}
      <button
        className="primary"
        disabled={busy || failed}
        onClick={async () => {
          remember('')
          wait(true)
          set('')
          try {
            const id = (await api<string>(url, body)).split('/').at(-1)!
            remember(id)
            set('已准备试验 · ' + id)
          } catch (e) {
            set(message(e))
          } finally {
            wait(false)
          }
        }}
      >
        {busy ? '校验中…' : url === 'fleet' ? '准备车队试验' : '准备 PhysX 试验'}
      </button>
      {created && runPrepared && (
        <button className="primary" onClick={() => runPrepared(created)}>
          前往仿真运行 · {created}
        </button>
      )}
    </>
  )
}
export function Bench({
  name,
  runPrepared,
  physics,
}: {
  name: string
  runPrepared: (id: string) => void
  physics?: Record<string, number>
}) {
  const [params, set] = useState(() => clean(physics ?? defaults))
  return (
    <details>
      <summary>PhysX 轮速跟踪试验</summary>
      <p>
        {physics ? '已载入该试验准备时保存的厂商物理属性。' : '示例值须按实车复核。'}使用已验收轮速记录，在
        Isaac Sim 中驱动等效刚体。调整此处参数不会修改原项目。
      </p>
      <PhysicsFields values={params} set={set} />
      {Object.values(params).every(Number.isFinite) ? (
        <Prepare
          key={JSON.stringify(params)}
          runPrepared={runPrepared}
          url={'physics/' + encodeURIComponent(name)}
          body={params}
        />
      ) : (
        <p>请填写所有已启用的参数。</p>
      )}
    </details>
  )
}
export function snapshot({
  design_physics = null,
  vehicle_source = 'design',
  robot_plan = null,
  model,
  size,
  speed,
  structure = null,
  vendor = null,
  planner,
  controller,
  motion = {},
  nav_tuning = {},
}: Draft): VehicleProfile {
  return {
    design_physics,
    vehicle_source,
    robot_plan,
    model,
    size,
    speed,
    structure,
    vendor,
    planner,
    controller,
    motion,
    nav_tuning,
  }
}
export function Fleet({
  carIndex: index,
  selectCar: select,
  arrange,
  review,
  runPrepared,
  draft,
  edit,
  template,
  editVehicle,
  prepareFleet,
}: import('./Workspace').Props & {
  carIndex: number
  selectCar: (i: number) => void
  arrange: (tool: string) => void
  review: boolean
  runPrepared: (id: string) => void
  editVehicle: () => void
  prepareFleet?: () => void
}) {
  const plan = draft.fleet_plan ?? { jobs: [], zones: [], auto: false, dispatch: 'async' as const }
  const { jobs, zones, auto } = plan
  const profiles =
    plan.profiles?.map((v) => ({
      vehicle_source: 'design' as const,
      robot_plan: null,
      design_physics: null,
      ...v,
    })) ?? jobs.map(() => snapshot(draft))
  const routes = plan.routes ?? jobs.map(() => null)
  const set = (jobs: number[][], next = profiles, visits = routes) =>
    edit({ fleet_plan: { ...plan, jobs, profiles: next, routes: visits } })
  const selected = Math.min(index, jobs.length - 1)
  const title = (m: VehicleProfile) =>
    (m.vehicle_source === 'supplier'
      ? (m.robot_plan?.name || '待选厂商车') + ' · ' + driveLabel(m) + ' · '
      : m.design_physics
        ? '自建 PhysX · '
        : '') + (m.vendor?.product || models[m.model === 'original' ? template.original : m.model] || m.model)
  const toggle = (auto: boolean) => edit({ fleet_plan: { ...plan, profiles, auto } })
  const supply = !!plan.supply
  const supplyLabel = jobs.length === 5 && template.site ? '五车模拟补料' : '双车补料'
  const roles = ['取料位', '近端等候位 H1', '受控交接位 H2', '退出待命位']
  const ids = routes[1]?.ids ?? []
  const itinerary = jobs.length >= 2 && (
    <section className="fleetSequence" aria-label="车队到站顺序">
      <strong>车队到站顺序</strong>
      <small>每行显示一圈。横向位置表示站序，不表示实际耗时。</small>
      <div className="fleetSequenceRows">
        {jobs.map((job, i) => {
          const route = routes[i]
          const names = route ? [...route.ids, ...(route.return_home ? ['回起点'] : [])] : plan.missing_goals?.includes(i)?['终点待放置']:[`临时终点 (${job[3].toFixed(2)}, ${job[4].toFixed(2)})`]
          return <button key={i} disabled={review} aria-pressed={!review && i === selected} onClick={() => select(i)}>
            <b>车 {i+1} · {route?.cycles ?? 1} 圈</b>
            {names.map((name,j) => <span key={j} title={name}>{j+1}　{name}</span>)}
          </button>
        })}
      </div>
    </section>
  )
  if (review)
    return (
      <section className="card padded">
        <h3>2 · 检查车队 · {supply ? supplyLabel : plan.dispatch === 'async' ? '异步巡回' : '分轮调度'}</h3>
        {itinerary}
        <p>全队预检会逐车核对车型、起终点和路线，检查停车空间是否重叠。</p>
        {profiles.map((m, i) => (
          <div className="fleetReview" key={i}>
            <b>
              车 {i + 1} · {title(m)} · {m.planner} / {m.controller}
            </b>
            <small>
              {plan.missing_starts?.includes(i)?'起点待放置':`起点 (${jobs[i].slice(0,2).map(v=>v.toFixed(2)).join(', ')}) m`}
              {!routes[i]&&(plan.missing_goals?.includes(i)?' → 终点待放置':` → 目标 (${jobs[i].slice(3,5).map(v=>v.toFixed(2)).join(', ')}) m`)}
            </small>
            <p>
              {routes[i]
                ? routes[i]!.ids.join(' → ') +
                  ' · ' +
                  routes[i]!.cycles +
                  ' 圈' +
                  (routes[i]!.return_home ? ' · 回起点' : '')
                : '临时终点'}
            </p>
          </div>
        ))}
        {supply && (
          <p>
            A 车等待 B 完成补料后恢复作业。B 车依次访问 {ids.join(' → ')}
            {plan.standby ? '，备用位 · ' + plan.standby : ''}，运行时需人工回执。
          </p>
        )}
        {!supply && <Capacity key={'capacity:' + JSON.stringify(draft)} draft={draft} run={runPrepared} />}
        {jobs.length < 2 && (
          <>
            <p>当前只有一辆车，至少布置两台车才能准备车队试验。</p>
            <button className="primary" onClick={() => arrange('vehicle')}>
              去场景添加第二辆车
            </button>
          </>
        )}
        {jobs.length >= 2 && (
          <>
            <button className="primary" onClick={prepareFleet} disabled={!prepareFleet}>
              准备车队试验
            </button>
            <p className="flowHint">准备会先保存当前项目版本，再生成试验。完成后可进入仿真运行。</p>
          </>
        )}
      </section>
    )
  if (jobs.length < 2)
    return (
      <section className="card padded fleetFlow">
        <h3>先布置第二辆车</h3>
        <p>
          {jobs.length ? '已保留车 1 的起点和任务。' : '将保留当前车辆作为车 1。'}
          在场景里点选另一处起点，再为两辆车分配不同的终点。
        </p>
        <button className="primary" onClick={() => arrange('vehicle')}>
          去场景添加车辆
        </button>
      </section>
    )
  return (
    <section className="card padded fleetFlow">
      <div className="fleetHead">
        <div>
          <h3>车队任务 · {supply ? supplyLabel : plan.dispatch === 'async' ? '异步巡回' : '分轮调度'}</h3>
          <p>选择车号，分别设置目的地和圈数。</p>
        </div>
        <span className="fleetBadge">
          <Users />
          {profiles.length} 车
        </span>
      </div>
      {itinerary}
      {template.site && <p className="flowHint">连续巡回预演支持 2–5 辆车。选择命名自由工位，按分轮调度设置路线，再到「导航预演」启用全队精停。五车须启用自动通道，短路线默认增加同步精停，也可在巡回面板选择到站后驻车，换位须配置安全退让位并增加退让轮。双车和五车补料预演仅模拟回执。</p>}
      <div className="fleetList">
        {profiles.map((m, i) => (
          <button key={i} aria-pressed={selected === i} onClick={() => select(i)}>
            <span className="fleetCarNo">{i + 1}</span>
            <span className="fleetCarText">
              <b>
                <RouteIcon />
                {title(m)}
              </b>
              <small>
                {m.planner.toUpperCase()} / {m.controller.toUpperCase()} ·{' '}
                {routes[i] ? countVisits(routes[i]!) + ' 段' : '单目标'}
              </small>
            </span>
          </button>
        ))}
      </div>
      {jobs.map((row, i) => {
        if (i !== selected) return null
        const m = profiles[i]
        return (
          <fieldset key={i} className="memberConfig">
            <legend>
              车辆 {i + 1} · robot{String(i + 1).padStart(2, '0')}
            </legend>
            {mappingIssue(m, template.original) && (
              <p className="alert">{mappingIssue(m, template.original)}</p>
            )}
            <div className="memberSummary">
              <small>
                {title(m)} · {m.size.join(' × ')} mm · {m.speed} m/s
              </small>
              <div className="memberActions">
                <button onClick={editVehicle}>
                  <Pencil />
                  编辑车型
                </button>
                <button
                  className="dangerAction"
                  onClick={() => removeVehicle(draft, i, edit, select)}
                >
                  <Trash2 />
                  删除车辆
                </button>
              </div>
            </div>
            {!supply && (
              <RouteEditor
                arrange={arrange}
                fleet
                goal={jobs[i]?.slice(3, 6)}
                missingGoal={plan.missing_goals?.includes(i)}
                stops={draft.stops ?? []}
                route={routes[i]}
                change={(r) =>
                  set(
                    jobs,
                    profiles,
                    routes.map((v, k) => (k === i ? r : v)),
                  )
                }
              />
            )}

            <Numeric
              label="调度优先级"
              value={row[6]}
              step={1}
              set={(n) => set(jobs.map((r, k) => (k === i ? [...r.slice(0, 6), n] : r)))}
            />
          </fieldset>
        )
      })}
      <label>
        调度方式
        <select
          disabled={supply}
          value={plan.dispatch ?? 'rounds'}
          onChange={(e) =>
            edit({ fleet_plan: { ...plan, profiles, dispatch: e.target.value as 'async' | 'rounds' } })
          }
        >
          <option value="async">异步巡回 · 每车独立发车</option>
          <option value="rounds">分轮调度 · 全轮验收后发车</option>
        </select>
      </label>
      <p>
        {supply
          ? '补料按取料、准入、双方交接和待命位预约顺序放行。'
          : plan.dispatch === 'async'
            ? '本车停稳并通过到站检查后直接前往下一站。目标被占用时仅相关车辆等待。全程结束后统一验收。'
            : '本轮车辆全部验收后，再派发下一轮。'}
      </p>
      <details className="flowExtra" open={supply}>
        <summary>{supplyLabel}{supply ? ' · 已启用' : '（可选）'}</summary>{' '}
        <label>
          <input
            type="checkbox"
            checked={supply}
            disabled={!supply && ((jobs.length !== 2 && !(template.site && jobs.length === 5)) || (draft.stops?.length ?? 0) < 4)}
            onChange={(e) => {
              if (e.target.checked) {
                if (
                  routes.some(Boolean) &&
                  !confirm('将替换当前路线。A 使用临时终点，B 按四个工位执行一次补料。继续？')
                )
                  return
                edit({
                  fleet_plan: {
                    ...plan,
                    profiles,
                    supply: true,
                    auto: jobs.length === 5 || plan.auto,
                    dispatch: 'async',
                    routes: [
                      null,
                      { ids: draft.stops!.slice(0, 4).map((s) => s.id), cycles: 1, return_home: false },
                      ...jobs.slice(2).map(() => null),
                    ],
                  },
                })
              } else edit({ fleet_plan: { ...plan, profiles, standby: null, supply: false } })
            }}
          />
          {jobs.length === 5 ? '五车模拟补料 · 车 3–5 首轮前往临时终点，随后驻车' : '双车补料 · 正式试验人工回执'}
        </label>
        {supply ? (
          <>
            <label>
              回执来源
              <select
                value={plan.receipt_source ?? 'simulated'}
                onChange={(e) => edit({ fleet_plan: { ...plan, receipt_source: e.target.value as 'simulated' | 'operator' } })}
              >
                <option value="simulated">模拟回执 · 可运行二维预演</option>
                <option value="operator">人工回执 · 当前本地预演未接入</option>
              </select>
            </label>
            {plan.receipt_source === 'operator' && <p className="alert">人工回执需要外部物料系统适配。当前只能保存配置，不能启动本地补料预演。</p>}
            <p>
              车 1 为 A，在起点作业，B 退出后才前往临时终点。车 2 为
              B，按下列顺序停靠。可增加一个备用待命位，在交接后选择可用位置。关闭补料后会保留路线并取消交接等待。
            </p>
            <label>
              备用待命位 W2
              <select
                value={plan.standby ?? ''}
                onChange={(e) => edit({ fleet_plan: { ...plan, standby: e.target.value || null } })}
              >
                <option value="">不设置</option>
                {draft.stops
                  ?.filter((s) => !ids.includes(s.id))
                  .map((s) => (
                    <option key={s.id}>{s.id}</option>
                  ))}
              </select>
            </label>
            {roles.map((role, j) => (
              <label key={role}>
                {role}
                <select
                  value={ids[j]}
                  onChange={(e) => {
                    const next = ids.slice()
                    const k = next.indexOf(e.target.value)
                    if (k >= 0) next[k] = ids[j]
                    next[j] = e.target.value
                    set(jobs, profiles, [null, { ids: next, cycles: 1, return_home: false }, ...jobs.slice(2).map(() => null)])
                  }}
                >
                  {(draft.stops ?? []).map((s) => (
                    <option disabled={plan.standby === s.id} key={s.id}>
                      {s.id}
                    </option>
                  ))}
                </select>
              </label>
            ))}
          </>
        ) : (
          <small>添加两辆车{template.site && '或五辆车'}并创建至少四个工位后可配置补料。</small>
        )}
      </details>
      <details className="flowExtra">
        <summary>
          交通区（{zones.length}） · 退让位（{plan.bays?.length ?? 0}）与全队设置
        </summary>
        <p>已进入区域的车辆先行。等待超过 6 秒的车辆优先排队，同向车辆仍需保持安全间距。</p>
        {plan.bays?.length ? (
          <>
            <p>相互阻塞时可前往空闲退让位，确认通道腾空后继续原任务。全队预检将核对停车空间。</p>
            {plan.bays.map(([x, y, a], i) => (
              <small key={i}>
                退让位 {i + 1} · ({x.toFixed(2)}, {y.toFixed(2)}) m · {((a * 180) / Math.PI).toFixed(1)}°
                <br />
              </small>
            ))}
          </>
        ) : (
          <p>尚未设置退让位。若需要车辆在会车受阻时主动驶离通道，请在「场景与任务」中放置退让位。</p>
        )}
        <label>
          <input type="checkbox" checked={auto} onChange={(e) => toggle(e.target.checked)} />
          自动分析通道
        </label>
      </details>
    </section>
  )
}
