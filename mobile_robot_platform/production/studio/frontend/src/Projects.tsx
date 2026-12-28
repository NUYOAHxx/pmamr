import Resources, { Versions } from './Resources'
import { useState } from 'react'
import {
  Box,
  Car,
  Factory,
  FolderOpen,
  Layers3,
  Map as MapIcon,
  RotateCcw,
  Search,
  TriangleAlert,
} from 'lucide-react'
import { models, type Setup, type Project, type Draft } from './api'
import './home.css'

function SetupWarnings({ items }: { items: string[] }) {
  if (!items.length) return null
  return (
    <details className="setupWarnings">
      <summary>
        <span className="setupWarningsIcon"><TriangleAlert /></span>
        <span className="setupWarningsText">
          <strong>{items.length} 项环境提示</strong>
          <small>场景模板或依赖需要处理，当前仍可继续编辑其他项目</small>
        </span>
        <em>查看详情</em>
      </summary>
      <ul>
        {items.map((w) => (
          <li key={w}>{w}</li>
        ))}
      </ul>
    </details>
  )
}

export default function Projects({
  home,
  apply,
  setup,
  current,
  dirty,
  draft,
  open,
  create,
  manage,
  navigate,
  view,
}: {
  home: boolean
  apply: (d: Partial<Draft>) => void
  setup: Setup
  current?: Project
  dirty: boolean
  draft: Draft
  open: (d: Draft, p: Project | undefined, page: number) => void
  create: (d: Draft, page: number, fleet?: boolean) => void
  manage: (p: Project, action: string) => void
  navigate: (page: number, mode?: Draft['mode']) => void
  view: () => void
}) {
  const [key, pick] = useState(setup.templates.find(t => t.site)?.draft.source ?? draft.source),
    [name, type] = useState(''),
    [trash, toggle] = useState(false),
    [q, search] = useState('')
  const template = setup.templates.find((t) => t.draft.source === key) ?? setup.templates[0]
  const rows = trash ? (setup.trash ?? []) : setup.projects
  const label = name.trim() || '新场景 ' + (setup.projects.length + 1)
  const describe = (
    v: Pick<Draft, 'design_physics' | 'vehicle_source' | 'robot_plan' | 'vendor' | 'model'>,
    t?: (typeof setup.templates)[number],
  ) =>
    v.vehicle_source === 'supplier'
      ? (v.robot_plan?.name || '厂商模型待选择') +
        (v.robot_plan?.physical ? ' · 原车关节驱动' : ' · 等效驱动')
      : (v.design_physics ? '自建 PhysX · ' : '') +
        (v.vendor?.product || models[v.model === 'original' ? (t?.original ?? '') : v.model] || v.model)
  const list = rows.slice(0, home ? 4 : undefined).flatMap((p) => {
    const t = setup.templates.find((t) => t.draft.source === p.draft.source),
      d = p.draft
    const names =
      d.mode === 'fleet' && d.fleet_plan?.profiles?.length
        ? [...new Set(d.fleet_plan.profiles.map((v) => describe(v, t)))].join(' / ')
        : describe(d, t)
    if (![d.name, names, p.id].join(' ').toLowerCase().includes(q.trim().toLowerCase())) return []
    const scale =
      d.mode === 'fleet'
        ? '车队 ' + (d.fleet_plan?.jobs.length ?? 0) + ' 辆'
        : d.mode === 'matrix'
          ? '对比试验'
          : d.route
            ? d.route.ids.length + ' 站巡回 · ' + d.route.cycles + ' 圈'
            : !d.single_goal && d.stops?.length
              ? d.stops.length + ' 个工位'
              : '单车单点'
    const row = (
      <section
        className={home ? 'card padded projectRow homeProject' : 'card padded projectRow libraryProject'}
        key={p.id}
      >
        <span className="homeBadge">{t?.synthetic ? <Factory /> : <MapIcon />}</span>
        <div>
          <h3>
            {d.name} {current?.id === p.id && <small> · 当前</small>}
          </h3>
          <p>
            {t?.name || '场景未加载，请恢复原配置'} · {names}
          </p>
          <div className="chips">
            <span>{scale}</span>
            <span>版本 {p.revision}</span>
            <span>#{p.id.slice(0, 8)}</span>
          </div>
        </div>
        <div className="actions">
          {trash ? (
            <>
              <button className="ghost" onClick={() => manage(p, 'restore')}>
                恢复项目
              </button>
              <button className="ghost danger" onClick={() => manage(p, 'purge')}>
                永久删除
              </button>
            </>
          ) : (
            <>
              <button className="primary" disabled={!t} onClick={() => open(d, p, 1)}>
                继续编辑
              </button>
              <button disabled={!t} onClick={() => open(d, p, 9)}>
                再次测试
              </button>
              {!home && (
                <button className="ghost" onClick={() => manage(p, 'archive')}>
                  移入回收站
                </button>
              )}
            </>
          )}
        </div>
        {!home && !trash && t && <Versions key={p.revision} project={p} create={create} />}
      </section>
    )
    return [row]
  })
  const empty = (
    <div className={home ? 'card padded homeEmpty' : 'card padded libraryEmpty'}>
      <FolderOpen />
      <p>
        {trash
          ? '回收站为空。'
          : home
            ? '新建的项目会自动保存在这里，便于继续编辑和再次测试。'
            : q.trim()
              ? '没有匹配的项目。'
              : '还没有保存的项目。请在工作首页创建项目。'}
      </p>
    </div>
  )
  if (!home)
    return (
      <div className="library">
        <div className="libraryMain">
          <div className="libraryOverview">
            <div>
              <span className="homeBadge"><FolderOpen /></span>
              <div><small>已保存项目</small><b>{setup.projects.length}</b></div>
            </div>
            <div>
              <span className="homeBadge"><RotateCcw /></span>
              <div><small>回收站</small><b>{setup.trash?.length ?? 0}</b></div>
            </div>
            <div>
              <span className="homeBadge"><Layers3 /></span>
              <div><small>场景模板</small><b>{setup.templates.length}</b></div>
            </div>
          </div>
          <div className="bar libraryBar">
            <div className="segment">
              <button className={!trash ? 'selected' : ''} onClick={() => toggle(false)}>
                我的项目 · {setup.projects.length}
              </button>
              <button className={trash ? 'selected' : ''} onClick={() => toggle(true)}>
                回收站 · {setup.trash?.length ?? 0}
              </button>
            </div>
            <label className="librarySearch">
              <Search />
              <input
                placeholder="搜索名称、车型或编号"
                value={q}
                onChange={(e) => search(e.target.value)}
              />
            </label>
          </div>
          <SetupWarnings items={setup.warnings} />
          <div className="libraryList">{list.length ? list : empty}</div>
          <p className="libraryFoot">清理项目不删除原始场景、模型或历史试验结果。</p>
        </div>
        <div className="libraryAside">
          <Resources setup={setup} create={create} draft={draft} apply={apply} />
        </div>
      </div>
    )
  return (
    <>
      <div className="home">
        <section className="card padded homeCreate">
          <div className="homeHead">
            <span className="homeBadge">
              <Layers3 />
            </span>
            <div>
              <h3>新建场景项目</h3>
              <small>
                {setup.templates.length} 个场景模板 · {setup.projects.length} 个已保存项目
              </small>
            </div>
          </div>
          <div className="homeFields">
            <label>
              项目名称
              <input
                value={name}
                placeholder={label}
                maxLength={80}
                onChange={(e) => type(e.target.value)}
              />
            </label>
            <label>
              场景模板
              <select value={key} onChange={(e) => pick(e.target.value)}>
                {setup.templates.map((t) => (
                  <option key={t.draft.source} value={t.draft.source}>
                    {t.name}
                  </option>
                ))}
              </select>
            </label>
          </div>
          <p className="homeNote">
            {template.site
              ? '使用 fab_map_true 现场栅格，支持单车和多车二维预演。' + (template.map_only ? '正式仿真需补齐现场 USD。' : '正式仿真前请核对配准和碰撞体。')
              : template.synthetic
              ? '历史合成场景，采用 25 mm 栅格、65° 开口和 150 mm 停靠间距。'
              : template.slice ? '使用已生成的高度带地图，支持单车二维试驾和单点预演。' : '沿用现场项目的地图与配准，不修改源文件。'}
          </p>
          <div className="homeLaunch">
            <button
              className="launch primary"
              onClick={() => create({ ...(template.new_project ?? template.draft), name: label }, 1)}
            >
              <Car />
              <strong>单车测试项目</strong>
              <span>从车辆设计开始，配置场景、路线与试验。</span>
            </button>
            <button className="launch" disabled={!!template.slice} onClick={() => create({
              ...(template.new_project ?? template.draft), name: label,
              ...(template.new_fleet ? {mode: 'fleet', fleet_plan: template.new_fleet} : {}),
            }, 1, true)}>
              <Factory />
              <strong>多车测试项目</strong>
              <span>{template.new_fleet ? '已配置差速和麦克纳姆两车，可在场景中调整任务。' : '配置首辆车，再到场景添加车辆并分配任务。'}</span>
            </button>
            <button className="launch" onClick={view}>
              <Box />
              <strong>单独查看 USD</strong>
              <span>只读浏览场景文件，不改动项目内容。</span>
            </button>
          </div>
          <small className="homeFoot">
            两种项目共用后续任务、准备与结果流程，可随时保存并在「项目与资源」中继续。
          </small>
        </section>
        {(current || dirty) && (
          <section className="card padded homeResume">
            <div className="homeHead">
              <span className="homeBadge">
                <RotateCcw />
              </span>
              <div>
                <h3>继续当前方案{current ? ' · ' + draft.name : ''}</h3>
                <small>
                  {current ? '已载入最近保存的版本。' : '当前有尚未保存的修改。'}
                  先核对车辆、场景和任务，再准备试验。
                </small>
              </div>
            </div>
            <div className="actions">
              <button className="primary" onClick={() => navigate(9)}>
                核对当前试验
              </button>
              <button onClick={() => navigate(1)}>修改车辆</button>
              <button onClick={() => navigate(6)}>修改场景与工位</button>
              <button onClick={() => navigate(0)}>安排任务与路线</button>
            </div>
          </section>
        )}
        <div className="homeSection">
          <div>
            <h3>最近项目</h3>
            <small>再次测试会打开试验与选型供核对。</small>
          </div>
          <button onClick={() => navigate(2)}>全部项目与资源</button>
        </div>
        <SetupWarnings items={setup.warnings} />
        <div className="homeList">
          {list.length ? list : empty}
          {!trash && rows.length > 4 && (
            <p className="homeMore">
              显示最近 4 个，共 {rows.length} 个项目。
              <button className="ghost small" onClick={() => navigate(2)}>
                查看全部
              </button>
            </p>
          )}
        </div>
        <p className="homeFoot">清理项目不删除原始场景、模型或历史试验结果。</p>
      </div>
    </>
  )
}
