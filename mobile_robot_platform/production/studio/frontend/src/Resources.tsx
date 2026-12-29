import { useMemo, useState } from 'react'
import { Building2, Car, ChevronDown, Map as MapIcon, PackageOpen, Search } from 'lucide-react'
import { api, message, models, type Project, type Setup, type Draft } from './api'
import { snapshot } from './Advanced'
import './library.css'
export function Versions({
  project,
  create,
}: {
  project: Project
  create: (d: Draft, page: number) => void
}) {
  const [checks, setChecks] = useState<string[]>(),
    [checking, wait] = useState(false)
  const [rows, show] = useState<Project[]>(),
    [err, warn] = useState('')
  return (
    <div className="versionPanel">
      <button
        className="ghost small"
        disabled={checking}
        onClick={async () => {
          wait(true)
          try {
            setChecks(await api<string[]>('dependencies', project.draft))
          } catch (e) {
            setChecks([message(e)])
          } finally {
            wait(false)
          }
        }}
      >
        {checking ? '正在检查…' : '检查项目依赖'}
      </button>
      {checks &&
        (checks.length ? (
          checks.map((issue, i) => (
            <p key={i} className="alert">
              {issue}
            </p>
          ))
        ) : (
          <p className="versionNote">已检查场景、地图与当前车辆来源。外部场景引用请在场景与任务中核对。</p>
        ))}
      <details
        className="versionDetails"
        onToggle={async (e) => {
          if (!e.currentTarget.open) return
          try {
            show(await api<Project[]>('projects/' + project.id + '/versions'))
            warn('')
          } catch (e) {
            warn(message(e))
          }
        }}
      >
        <summary>
          <ChevronDown />
          版本记录
        </summary>
        {err && <p className="alert">{err}</p>}
        {rows?.map(({ revision, draft: d }) => (
          <div className="versionRow" key={revision}>
            <span>
              <b>v{revision}</b>
              {d.name} · {d.size.join(' × ')} mm · {d.stops?.length ?? 0} 站
            </span>
            <button
              className="ghost small"
              onClick={() => create({ ...d, name: d.name.slice(0, 60) + ' · v' + revision + ' 副本' }, 1)}
            >
              恢复为副本
            </button>
          </div>
        ))}
      </details>
    </div>
  )
}

type SceneProject = Project & { group_id?: string }

function sceneConfig(draft: Draft) {
  return JSON.stringify({ ...draft, name: undefined }, (_, v) =>
    v && typeof v === 'object' && !Array.isArray(v)
      ? Object.fromEntries(Object.keys(v).sort().map((k) => [k, v[k]]))
      : v,
  )
}

function sceneGroups(projects: SceneProject[]) {
  const groups = new Map<string, Project[]>()
  // Only save/restore responses and older servers lack list metadata.
  // In a mixed list, compare just one draft per known group.
  const mixed = projects.length > 1 && projects.some(p => !p.group_id)
  const localKeys = new Map<string, string>()
  for (const project of projects) {
    const { draft, group_id, id } = project
    const savedKey = draft.source && group_id ? draft.source + ':' + group_id : id
    let key = savedKey
    if (mixed && draft.source) {
      key = localKeys.get(savedKey) ?? sceneConfig(draft)
      localKeys.set(savedKey, key)
    }
    const group = groups.get(key)
    if (group) group.push(project)
    else groups.set(key, [project])
  }
  return Array.from(groups.values())
}

function SavedScenes({
  setup,
  draft,
  create,
}: {
  setup: Setup
  draft: Draft
  create: (d: Draft, page: number) => void
}) {
  const [query, search] = useState('')
  const [expanded, setExpanded] = useState(() => new Set<string>())
  const groups = useMemo(() => sceneGroups(setup.projects), [setup.projects])
  const templates = useMemo(() => new Map(setup.templates.map((t) => [t.draft.source, t])), [setup.templates])
  const current = useMemo(() => {
    // Unsaved edits replace the draft object, but keep the selected project ID.
    const selected = globalThis.localStorage?.getItem('mrp.current')
    return setup.projects.find((p) => p.draft === draft)
      ?? setup.projects.find((p) => p.id === selected && p.draft.source === draft.source)
  }, [setup.projects, draft])
  const term = query.trim().toLowerCase()
  const matches = term
    ? setup.projects.filter(({ id, draft: d }) =>
        [d.name, '#' + id, d.model, models[d.model], d.vendor?.product, d.robot_plan?.name]
          .join(' ').toLowerCase().includes(term),
      )
    : []

  function toggle(id: string) {
    setExpanded((previous) => {
      const next = new Set(previous)
      if (next.has(id)) next.delete(id)
      else next.add(id)
      return next
    })
  }

  function row({ id, draft: d }: Project, count = 1) {
    const template = templates.get(d.source)
    const open = expanded.has(id)
    return (
      <div className="resRow" key={id}>
        <span className="homeBadge">
          <PackageOpen />
        </span>
        <div>
          <b>{d.name}{id === current?.id && ' · 当前'}</b>
          <small>
            #{id.slice(0, 8)} · {d.stops?.length ?? 0} 个工位 · {d.layout ? '自定义布局' : '原始布局'}
          </small>
          {count > 1 && (
            <button className="ghost small" aria-expanded={open} onClick={() => toggle(id)}>
              {open ? '收起' : '展开'}同配置项目 · {count}
            </button>
          )}
        </div>
        <button
          className="ghost small"
          disabled={!template}
          onClick={() => {
            if (!template) return
            create(
              {
                ...template.draft,
                layout: d.layout,
                anchors: d.anchors,
                stops: d.stops,
                start: d.start,
                goal: d.goal,
                name: d.name.slice(0, 65) + ' · 场景副本',
              },
              6,
            )
          }}
        >
          复用场景与工位
        </button>
      </div>
    )
  }

  return (
    <>
      <label className="librarySearch" style={{ margin: 0 }}>
        <Search />
        <input
          type="search"
          aria-label="搜索已保存项目"
          placeholder="搜索项目名称、车型或编号"
          value={query}
          onChange={(e) => search(e.target.value)}
        />
      </label>
      {term && current && !matches.includes(current) && row(current)}
      {term
        ? matches.map((p) => row(p))
        : groups.flatMap((group) => {
            const head = current && group.includes(current) ? current : group[0]
            const rows = [row(head, group.length)]
            if (expanded.has(head.id)) {
              for (const project of group) if (project !== head) rows.push(row(project))
            }
            return rows
          })}
      {term && !matches.length && <p className="resEmpty">没有匹配的项目。</p>}
    </>
  )
}

export default function Resources({
  setup,
  draft,
  apply,
  create,
}: {
  setup: Setup
  draft: Draft
  apply: (d: Partial<Draft>) => void
  create: (d: Draft, page: number) => void
}) {
  const [tab, pick] = useState(0)
  const tabs = [
    { label: '车辆库', icon: <Car />, hint: '从已保存项目和车队中复用车辆，应用后保留当前场景、工位和车队成员。' },
    { label: '厂商产品', icon: <Building2 />, hint: '厂商模型只能用于原场景，切换场景前请先核对来源。' },
    { label: '场景库', icon: <MapIcon />, hint: '复用场景、工位与锚点会创建副本。编辑原项目请在「我的项目」中搜索编号。' },
  ]
  const fleet = tab === 2 ? [] : setup.projects.flatMap(({ id, draft: d }) =>
    [snapshot(d), ...(d.fleet_plan?.profiles ?? [])].map((v, i) => ({ id, d, v, i })),
  )
  const cars = fleet.filter(({ v }) => (tab === 1 ? v.vendor || v.vehicle_source === 'supplier' : true))
  return (
    <section className="card resPanel">
      <div className="resHead">
        <div>
          <h3>
            <PackageOpen />
            资源库
          </h3>
          <small>{tabs[tab].hint}</small>
        </div>
      </div>
      <div className="segment resTabs">
        {tabs.map((t, i) => (
          <button className={tab === i ? 'selected' : ''} key={t.label} onClick={() => pick(i)}>
            {t.icon}
            {t.label}
          </button>
        ))}
      </div>
      {tab === 2 ? (
        <div className="resList">
          {setup.templates.map((t) => (
            <div className="resRow" key={t.draft.source}>
              <span className="homeBadge">
                <MapIcon />
              </span>
              <div>
                <b>{t.name}</b>
                <small>{t.usd.split('/').at(-1)} · 场景模板</small>
              </div>
              <button
                className="ghost small"
                onClick={() => create({ ...t.draft, name: t.name.slice(0, 65) + ' · 新场景' }, 6)}
              >
                从模板新建
              </button>
            </div>
          ))}
          {setup.projects.length > 0 && <SavedScenes setup={setup} draft={draft} create={create} />}
        </div>
      ) : (
        <div className="resList">
          {cars.map(({ id, d, v, i }) => (
            <div className="resRow" key={id + i}>
              <span className="homeBadge">
                {v.vehicle_source === 'supplier' ? <Building2 /> : <Car />}
              </span>
              <div>
                <b>
                  {v.vehicle_source === 'supplier'
                    ? v.robot_plan?.name
                    : v.vendor
                      ? v.vendor.maker + ' · ' + v.vendor.product
                      : models[v.model] || '现场原车'}
                </b>
                <small>
                  {d.name} · {i ? '车 ' + i : '默认车'} · {v.size.join(' × ')} mm ·{' '}
                  {v.planner.toUpperCase()} / {v.controller.toUpperCase()}
                </small>
              </div>
              <button
                className="ghost small"
                disabled={v.model === 'original' && draft.source !== d.source}
                onClick={() => {
                  if (confirm('替换当前默认车及导航参数？原项目保持不变，保存后生效。'))
                    apply(
                      snapshot({
                        ...draft,
                        vehicle_source: 'design',
                        robot_plan: null,
                        design_physics: null,
                        ...v,
                      }),
                    )
                }}
              >
                应用到当前方案
              </button>
            </div>
          ))}
          {!cars.length && <p className="resEmpty">暂无资源。请在车辆设计中设计或导入车辆并保存项目。</p>}
        </div>
      )}
    </section>
  )
}
