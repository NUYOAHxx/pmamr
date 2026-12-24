import { useState } from 'react'
import { Building2, Car, ChevronDown, Map as MapIcon, PackageOpen } from 'lucide-react'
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
    { label: '场景库', icon: <MapIcon />, hint: '从模板或已保存项目复制场景、工位与锚点，原始项目不受影响。' },
  ]
  const fleet = setup.projects.flatMap(({ id, draft: d }) =>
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
          {setup.projects.map(({ id, draft: d }) => (
            <div className="resRow" key={id}>
              <span className="homeBadge">
                <PackageOpen />
              </span>
              <div>
                <b>{d.name}</b>
                <small>
                  {d.stops?.length ?? 0} 个工位 · {d.layout ? '自定义布局' : '原始布局'}
                </small>
              </div>
              <button
                className="ghost small"
                disabled={!setup.templates.some((t) => t.draft.source === d.source)}
                onClick={() => {
                  const t = setup.templates.find((t) => t.draft.source === d.source)!
                  create(
                    {
                      ...t.draft,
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
          ))}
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
