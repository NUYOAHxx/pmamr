import { useState } from 'react'
import { api, message, models, type Project, type Setup, type Draft } from './api'
import { snapshot } from './Advanced'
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
          <p>已检查场景、地图与当前车辆来源。外部场景引用请在场景设计中核对。</p>
        ))}
      <details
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
        <summary>版本记录</summary>
        {err && <p className="alert">{err}</p>}
        {rows?.map(({ revision, draft: d }) => (
          <div className="bar" key={revision}>
            <span>
              v{revision} · {d.name} · {d.size.join(' × ')} mm · {d.stops?.length ?? 0} 站
            </span>
            <button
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
  return (
    <section className="card padded projectHome">
      <h3>资源库</h3>
      <div className="actions">
        {['车辆库', '厂商产品', '场景库'].map((label, i) => (
          <button className={tab === i ? 'primary' : ''} key={i} onClick={() => pick(i)}>
            {label}
          </button>
        ))}
      </div>
      {tab === 2 ? (
        <>
          {setup.templates.map((t) => (
            <div className="resourceLine" key={t.draft.source}>
              <b>{t.name}</b>
              <span>{t.usd.split('/').at(-1)}</span>
              <button onClick={() => create({ ...t.draft, name: t.name.slice(0, 65) + ' · 新场景' }, 6)}>
                从模板新建
              </button>
            </div>
          ))}
          {setup.projects.map(({ id, draft: d }) => (
            <div className="resourceLine" key={id}>
              <b>{d.name}</b>
              <span>
                {d.stops?.length ?? 0} 个工位 · {d.layout ? '自定义布局' : '原始布局'}
              </span>
              <button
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
        </>
      ) : (
        <>
          <p>从已保存项目和车队中复用车辆。应用后保留当前场景、工位和车队成员。现场原车仅可用于原场景。</p>
          {setup.projects.flatMap(({ id, draft: d }) =>
            [snapshot(d), ...(d.fleet_plan?.profiles ?? [])].map((v, i) =>
              tab === 1 && !v.vendor && v.vehicle_source !== 'supplier' ? null : (
                <div className="resourceLine" key={id + i}>
                  <b>
                    {v.vehicle_source === 'supplier'
                      ? v.robot_plan?.name
                      : v.vendor
                        ? v.vendor.maker + ' · ' + v.vendor.product
                        : models[v.model] || '现场原车'}
                    <small>
                      {d.name} · {i ? '车 ' + i : '默认车'}
                    </small>
                  </b>
                  <span>
                    {v.size.join(' × ')} mm · {v.planner.toUpperCase()} / {v.controller.toUpperCase()}
                  </span>
                  <button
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
              ),
            ),
          )}
          {!setup.projects.some(
            (p) =>
              !tab ||
              p.draft.vehicle_source === 'supplier' ||
              p.draft.vendor ||
              p.draft.fleet_plan?.profiles?.some((v) => v.vendor || v.vehicle_source === 'supplier'),
          ) && <p>暂无资源。请在车辆设计中设计或导入车辆并保存项目。</p>}
        </>
      )}
    </section>
  )
}
