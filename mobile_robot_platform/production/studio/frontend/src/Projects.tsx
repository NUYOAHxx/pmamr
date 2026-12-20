import Resources, { Versions } from './Resources'
import { useState } from 'react'
import { models, type Setup, type Project, type Draft } from './api'
export default function Projects({
  home,
  apply,
  setup,
  current,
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
  draft: Draft
  open: (d: Draft, p: Project | undefined, page: number) => void
  create: (d: Draft, page: number) => void
  manage: (p: Project, action: string) => void
  navigate: (page: number, mode?: Draft['mode']) => void
  view: () => void
}) {
  const [key, pick] = useState(draft.source),
    [name, type] = useState(''),
    [trash, toggle] = useState(false),
    [q, search] = useState('')
  const template = setup.templates.find((t) => t.draft.source === key) ?? setup.templates[0]
  const rows = trash ? (setup.trash ?? []) : setup.projects
  const label = name.trim() || '新场景 ' + (setup.projects.length + 1)
  return (
    <>
      {home ? (
        <>
          <section className="card padded projectHome">
            <h3>新建场景项目</h3>
            <div className="fields">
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
            <p>
              {template.synthetic
                ? '从 FAB 模板创建独立项目，在现有布局中放置车辆和工位。'
                : '沿用现场项目的地图与配准，不修改源文件。'}
            </p>
            <div className="actions">
              <button className="primary" onClick={() => create({ ...template.draft, name: label }, 1)}>
                新建单车测试项目
              </button>
              <button onClick={() => create({ ...template.draft, name: label }, 6)}>
                新建多车测试项目
              </button>
              <button onClick={view}>单独查看 USD</button>
            </div>
            <small>单车从车辆设计开始，多车先进入场景设计添加车辆。两种项目共用后续任务、准备和结果流程。</small>
          </section>
          <section className="card padded projectHome">
            <h3>继续当前方案 · {draft.name}</h3>
            <p>
              {current ? '保留当前编辑内容。' : '当前为草稿，保存后可在「我的项目」中继续使用。'}
              选择试验类型后可调整任务，启动前仍需确认。
            </p>
            <div className="actions">
              <button className="primary" onClick={() => navigate(9)}>
                核对当前试验
              </button>
              <button onClick={() => navigate(1)}>选择车辆来源</button>
              <button onClick={() => navigate(6)}>布置场景与工位</button>
              <button onClick={() => navigate(0, 'single')}>单车试验</button>
              <button onClick={() => navigate((draft.fleet_plan?.jobs.length ?? 0) >= 2 ? 0 : 6, 'fleet')}>
                多车任务
              </button>
              <button onClick={() => navigate(9, 'matrix')}>对比选型</button>
              <button onClick={() => navigate(3)}>全部试验结果</button>
            </div>
          </section>
          <div className="bar">
            <h3>最近项目</h3>
            <button onClick={() => navigate(2)}>全部项目与资源</button>
          </div>
        </>
      ) : (
        <Resources setup={setup} create={create} draft={draft} apply={apply} />
      )}
      {setup.warnings.map((w) => (
        <p key={w} className="alert">
          {w}
        </p>
      ))}
      {!home && (
        <div className="bar projectTabs">
          <div className="segment">
            <button className={!trash ? 'selected' : ''} onClick={() => toggle(false)}>
              我的项目 · {setup.projects.length}
            </button>
            <button className={trash ? 'selected' : ''} onClick={() => toggle(true)}>
              回收站 · {setup.trash?.length ?? 0}
            </button>
          </div>
          <input placeholder="搜索名称、车型或编号" value={q} onChange={(e) => search(e.target.value)} />
        </div>
      )}
      {!rows.length && <p>{trash ? '回收站为空。' : '还没有保存的项目。请在工作首页创建项目。'}</p>}
      {(home ? rows.slice(0, 4) : rows).map((p) => {
        const t = setup.templates.find((t) => t.draft.source === p.draft.source),
          d = p.draft
        const describe = (
          v: Pick<Draft, 'design_physics' | 'vehicle_source' | 'robot_plan' | 'vendor' | 'model'>,
        ) =>
          v.vehicle_source === 'supplier'
            ? (v.robot_plan?.name || '厂商模型待选择') +
              (v.robot_plan?.physical ? ' · 原车关节驱动' : ' · 等效驱动')
            : (v.design_physics ? '自建 PhysX · ' : '') +
              (v.vendor?.product || models[v.model === 'original' ? (t?.original ?? '') : v.model] || v.model)
        const names =
          d.mode === 'fleet' && d.fleet_plan?.profiles?.length
            ? [...new Set(d.fleet_plan.profiles.map(describe))].join(' / ')
            : describe(d)
        if (![d.name, names, p.id].join(' ').toLowerCase().includes(q.trim().toLowerCase())) return null
        return (
          <section className="card padded projectRow" key={p.id}>
            <div>
              <h3>
                {d.name} {current?.id === p.id && <small> · 当前</small>}
              </h3>
              <p>
                {t?.name || '场景未加载，请恢复原配置'} · {names} ·{' '}
                {d.mode === 'fleet'
                  ? '车队 ' + (d.fleet_plan?.jobs.length ?? 0) + ' 辆'
                  : d.mode === 'matrix'
                    ? '对比试验'
                    : d.route
                      ? d.route.ids.length + ' 站巡回 · ' + d.route.cycles + ' 圈'
                      : !d.single_goal && d.stops?.length
                        ? d.stops.length + ' 个工位'
                        : '单车单点'}
              </p>
              <small>
                版本 {p.revision}　#{p.id.slice(0, 8)}
              </small>
            </div>
            <div className="actions">
              {trash ? (
                <>
                  <button onClick={() => manage(p, 'restore')}>恢复项目</button>
                  <button onClick={() => manage(p, 'purge')}>永久删除</button>
                </>
              ) : (
                <>
                  <button className="primary" disabled={!t} onClick={() => open(d, p, 1)}>
                    继续编辑
                  </button>
                  <button disabled={!t} onClick={() => open(d, p, 9)}>
                    再次测试
                  </button>
                  {!home && <button onClick={() => manage(p, 'archive')}>移入回收站</button>}
                </>
              )}
            </div>
            {!home && !trash && t && <Versions key={p.revision} project={p} create={create} />}{' '}
          </section>
        )
      })}
      <p>再次测试会打开试验与选型供核对。清理项目不删除原始场景、模型或历史试验结果。</p>
    </>
  )
}
