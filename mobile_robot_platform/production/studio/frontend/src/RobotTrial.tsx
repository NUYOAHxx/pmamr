import { Tuning } from './Tuning'
import { NavigationForm } from './Workspace'
import { StructureForm } from './StructureForm'
import { JointMapping, mappingIssue } from './JointMapping'
import { useState, useEffect, useRef } from 'react'
import { api, message } from './api'

type Source = { key: string; name: string; folder: string }
import type { RobotPlan } from './api'
import { VehicleForm, type Props } from './Workspace'
const empty: RobotPlan = {
  key: '',
  name: '',
  rotation: 0,
  drive: false,
  duration: '3',
  rows: [
    ['', '1'],
    ['', '1'],
  ],
}

export default function RobotTrial({
  draft,
  edit,
  template,
  page,
  open,
}: Props & { page: number; nav: (page: number) => void; open: (id: string) => void }) {
  const current = useRef<typeof draft | null>(draft)
  current.current = draft
  const plan = draft.robot_plan ?? empty
  const { key, drive, rotation, duration, rows } = plan
  const set = (patch: Partial<RobotPlan>) => {
    edit({ robot_plan: { ...plan, ...patch } })
    warn('')
  }
  const select = (f?: Source) =>
    set({
      key: f?.key ?? '',
      name: f?.name ?? '',
      ...(key === f?.key
        ? {}
        : { physical: plan.physical, body: '', joints: {}, drive: false, rotation: 0, rows: empty.rows }),
    })
  const update = (rows: string[][]) => set({ rows })
  const enable = (drive: boolean) => set({ drive })
  const seconds = (duration: string) => set({ duration })
  const [items, list] = useState<Source[]>([])
  const [error, warn] = useState('')
  const [busy, wait] = useState('')
  const [loaded, finish] = useState(false)
  const valid = items.some((f) => f.key === key && f.name === plan.name)
  useEffect(() => {
    current.current = draft
    const ctrl = new AbortController()
    api<Source[]>('robots', undefined, ctrl.signal)
      .then((v) => {
        if (!ctrl.signal.aborted)
          list((old) => [...old, ...v.filter((r) => !old.some((k) => r.key === k.key))])
      })
      .catch((e) => {
        if (!ctrl.signal.aborted) warn(message(e))
      })
      .finally(() => {
        if (!ctrl.signal.aborted) finish(true)
      })
    return () => {
      current.current = null
      ctrl.abort()
    }
  }, [])
  async function pick() {
    wait('选择文件…')
    warn('')
    try {
      const f = await api<Source>('robots/pick', {})
      list((old) => [f, ...old.filter((a) => a.key !== f.key)])
      if (current.current === draft) select(f)
      else warn('项目已更改，请从车辆模型列表选择刚才的文件。')
    } catch (e) {
      warn(message(e))
    } finally {
      wait('')
    }
  }
  async function prepare() {
    warn('')
    wait('正在核对文件…')
    try {
      const rates: Record<string, number> = Object.create(null)
      if (drive)
        for (const [raw, v] of rows) {
          const name = raw.trim()
          if (!name || name in rates || !Number(v) || Math.abs(Number(v)) > 10)
            throw Error('请逐行填写不重复的关节名称和非零转速，范围 ±10 rad/s。')
          rates[name] = Number(v)
        }
      const r = await api<{ id: string }>('robots/prepare', {
        key,
        draft,
        rates,
        mode: drive ? 'drive' : 'settle',
        rotation,
        duration: Number(duration),
      })
      if (current.current === draft) open(r.id)
      else warn('原配置已准备试验 ' + r.id + '，当前配置已更改。')
    } catch (e) {
      warn(message(e))
    } finally {
      wait('')
    }
  }
  const inputsInvalid =
    drive &&
    (new Set(rows.map((r) => r[0].trim())).size !== rows.length ||
      rows.some(
        ([name, v]) =>
          !name.trim() ||
          name.includes('/') ||
          name.trim().length > 128 ||
          !Number(v) ||
          Math.abs(Number(v)) > 10,
      ))
  const issue =
    error ||
    (loaded && !valid ? (key ? '原车文件不可用，请重新选择。' : '请先选择厂商车辆文件。') : '') ||
    (page !== 1 && inputsInvalid ? '请填写不重复的轮关节名称与非零转速（±10 rad/s）。' : '')
  if (page === 1)
    return (
      <div className="trialReview vehicleSetup">
        <section className="card padded">
          <h3>选择厂商车辆文件</h3>
          <p>支持 URDF、USD、USDA、USDC 和 USDZ。请保留模型引用的网格与图层文件。</p>
          <fieldset disabled={!!busy}>
            <button className="primary" onClick={pick}>
              {busy || (valid ? '更换车辆文件' : '选择车辆文件')}
            </button>
            <label>
              车辆模型
              <select
                value={key}
                onChange={(e) => {
                  select(items.find((i) => i.key === e.target.value))
                  warn('')
                }}
              >
                <option value="">请选择文件或已登记模型</option>
                {key && !valid && <option value={key}>{plan.name}</option>}
                {items.map((i) => (
                  <option key={i.key} value={i.key}>
                    {i.folder} / {i.name}
                  </option>
                ))}
              </select>
            </label>
            <label>
              车头方向校正
              <select value={rotation} onChange={(e) => set({ rotation: +e.target.value })}>
                {[0, 90, 180, 270].map((a) => (
                  <option key={a} value={a}>
                    {a}°
                  </option>
                ))}
              </select>
            </label>
            <p>车头朝 +X 时选 0°。选好文件后，核对底盘、外廓、轮组和限速。</p>
            {issue && (key || error) && <p className="alert">{issue}</p>}
          </fieldset>
          {valid && <p className="flowNote">已选择 {plan.name}，保存项目后可继续使用。</p>}
          {valid && (
            <div className="vendorChassis">
              <VehicleForm draft={draft} template={template} edit={edit} />
              {draft.model !== 'original' && (
                <details>
                  <summary>轮组标定 · 轮径与轮距</summary>
                  <StructureForm
                    draft={draft}
                    template={template}
                    edit={edit}
                    group="drive"
                    choose={() => {}}
                  />
                </details>
              )}
              {draft.structure?.values.loaded && (
                <button
                  onClick={() =>
                    edit({
                      structure: {
                        model: draft.model,
                        values: { ...draft.structure?.values, loaded: false },
                      },
                    })
                  }
                >
                  关闭参数化载荷，沿用模型载荷
                </button>
              )}
            </div>
          )}
        </section>
        <section className="card padded reviewBrief">
          {valid ? (
            <JointMapping profile={draft} original={template.original} update={set} />
          ) : (
            <>
              <h3>选择车辆后配置驱动</h3>
              <p>有完整刚体和关节的车辆可使用原车关节驱动。只有外观时可选择等效驱动。</p>
            </>
          )}
          {key && <p>模型和关节由 Isaac Sim 加载。请按厂商资料核对运动限制。</p>}
          {valid && (
            <>
              <Tuning draft={draft} edit={edit} template={template} section="motion" />
              <NavigationForm
                draft={draft}
                edit={edit}
                template={template}
                member={!!draft.fleet_plan?.jobs.length && draft.mode === 'fleet'}
              />
              <Tuning draft={draft} edit={edit} template={template} section="nav_tuning" />
            </>
          )}
          {valid && (
            <p>
              选择驱动后，继续布置场景和工位。需要检查关节时，进入「试验与选型 → 单车试验 →
              厂商模型物理检查」。
            </p>
          )}
        </section>
      </div>
    )
  return (
    <section className="card padded">
      <h3>{plan.name} · 原车物理检查</h3>
      <fieldset>
        <div className="segment">
          <button className={!drive ? 'selected' : ''} onClick={() => enable(false)}>
            落地静置
          </button>
          <button className={drive ? 'selected' : ''} onClick={() => enable(true)}>
            轮速驱动
          </button>
        </div>
        {drive ? (
          <>
            <p>按厂商给出的速度驱动关节名填写，正负号遵循关节轴向。请先静置检查，确认前方空旷。</p>
            {plan.physical && !mappingIssue(draft, template.original) && (
              <button
                type="button"
                onClick={() =>
                  update(
                    Object.entries(plan.joints ?? {})
                      .filter(([k]) => !k.endsWith('_steer'))
                      .map(([, r]) => [r.name, String(r.sign)]),
                  )
                }
              >
                使用导航驱动轮映射 · 1 rad/s
              </button>
            )}
            {rows.map(([name, v], i) => (
              <div className="fields" key={i}>
                <label>
                  轮关节 {i + 1}
                  <input
                    value={name}
                    placeholder="关节名称"
                    onChange={(e) => update(rows.map((r, j) => (i === j ? [e.target.value, v] : r)))}
                  />
                </label>
                <label>
                  转速 rad/s
                  <input
                    value={v}
                    type="number"
                    min="-10"
                    max="10"
                    step="0.1"
                    onChange={(e) => update(rows.map((r, j) => (i === j ? [name, e.target.value] : r)))}
                  />
                </label>
                <button disabled={rows.length === 1} onClick={() => update(rows.filter((_, j) => i !== j))}>
                  移除
                </button>
              </div>
            ))}
            <button disabled={rows.length >= 32} onClick={() => update([...rows, ['', '1']])}>
              添加轮关节
            </button>
          </>
        ) : (
          <p>检查原车落地后是否滑移、下落或失稳，不发送行驶指令。</p>
        )}
        <label>
          试验时长（1–30 秒）
          <input type="number" value={duration} min="1" max="30" onChange={(e) => seconds(e.target.value)} />
        </label>
        <p>
          额外预留 1 秒落地和 1
          秒停轮观察。本试验使用原车物理机构，不执行导航、避障或工位任务。准备后还需挂载并确认启动。
        </p>
        <button
          className="primary"
          disabled={!!busy || inputsInvalid || !valid || +duration < 1 || +duration > 30}
          onClick={prepare}
        >
          {busy || '准备原车物理检查'}
        </button>
      </fieldset>
      {issue && <p className="alert">{issue}</p>}
    </section>
  )
}
