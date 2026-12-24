import { useEffect, useState } from 'react'
import { api, message, type Draft } from './api'
import type { Props } from './Workspace'
import { confirmAction } from './confirmAction'

type Policy = Pick<Draft, 'planner' | 'controller' | 'nav_tuning'>
type Entry = { name: string; revision: number; note: string; policy: Policy }
type Difference = { key: string; before: unknown; after: unknown }
type Comparison = { policy: Policy; changes: Difference[]; drift: Difference[] }
function Diff({ title, rows }: { title: string; rows: Difference[] }) {
  return (
    <details className="navPresetDiff">
      <summary>
        {title} · {rows.length} 项
      </summary>
      <div className="navPresetRows">
        {rows.map((r) => (
          <p key={r.key}>
            <b>{r.key}</b>
            <span>{JSON.stringify(r.before ?? '未设置')}</span>
            <i>→</i>
            <span>{JSON.stringify(r.after ?? '未设置')}</span>
          </p>
        ))}
      </div>
    </details>
  )
}
export default function NavPresets({ draft, edit }: Pick<Props, 'draft' | 'edit'>) {
  const [open, expand] = useState(true)
  const [items, list] = useState<Entry[]>([])
  const [name, rename] = useState(''),
    [note, describe] = useState('')
  const [index, choose] = useState(-1)
  const [error, warn] = useState(''),
    [status, notify] = useState('')
  const [saving, busy] = useState(false),
    [reload, refresh] = useState(0)
  const [compared, set] = useState<{ entry: Entry; draft: Draft; data: Comparison }>()
  const selected = items[index]
  const current = items.find((v) => v.name === name.trim())
  const comparison =
    selected && compared?.entry === selected && compared.draft === draft ? compared.data : undefined
  useEffect(() => {
    if (!open) return
    const c = new AbortController()
    list([])
    choose(-1)
    warn('')
    api<Entry[]>('navigation-presets/list', draft, c.signal)
      .then((rows) => {
        if (!c.signal.aborted) list(rows)
      })
      .catch((e) => {
        if (!c.signal.aborted) warn(message(e))
      })
    return () => c.abort()
  }, [open, reload, draft.model, draft.source, draft.robot_plan?.key])
  useEffect(() => {
    if (!open || !selected) return
    const c = new AbortController()
    warn('')
    api<Comparison>(
      `navigation-presets/compare?name=${encodeURIComponent(selected.name)}&revision=${selected.revision}`,
      draft,
      c.signal,
    )
      .then((data) => {
        if (!c.signal.aborted) set({ entry: selected, draft, data })
      })
      .catch((e) => {
        if (!c.signal.aborted) warn(message(e))
      })
    return () => c.abort()
  }, [open, selected, draft])
  async function save() {
    busy(true)
    warn('')
    notify('')
    try {
      const v = await api<Entry>('navigation-presets/save', {
        draft,
        name: name.trim(),
        note,
        revision: current?.revision ?? 0,
      })
      notify(`已保存 ${v.name} · v${v.revision}`)
      refresh((n) => n + 1)
    } catch (e) {
      warn(message(e))
    } finally {
      busy(false)
    }
  }
  return (
    <details open className="navParams navPresets" onToggle={(e) => expand(e.currentTarget.open)}>
      <summary>
        <span>策略预设库</span>
        <em>{items.length ? `${items.length} 个版本` : '保存与对比'}</em>
      </summary>
      <p>同车型共享。只保存规划器、控制器和参数覆盖，不替换车辆、场景、任务或低实时率设置。</p>
      <label>
        历史版本
        <select
          value={index}
          onChange={(e) => {
            choose(Number(e.target.value))
            notify('')
          }}
        >
          <option value={-1}>选择预设与当前配置对照</option>
          {items.map((v, i) => (
            <option key={i} value={i}>
              {v.name} · v{v.revision} · {v.policy.planner} / {v.policy.controller}
            </option>
          ))}
        </select>
      </label>
      {selected && comparison && (
        <>
          <p>{selected.note || '无适用条件说明'}</p>
          <Diff title="当前 → 选中版本的生成值" rows={comparison.changes} />
          {!!comparison.drift.length && (
            <Diff title="保存时 → 当前车辆重算（有差异）" rows={comparison.drift} />
          )}
          <button
            type="button"
            className="navPresetApply"
            onClick={async () => {
              if (
                await confirmAction(
                  '应用策略版本',
                  '将替换当前导航算法及全部导航覆盖值，保留底盘与任务。重新准备后生效。',
                  '应用到草稿',
                )
              ) {
                edit(comparison.policy)
                rename(selected.name)
                describe(selected.note)
                choose(-1)
                notify('已应用到草稿。改名另存可复制，保存同名新版本可回滚。')
              }
            }}
          >
            应用 v{selected.revision} 到草稿
          </button>
        </>
      )}
      <label>
        保存当前草稿为
        <input value={name} maxLength={64} placeholder="策略名称" onChange={(e) => rename(e.target.value)} />
      </label>
      <label>
        适用条件与依据
        <input value={note} maxLength={200} onChange={(e) => describe(e.target.value)} />
      </label>
      <div className="navPresetActions">
        <button type="button" className="navPresetSave" disabled={!name.trim() || saving} onClick={save}>
          {current ? `追加版本 v${current.revision + 1}` : '保存新策略'}
        </button>
        <button type="button" className="navPresetRefresh" onClick={() => refresh((n) => n + 1)}>
          刷新
        </button>
      </div>
      {status && <p role="status">{status}</p>}
      {error && <p role="alert">{error}</p>}
    </details>
  )
}
