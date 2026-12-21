import { useEffect, useRef, useState } from 'react'
import { Download, X } from 'lucide-react'
import { labels, message, models, type RecordData, type Run } from './api'
import './runComparison.css'

type Cell = string | number | null
type Column = Map<string, Cell>
const missing = '缺失'

function summarize(data: RecordData): Column {
  const column: Column = new Map()
  column.set('试验类型', labels[data.kind] || data.kind)
  column.set('记录状态', labels[data.status] || data.status)
  column.set('记录数（条）', data.total)
  for (const [key, count] of Object.entries(data.counts)) {
    column.set(`明细 · ${labels[key] || key}（条）`, count)
  }
  if (data.total === 1 && data.rows.length === 1) {
    const row = data.rows[0]
    if (row.model) column.set('底盘', models[row.model] || row.model)
    if (row.planner) column.set('规划器', row.planner)
    if (row.controller) column.set('控制器', row.controller)
    if (row.target) column.set('目标', row.target)
  }
  for (const [key, value] of Object.entries(data.metrics)) {
    column.set(key, typeof value === 'string' && !value.trim() ? null : value)
  }
  // Only aggregate complete detail lists. The server may truncate large batches.
  if (data.kind === 'batch' || data.kind === 'fleet') {
    if (data.rows.length !== data.total) column.set('明细统计', '明细不全，未计算均值')
    else
      for (const [field, label] of Object.entries({
        position_error_mm: '位置误差（mm）',
        shortest_yaw_error_deg: '航向误差（°）',
        sim_s: '仿真时长（s）',
        min_clearance_mm: '最小净距（mm）',
      })) {
        const values = data.rows.map((row) => row[field]).filter((v): v is number => Number.isFinite(v))
        if (!values.length) continue
        column.set(`明细均值 · ${label}`, values.reduce((sum, v) => sum + v, 0) / values.length)
        column.set(`有效值数 · ${label}`, values.length)
      }
  }
  return column
}

function exportCsv(rows: Cell[][]) {
  const csv = rows
    .map((row) =>
      row
        .map((cell) => {
          const text = String(cell ?? missing)
          const prefix = typeof cell === 'string' && /^\s*[=+@-]/.test(text) ? "'" : ''
          return `"${prefix}${text.replace(/"/g, '""')}"`
        })
        .join(','),
    )
    .join('\r\n')
  const link = document.createElement('a')
  link.href = URL.createObjectURL(new Blob(['\uFEFF', csv], { type: 'text/csv;charset=utf-8' }))
  link.download = '试验对比.csv'
  link.click()
  setTimeout(() => URL.revokeObjectURL(link.href), 1000)
}

export default function RunComparison({
  runs,
  load,
  close,
}: {
  runs: Run[]
  load: (entry: Run, signal: AbortSignal) => Promise<RecordData>
  close: () => void
}) {
  const dialog = useRef<HTMLDialogElement>(null)
  const [columns, setColumns] = useState<Column[]>([])
  const [error, setError] = useState('')
  const [retry, setRetry] = useState(0)
  const [onlyChanges, filter] = useState(false)
  useEffect(() => {
    const element = dialog.current!
    element.showModal()
    return () => element.close()
  }, [])
  useEffect(() => {
    const ctrl = new AbortController()
    async function read() {
      const result: Column[] = []
      for (const run of runs) {
        try {
          const data = await load(run, ctrl.signal)
          if (ctrl.signal.aborted) return
          result.push(summarize(data))
        } catch (e) {
          if (!ctrl.signal.aborted) setError(`${run.id}（来源 ${run.source}）读取失败，${message(e)}`)
          return
        }
      }
      setColumns(result)
    }
    void read()
    return () => ctrl.abort()
  }, [runs, load, retry])

  const headers = runs.map((run) => `${run.id}（来源 ${run.source}）`)
  const keys = new Set(columns.flatMap((column) => [...column.keys()]))
  const rows = [...keys]
    .map((key) => {
      const values = columns.map((column) => column.get(key) ?? null)
      return { key, values, changed: new Set(values).size > 1 }
    })
    .filter((row) => !onlyChanges || row.changed)
  return (
    <dialog className="runComparison" ref={dialog} aria-labelledby="runCompareTitle" onCancel={close}>
      <div className="runCompareToolbar">
        <h3 id="runCompareTitle">试验对比 · {runs.length} 条</h3>
        <label className="runCompareCheck">
          <input type="checkbox" checked={onlyChanges} onChange={(e) => filter(e.target.checked)} />
          仅看差异
        </label>
        <button
          disabled={!rows.length}
          onClick={() =>
            exportCsv([['指标', ...headers], ...rows.map(({ key, values }) => [key, ...values])])
          }
        >
          <Download />
          导出当前对比 CSV
        </button>
        <button aria-label="关闭对比" onClick={close}>
          <X />
        </button>
      </div>
      {error ? (
        <p role="alert">
          {error}{' '}
          <button
            onClick={() => {
              setError('')
              setRetry(retry + 1)
            }}
          >
            重试
          </button>
        </p>
      ) : !columns.length ? (
        <p role="status">正在读取试验结果…</p>
      ) : (
        <>
          <p>缺失表示未提供该项或不适用，计入差异。明细均值仅统计有数值的记录。导出包含当前可见指标。</p>
          <div className="runCompareScroll" tabIndex={0}>
            <table aria-label="试验指标对比">
              <thead>
                <tr>
                  <th scope="col">指标 · {rows.length}</th>
                  {headers.map((name) => (
                    <th scope="col" key={name}>
                      {name}
                    </th>
                  ))}
                </tr>
              </thead>
              <tbody>
                {rows.map(({ key, values, changed }) => (
                  <tr key={key} className={changed ? 'different' : undefined}>
                    <th scope="row">{key}</th>
                    {values.map((value, i) => (
                      <td key={headers[i]}>{value ?? <span>{missing}</span>}</td>
                    ))}
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
          {!rows.length && <p role="status">所选试验的指标没有差异。</p>}
        </>
      )}
    </dialog>
  )
}
