import VendorImport from './VendorImport'
import { useEffect, useState } from 'react'
import { Download, RotateCcw } from 'lucide-react'
import { api, request, download, message, type StructureGroup } from './api'
import { type Props } from './Workspace'
import VehicleStage, { category, type AssemblyData, type Part, type Section, type View } from './VehicleStage'
import './vehicle.css'

import { StructureForm, groups } from './StructureForm'
const mm = (v: number) => +(v * 1000).toFixed(2)

export default function VehicleEditor(props: Props) {
  const { draft: d, edit, template: t } = props
  const [data, set] = useState<AssemblyData>(),
    [error, warn] = useState(''),
    [pending, wait] = useState(true),
    [exporting, busy] = useState(false)
  const [group, select] = useState<StructureGroup>('drive'),
    [name, highlight] = useState(''),
    [section, show] = useState<Section>('整车'),
    [view, orient] = useState<{ name: View }>({ name: '轴测' })
  const [spread, explode] = useState(0),
    [envelope, outline] = useState(false),
    [review, open] = useState(false),
    [html, load] = useState('')
  const part = data?.parts.find((p) => p.name === name)
  const label = d.model === 'original' ? t.original : d.model
  const supportsCaster = ['differential', 'dual_steer'].includes(label)
  const active = group === 'caster' && !supportsCaster ? 'drive' : group
  const selectPart = (p: Part) => {
    highlight(p.name)
    select(category(p.name))
  }
  useEffect(() => {
    const ctrl = new AbortController()
    wait(true)
    warn('')
    load('')
    const timer = setTimeout(async () => {
      try {
        const result = await api<AssemblyData>('assembly/parts', d, ctrl.signal)
        if (!ctrl.signal.aborted) set(result)
      } catch (e) {
        if (!ctrl.signal.aborted) warn(message(e))
      } finally {
        if (!ctrl.signal.aborted) wait(false)
      }
    }, 210)
    return () => {
      clearTimeout(timer)
      ctrl.abort()
    }
  }, [d.model, d.size, d.speed, d.structure, d.source, d.vendor])
  useEffect(() => {
    if (!review || pending || error) return
    const ctrl = new AbortController()
    request('assembly', d, ctrl.signal)
      .then((r) => r.text())
      .then((text) => {
        if (!ctrl.signal.aborted) load(text)
      })
      .catch((e) => {
        if (!ctrl.signal.aborted) load('离线评审载入失败：' + message(e).replace(/[<>]/g, ''))
      })
    return () => ctrl.abort()
  }, [review, pending, error, data])
  async function zip() {
    busy(true)
    try {
      download(await (await request('assembly?archive=true', d)).blob(), 'MRP-' + label + '.zip')
    } catch (e) {
      warn(message(e))
    } finally {
      busy(false)
    }
  }
  const reset = () => {
    if (!window.confirm('恢复全部结构会丢弃当前所有尺寸与零件调整，继续？')) return
    edit({ structure: null })
    highlight('')
    explode(0)
    show('整车')
    orient({ name: '轴测' })
  }
  return (
    <section className="card vehicleEditor">
      <VendorImport
        {...props}
        exportAction={
          <button disabled={!data || pending || !!error || exporting} onClick={zip}>
            <Download />
            导出等效模型包
          </button>
        }
      />
      <div className="assemblyToolbar">
        <div className="segment">
          {(['整车', '底盘', '去外壳'] as const).map((s) => (
            <button
              key={s}
              className={s === section ? 'selected' : ''}
              aria-pressed={s === section}
              onClick={() => {
                show(s)
                highlight('')
              }}
            >
              {s}
            </button>
          ))}
        </div>
        <div className="segment">
          {(['轴测', '正视', '底视', '顶视'] as const).map((v) => (
            <button
              key={v}
              className={view.name === v ? 'selected' : ''}
              aria-pressed={view.name === v}
              onClick={() => orient({ name: v })}
            >
              {v}
            </button>
          ))}
        </div>
      </div>
      <div className="vehicleFrame">
        {data && (
          <VehicleStage
            data={data}
            view={view}
            section={section}
            spread={spread}
            envelope={envelope}
            part={part}
            pick={selectPart}
          />
        )}
        <small>
          {pending
            ? '正在校验装配…'
            : error
              ? data
                ? '上次有效装配'
                : '未生成装配'
              : data
                ? `${data.parts.length} 个零件　/　${data.wheels} 驱动轮　${data.caster_count} 脚轮`
                : ''}
        </small>
        {part && (
          <div className="partTag">
            {groups[category(part.name)]} · {part.name}　{part.size.map(mm).join(' × ')} mm
          </div>
        )}
      </div>
      <div className="assemblyToolbar">
        <label className="toggle">
          <input
            type="checkbox"
            checked={envelope}
            onChange={(e) => {
              outline(e.target.checked)
              explode(0)
            }}
          />
          包络
        </label>
        <label className="toggle">
          分解
          <input
            type="range"
            min="0"
            max="100"
            value={spread}
            onChange={(e) => {
              explode(+e.target.value)
              outline(false)
            }}
          />
        </label>
        <small>
          {data &&
            [
              data.dimensions.envelope_length_mm,
              data.dimensions.envelope_width_mm,
              data.dimensions.envelope_height_mm,
            ]
              .map((v) => +v.toFixed(1))
              .join(' × ') + ' mm'}
        </small>
      </div>
      {error && <p className="alert">{error}</p>}
      <StructureForm
        {...props}
        group={active}
        choose={(g) => {
          select(g)
          highlight('')
          show(g === 'drive' || g === 'caster' ? '底盘' : '整车')
        }}
      />
      <div className="bar">
        <small>点选零件切换编辑组 · 拖动旋转 · 滚轮缩放</small>
        <button disabled={!d.structure} onClick={reset}>
          <RotateCcw />
          恢复全部结构
        </button>
      </div>
      <details onToggle={(e) => open(e.currentTarget.open)}>
        <summary>离线评审 · 脚轮回转及轮组特写</summary>
        {review &&
          !pending &&
          !error &&
          (html ? (
            <iframe title="参数化车辆装配" sandbox="allow-scripts" srcDoc={html} />
          ) : (
            <p>生成装配评审…</p>
          ))}
      </details>
      <p>概念装配，非加工图。导出包含离线查看器、GLB、DXF、FreeCAD 宏和零件表。</p>
    </section>
  )
}
