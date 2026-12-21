import { confirmAction } from './confirmAction'
import VendorImport from './VendorImport'
import { useEffect, useState } from 'react'
import { Download, RotateCcw } from 'lucide-react'
import { api, request, download, message, type StructureGroup } from './api'
import { NavigationForm, Numeric, VehicleForm, type Props } from './Workspace'
import { DesignDrive } from './PhysicalProfile'
import { Tuning } from './Tuning'
import VehicleStage, { category, type AssemblyData, type Part, type Section, type View } from './VehicleStage'
import './vehicle.css'

import { LoadToggle, StructureForm, groups } from './StructureForm'
const mm = (v: number) => +(v * 1000).toFixed(2)

const categories = { chassis: '底盘', structure: '结构', drive: '驱动', motion: '运动', navigation: '导航' }
type Property = keyof typeof categories

export default function VehicleEditor({
  member,
  engineering,
  setEngineering,
  ...props
}: Props & {
  member: boolean
  engineering: boolean
  setEngineering: (value: boolean) => void
}) {
  const [property, setProperty] = useState<Property>('chassis')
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
    setEngineering(true)
    setProperty('structure')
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
  const reset = async () => {
    if (!(await confirmAction('恢复全部结构', '当前尺寸与零件调整将被清除。', '恢复默认', true))) return
    edit({ structure: null })
    highlight('')
    explode(0)
    show('整车')
    orient({ name: '轴测' })
  }
  const preview = (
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
      {error && (
        <p role="alert" className="alert">
          {error}
        </p>
      )}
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
  const showDrive = !(d.model === 'original' && label === 'carter')
  const profile = t.profiles?.[label]
  const loaded = !!d.structure?.values.loaded
  const cargoMismatch = showDrive && d.design_physics && loaded !== !!d.design_physics.cargo_kg
  return (
    <>
      {preview}
      <section className="card inspector vehicleProperties" aria-label="车辆属性">
        <div className="propertyHeader">
          <div className="segment" role="group" aria-label="设计模式">
            {[false, true].map((value) => (
              <button
                key={String(value)}
                aria-pressed={engineering === value}
                className={engineering === value ? 'selected' : ''}
                onClick={() => setEngineering(value)}
              >
                {value ? '工程模式' : '基础模式'}
              </button>
            ))}
          </div>
          {!engineering && <p>切换到工程模式可调整结构、驱动和控制参数。</p>}
          {engineering && (
            <div className="propertyCategories" role="group" aria-label="属性分类">
              {(Object.keys(categories) as Property[])
                .filter((key) => key !== 'drive' || showDrive)
                .map((key) => (
                  <button key={key} aria-pressed={property === key} onClick={() => setProperty(key)}>
                    {categories[key]}
                  </button>
                ))}
            </div>
          )}
          {cargoMismatch && (!engineering || property !== 'drive') && (
            <p className="alert" role="alert">
              {loaded ? '已安装载荷，请填写正的载荷质量。' : '未安装载荷，载荷质量应为 0。'}
              <button
                onClick={() => {
                  setEngineering(true)
                  setProperty('drive')
                }}
              >
                调整驱动参数
              </button>
            </p>
          )}
          {!profile && (
            <p className="alert" role="alert">
              请更新 Studio 服务以加载运动与导航参数。
            </p>
          )}
          {d.model !== 'original' &&
            !t.structures?.[d.model] &&
            (!engineering || property !== 'structure') && (
              <p className="alert">请重启 Studio 后端以载入结构参数。</p>
            )}
        </div>
        {(!engineering || property === 'chassis') && (
          <div>
            <VehicleForm {...props} />
            {!engineering && d.model !== 'original' && profile && (
              <Numeric label="最大前进速度 m/s" step={0.1} value={d.speed} set={(speed) => edit({ speed })} />
            )}
            {!engineering && <LoadToggle {...props} />}
          </div>
        )}
        {engineering && property === 'structure' && (
          <div>
            <StructureForm
              {...props}
              group={active}
              choose={(g) => {
                select(g)
                highlight('')
                show(g === 'drive' || g === 'caster' ? '底盘' : '整车')
              }}
            />
          </div>
        )}
        {engineering && property === 'drive' && (
          <div>
            <DesignDrive {...props} />
          </div>
        )}
        {engineering && property === 'motion' && (
          <div>
            <Tuning {...props} section="motion" />
          </div>
        )}
        {(!engineering || property === 'navigation') && (
          <div>
            <NavigationForm {...props} member={member} />
            {engineering && <Tuning {...props} section="nav_tuning" />}
          </div>
        )}
      </section>
    </>
  )
}
