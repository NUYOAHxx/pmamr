import { confirmAction } from './confirmAction'
import VendorImport from './VendorImport'
import { useEffect, useState } from 'react'
import { Download, RotateCcw, Boxes, SlidersHorizontal } from 'lucide-react'
import { api, request, download, message, type StructureGroup } from './api'
import { VehicleForm, type Props } from './Workspace'
import { DesignDrive } from './PhysicalProfile'
import { Tuning } from './Tuning'
import VehicleStage, { category, type AssemblyData, type Part, type Section, type View } from './VehicleStage'
import './vehicle.css'

import { StructureForm, groups } from './StructureForm'
const mm = (v: number) => +(v * 1000).toFixed(2)

const categories = {
  chassis: '底盘',
  structure: '结构',
  drive: '驱动',
  motion: '运动',
  sensors: '传感器',
}
type Property = keyof typeof categories

export default function VehicleEditor(props: Props & { member: boolean }) {
  const [query, search] = useState('')
  const [guides, displayGuides] = useState(true)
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
    [wheel, focusWheel] = useState(''),
    [yaw, swivel] = useState(0)
  const wheels =
    data?.parts.filter((p) => /\/(Tread|Tire)$/.test(p.name)).map((p) => p.name.split('/')[0]) ?? []
  const closeup = wheels.includes(wheel) ? wheel : ''
  const part = data?.parts.find((p) => p.name === name)
  const label = d.model === 'original' ? t.original : d.model
  const supportsCaster = ['differential', 'dual_steer'].includes(label)
  const active = group === 'caster' && !supportsCaster ? 'drive' : group
  const selectPart = (p: Part) => {
    if (closeup && !p.name.startsWith(closeup + '/')) focusWheel('')
    highlight(p.name)
    if (category(p.name) === 'sensors') {
      setProperty('sensors')
      return
    }
    select(category(p.name))

    setProperty('structure')
  }
  useEffect(() => {
    warn('')
    const ctrl = new AbortController()
    wait(true)

    const timer = setTimeout(async () => {
      try {
        const result = await api<AssemblyData>('assembly/parts', d, ctrl.signal)
        if (!ctrl.signal.aborted) set(result)
      } catch (e) {
        if (!ctrl.signal.aborted) warn(message(e))
      } finally {
        if (!ctrl.signal.aborted) wait(false)
      }
    }, data ? 120 : 0)
    return () => {
      clearTimeout(timer)
      ctrl.abort()
    }
  }, [d.model, d.size, d.speed, d.structure, d.motion, d.source, d.vendor, d.vehicle_source, d.robot_plan, d.design_physics])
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
    focusWheel('')
    swivel(0)
    show('整车')
    orient({ name: '轴测' })
  }
  const assembled =
    data &&
    [
      data.dimensions.envelope_length_mm,
      data.dimensions.envelope_width_mm,
      data.dimensions.envelope_height_mm,
    ].map((v) => +v.toFixed(2))
  const excess = assembled?.map((v, i) => Math.max(0, +(v - d.size[i]).toFixed(2)))
  const preview = (
    <section className="card vehicleEditor">
      <VendorImport
        {...props}
        exportAction={
          <button
            className="exportPrimary"
            disabled={!data || pending || !!error || exporting}
            onClick={zip}
          >
            <Download />
            导出等效模型包
          </button>
        }
      />
      <div className="editorToolbar">
        <div className="hudGroup" role="group" aria-label="装配范围">
          {(['整车', '底盘', '去外壳'] as const).map((s) => (
            <button
              key={s}
              className={`hudButton${s === section ? ' selected' : ''}`}
              aria-pressed={s === section}
              onClick={() => {
                focusWheel('')
                show(s)
                highlight('')
              }}
            >
              {s}
            </button>
          ))}
        </div>
        <span className="hudDivider" aria-hidden="true" />
        <div className="hudGroup" role="group" aria-label="视角">
          {(['轴测', '正视', '底视', '顶视'] as const).map((v) => (
            <button
              key={v}
              className={`hudButton${view.name === v ? ' selected' : ''}`}
              aria-pressed={view.name === v}
              onClick={() => orient({ name: v })}
            >
              {v}
            </button>
          ))}
        </div>
        {data && wheels.length > 0 && (
          <div className="wheelControls">
            <select
              className="wheelSelect"
              aria-label="轮组特写"
              value={closeup}
              onChange={(e) => {
                focusWheel(e.target.value)
                explode(0)
                highlight('')
              }}
            >
              <option value="">整车视野</option>
              {wheels.map((w) => (
                <option key={w} value={w}>
                  {w
                    .replace('Caster', '')
                    .replace('Front', '前')
                    .replace('Rear', '后')
                    .replace('Left', '左')
                    .replace('Right', '右')}{' '}
                  · {w.startsWith('Caster') ? '脚轮' : '驱动轮'}
                </option>
              ))}
            </select>
            {data.caster_count && (!closeup || closeup.startsWith('Caster')) ? (
              <label className="swivel">
                <span>回转</span>
                <input
                  type="range"
                  aria-label="脚轮回转"
                  min="-180"
                  max="180"
                  value={yaw}
                  onChange={(e) => swivel(+e.target.value)}
                />
                <output>{yaw}°</output>
                <button aria-label="脚轮回正" onClick={() => swivel(0)}>
                  <RotateCcw />
                </button>
              </label>
            ) : null}
          </div>
        )}
      </div>
      <div className="editorStage" data-pending={pending || undefined}>
        {data && (
          <VehicleStage
            data={data}
            wheel={closeup}
            yaw={yaw}
            view={view}
            section={section}
            spread={spread}
            envelope={envelope}
            showSensors={property === 'sensors' && guides}
            part={part}
            pick={selectPart}
          />
        )}
        {!data && (
          <div className="stagePlaceholder">
            <Boxes />
            <span>{pending ? '正在校验装配…' : error ? '未能生成装配' : ''}</span>
          </div>
        )}
      </div>
      <div className="editorDock">
        {assembled && excess && !error && !pending && (
          <div className="metricRow">
            {d.model !== 'original' && (
              <div className="metric">
                <b>设计尺寸</b>
                <span>
                  {d.size.join(' × ')}
                  <small>mm</small>
                </span>
              </div>
            )}
            <div className="metric">
              <b>{d.structure?.values.loaded ? '带载包络' : '整机包络'}</b>
              <span>
                {assembled.join(' × ')}
                <small>mm</small>
              </span>
            </div>
          </div>
        )}
        {assembled && excess && !error && !pending && d.model !== 'original' && excess.some(Boolean) && (
          <p className="metricWarn">
            超出设计尺寸：
            {excess
              .map((v, i) => (v ? `${['长', '宽', '高'][i]} +${v} mm` : ''))
              .filter(Boolean)
              .join(' · ')}
            。按实际包络检查通行。
          </p>
        )}
        {part && (
          <div className="partTag">
            {groups[category(part.name)]} · {part.name}　{part.size.map(mm).join(' × ')} mm
          </div>
        )}
        <div className="dockBar">
          <label className="dockToggle">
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
          <label className="dockRange">
            分解
            <input
              type="range"
              min="0"
              max="100"
              value={spread}
              onChange={(e) => {
                focusWheel('')
                explode(+e.target.value)
                outline(false)
              }}
            />
            <output>{spread}%</output>
          </label>
          <button className="dockReset" disabled={!d.structure} onClick={reset}>
            <RotateCcw />
            恢复结构
          </button>
        </div>
        {error && (
          <p role="alert" className="alert">
            {error}
          </p>
        )}
        <p className="editorNote">
          <b>
            {pending
              ? '正在校验装配…'
              : error
                ? data
                  ? '上次有效装配'
                  : '未生成装配'
                : data
                  ? `${data.parts.length} 个零件 · ${data.wheels} 驱动轮 · ${data.caster_count} 脚轮`
                  : ''}
          </b>
          {data && !pending && !error && '　·　'}点选零件切换编辑组 · 拖动旋转 · 滚轮缩放 · 概念装配，非加工图。导出包含离线查看器、GLB、DXF、FreeCAD
          宏和零件表。
        </p>
      </div>
    </section>
  )
  const showDrive = !(d.model === 'original' && label === 'carter')
  const profile = t.profiles?.[label]
  const loaded = !!d.structure?.values.loaded
  const cargoMismatch = showDrive && d.design_physics && loaded !== !!d.design_physics.cargo_kg
  return (
    <>
      <section className="card partsTree" aria-label="装配对象">
        <h3>
          <Boxes />
          装配对象 <small>{data?.parts.length ?? '—'}</small>
        </h3>
        <input
          type="search"
          aria-label="搜索装配零件"
          placeholder="按分组或零件名查找"
          value={query}
          onChange={(e) => search(e.target.value)}
        />

        {error && <small>当前装配无效，请先修正参数。</small>}
        {!error &&
          data &&
          (Object.keys(groups) as StructureGroup[]).map((groupKey) => {
            const rows = data.parts.filter(
              (item) =>
                category(item.name) === groupKey &&
                (groups[groupKey] + item.name).toLowerCase().includes(query.trim().toLowerCase()),
            )
            if (!rows.length) return null
            return (
              <details key={groupKey} open={!!query || (!!part && category(part.name) === groupKey)}>
                <summary>
                  {groups[groupKey]} <small>{rows.length}</small>
                </summary>
                <div className="partList">
                  {rows.map((item) => (
                    <button
                      key={item.name}
                      title={item.name}
                      aria-pressed={part === item}
                      onClick={() => {
                        focusWheel('')
                        show('整车')
                        selectPart(item)
                      }}
                    >
                      {item.name}
                    </button>
                  ))}
                </div>
              </details>
            )
          })}
        {data &&
          !error &&
          query &&
          !data.parts.some((item) =>
            (groups[category(item.name)] + item.name).toLowerCase().includes(query.trim().toLowerCase()),
          ) && <p>无匹配零件</p>}
      </section>
      {preview}
      <section className="card inspector vehicleProperties" aria-label="车辆属性">
        <div className="propertyHeader">
          <h3 className="inspectorTitle">
            <SlidersHorizontal />
            车辆属性
          </h3>
          <div className="propertyCategories" role="group" aria-label="属性分类">
            {(Object.keys(categories) as Property[])
              .filter((key) => (key === 'sensors' ? d.model !== 'original' : key !== 'drive' || showDrive))
              .map((key) => (
                <button
                  key={key}
                  aria-pressed={property === key}
                  onClick={() => {
                    setProperty(key)
                    if (key === 'sensors') {
                      focusWheel('')
                      show('整车')
                      explode(0)
                      displayGuides(true)
                    }
                  }}
                >
                  {categories[key]}
                </button>
              ))}
          </div>
          {property === 'structure' && part && (
            <div className="selectedPart">
              <strong>{part.name}</strong>
              <div>尺寸 · {part.size.map(mm).join(' × ')} mm</div>
              <div>装配位置 · {part.position.map(mm).join(' / ')} mm</div>
            </div>
          )}
          {cargoMismatch && property !== 'drive' && (
            <p className="alert" role="alert">
              {loaded ? '已安装载荷，请填写正的载荷质量。' : '未安装载荷，载荷质量应为 0。'}
              <button
                onClick={() => {
                  setProperty('drive')
                }}
              >
                调整驱动参数
              </button>
            </p>
          )}
          {!profile && (
            <p className="alert" role="alert">
              请更新 Studio 服务以加载运动参数。
            </p>
          )}
          {d.model !== 'original' && !t.structures?.[d.model] && property !== 'structure' && (
            <p className="alert">请重启 Studio 后端以载入结构参数。</p>
          )}
        </div>
        {property === 'chassis' && (
          <div className="chassisPanel">
            <VehicleForm {...props} />
          </div>
        )}
        {property === 'structure' && (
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
        {property === 'drive' && (
          <div>
            <DesignDrive {...props} />
          </div>
        )}
        {property === 'motion' && (
          <div>
            <Tuning {...props} />
          </div>
        )}
        {property === 'sensors' && (
          <div className="sensorPanel">
            <h3>传感器安装</h3>
            <StructureForm
              {...props}
              group="sensors"
              choose={select}
              liftLimit={error ? undefined : data?.lift_limit_mm}
            />
            {error && (
              <p role="alert" className="alert">
                {error} · 画布保留上次有效装配。
              </p>
            )}
            {!pending && !error && data?.sensors && (
              <>
                <label className="toggle">
                  <input
                    type="checkbox"
                    checked={guides}
                    onChange={(e) => {
                      displayGuides(e.target.checked)
                      focusWheel('')
                      show('整车')
                      explode(0)
                    }}
                  />
                  显示视野 · 整车合拢状态
                </label>
                <p>青色：扫描扇区；橙红：自身遮挡；蓝色：相机视锥。弧线长度不代表量程。</p>
                <div className="navDerived">
                  <strong>安装坐标 · base_link / mm</strong>
                  <dl>
                    {data.sensors.scanners.map((scan) => (
                      <div key={scan.name}>
                        <dt>{scan.name === 'FrontLeft' ? '前左' : '后右'}扫描器</dt>
                        <dd>{scan.origin.map(mm).join(' / ')}</dd>
                      </div>
                    ))}
                    {data.sensors.lidar && (
                      <>
                        <dt>雷达中心</dt>
                        <dd>{data.sensors.lidar.map(mm).join(' / ')}</dd>
                      </>
                    )}
                    {data.sensors.camera && (
                      <>
                        <dt>相机光心</dt>
                        <dd>{data.sensors.camera.map(mm).join(' / ')}</dd>
                        <dt>水平 / 垂直视场</dt>
                        <dd>
                          {data.sensors.horizontal_deg}° / {data.sensors.vertical_deg.toFixed(1)}°
                        </dd>
                        <dt>无遮挡时地面近盲距</dt>
                        <dd>{data.sensors.ground_near_m?.toFixed(2)} m</dd>
                      </>
                    )}
                    <dt>含安装件总高</dt>
                    <dd>{+data.dimensions.envelope_height_mm.toFixed(1)} mm</dd>
                  </dl>
                </div>
                {data.coverage && (
                  <div className="coverageAudit">
                    <h4>安装视野检查</h4>
                    {data.sensors.lidar && (
                      <p className={data.coverage.roof_blocked_deg ? 'shadowNote' : ''}>
                        {d.structure?.values.integrated_sensors ? '板下' : '顶部'}扫描面 · 遮挡约{' '}
                        {data.coverage.roof_blocked_deg}° / 360°（1° 采样）
                      </p>
                    )}
                    {data.coverage.cameras.map((c) => {
                      const count = Object.values(c.blocked).reduce((x, y) => x + y, 0)
                      return (
                        <p key={c.name} className={count ? 'shadowNote' : ''}>
                          {
                            (
                              { Front: '前视', Rear: '后视', Left: '左侧', Right: '右侧' } as Record<
                                string,
                                string
                              >
                            )[c.name]
                          }
                          相机 · {count}/{c.total} 条采样线被遮挡 {Object.keys(c.blocked).join('、')}
                        </p>
                      )
                    })}
                    {data.coverage.height_matrix && (
                      <details className="heightStudy">
                        <summary>
                          按目标高度对照覆盖率 ·{' '}
                          {d.structure?.values.mounted_navigation ? '闭环双雷达' : '已装扫描器'}
                        </summary>
                        <p>
                          假设目标从地面向上延伸。百分比是可见采样点占比，不是检出概率；悬空障碍需另行测试。
                        </p>
                        <div style={{ overflowX: 'auto' }}>
                          <table>
                            <thead>
                              <tr>
                                <th>高 mm</th>
                                {Object.keys(data.coverage.directions).map((k) => (
                                  <th key={k}>{k}</th>
                                ))}
                              </tr>
                            </thead>
                            <tbody>
                              {Object.entries(data.coverage.height_matrix).map(([h, values]) => (
                                <tr key={h}>
                                  <th>{h}</th>
                                  {Object.entries(values).map(([k, v]) => (
                                    <td key={k} style={{ color: v === 0 ? '#b43d29' : undefined }}>
                                      {v}%
                                    </td>
                                  ))}
                                </tr>
                              ))}
                            </tbody>
                          </table>
                        </div>
                      </details>
                    )}
                    <h4>300 mm 目标 · 扫描器覆盖</h4>
                    {Object.entries(data.coverage.directions).map(([k, v]) => (
                      <div className="coverageBar" key={k}>
                        <span>{k}</span>
                        <meter min={0} max={100} value={v} />
                        <span>{v}%</span>
                      </div>
                    ))}
                    <p>
                      目标高 300 mm，在整车包络外 0.3 和 1 m 沿迎车面采样。旋转按最大回转半径外 0.3 m
                      采样。闭环模式只统计前左与后右扫描器。均不含相机、虚拟导航射线或环境遮挡。
                    </p>
                  </div>
                )}
                <p>安装与通行仍需复核；简化几何不代表实物、认证保护区或制动验证。</p>
              </>
            )}
          </div>
        )}
      </section>
    </>
  )
}
