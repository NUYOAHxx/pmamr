import { RotateCcw } from 'lucide-react'
import type { StructureGroup } from './api'
import { Numeric, type Props } from './Workspace'
import './vehicle.css'
export const groups: Record<StructureGroup, string> = {
  body: '机柜',
  sensors: '传感器',
  drive: '驱动轮组',
  caster: '随动脚轮',
  deck: '承载平台',
  load: '载荷',
}
export function LoadToggle({ draft, template, edit }: Props) {
  const control = template.structures?.[draft.model]?.controls.loaded
  if (!control || draft.model === 'original') return null
  const values = draft.structure?.values ?? {}
  return (
    <label className="toggle">
      <input
        type="checkbox"
        checked={Boolean(values.loaded ?? control.value)}
        onChange={(e) =>
          edit({ structure: { model: draft.model, values: { ...values, loaded: e.target.checked } } })
        }
      />
      {control.label}
    </label>
  )
}

export function StructureForm({
  draft: d,
  template: t,
  edit,
  group,
  liftLimit,
  choose,
}: Props & { liftLimit?: number; group: StructureGroup; choose: (group: StructureGroup) => void }) {
  const spec = t.structures?.[d.model]
  if (!spec)
    return (
      <p>
        {d.model === 'original'
          ? '当前使用现场标定，结构只读。切换到自研底盘后可以修改。'
          : '请重启 Studio 后端以载入结构参数。'}
      </p>
    )
  const values = d.structure?.values ?? {},
    options = Object.entries(spec.controls)
  const installed = [
    'front_camera',
    'rear_camera',
    'side_cameras',
    'roof_lidar',
    'low_front',
    'low_rear',
  ].some((k) => values[k])
  const integrated = Boolean(values.integrated_sensors ?? !installed)
  const mounted = Boolean(values.mounted_navigation)
  const blocked =
    d.mode === 'fleet' ||
    d.vehicle_source === 'supplier' ||
    !!d.entry_mm ||
    !!d.design_physics ||
    (d.mode === 'matrix' && d.matrix_plan?.sensor_layouts != null)
  const setKit = (patch: Record<string, boolean | number>) =>
    edit({ structure: { model: d.model, values: { ...values, integrated_sensors: integrated, ...patch } } })
  function update(key: string, value: number | boolean) {
    edit({
      structure: {
        model: d.model,
        values: {
          ...values,
          ...(group === 'sensors' ? { integrated_sensors: integrated } : {}),
          [key]: value,
          ...(key === 'front_camera' && !value ? { record_rgb: false, record_depth: false } : {}),
          ...(key === 'record_rgb' && !value ? { record_depth: false } : {}),
          ...(['low_front', 'low_rear', 'roof_lidar'].includes(key) &&
          !value &&
          !['low_front', 'low_rear', 'roof_lidar'].some((k) => k !== key && values[k])
            ? { scan_record: false }
            : {}),
        },
      },
    })
  }
  function restore(key?: string) {
    const next = Object.fromEntries(
      Object.entries(values).filter(([k]) => (key ? k !== key : spec.controls[k]?.group !== group)),
    )
    edit({ structure: Object.keys(next).length ? { model: d.model, values: next } : null })
  }
  return (
    <div className="structureForm">
      {group !== 'sensors' && (
        <div className="bar">
          <div className="segment">
            {(Object.keys(groups) as StructureGroup[])
              .filter(
                (g) =>
                  g !== 'sensors' &&
                  (d.vehicle_source !== 'supplier' || g === 'drive') &&
                  options.some(([, o]) => o.group === g),
              )
              .map((g) => (
                <button
                  key={g}
                  aria-pressed={g === group}
                  className={g === group ? 'selected' : ''}
                  onClick={() => choose(g)}
                >
                  {groups[g]}
                </button>
              ))}
          </div>
          <button
            disabled={!options.some(([k, o]) => o.group === group && k in values)}
            onClick={() => restore()}
          >
            <RotateCcw /> 恢复本组
          </button>
        </div>
      )}
      {group === 'sensors' && (
        <>
          <div className="kitChoices">
            <b>机械布局</b>
            <div role="group" aria-label="传感器结构">
              <button
                type="button"
                aria-pressed={integrated}
                onClick={() => setKit({ integrated_sensors: true })}
              >
                内嵌式
              </button>
              <button
                type="button"
                aria-pressed={!integrated}
                onClick={() => setKit({ integrated_sensors: false })}
              >
                外置支架
              </button>
            </div>
            <p>
              {integrated
                ? '相机嵌入机身，水平雷达位于承载板下方。顶面留给货物，立柱会遮挡部分方向。'
                : '保留原外置安装方案。立柱增加总高，后视与侧视相机外伸 35 mm。'}
            </p>
            <button type="button" onClick={() => setKit({ low_front: true, low_rear: true })}>
              加装对角双扫描器
            </button>
            <button
              type="button"
              onClick={() =>
                setKit({
                  integrated_sensors: true,
                  low_front: true,
                  low_rear: true,
                  front_camera: true,
                  rear_camera: true,
                  side_cameras: true,
                  roof_lidar: true,
                })
              }
            >
              全传感器内嵌方案
            </button>
            <b>导航观测源</b>
            <div role="group" aria-label="导航观测源">
              <button
                type="button"
                aria-pressed={!mounted}
                onClick={() => setKit({ mounted_navigation: false })}
              >
                三层虚拟基准
              </button>
              <button
                type="button"
                aria-pressed={mounted}
                disabled={!!blocked}
                onClick={() => setKit({ mounted_navigation: true, low_front: true, low_rear: true })}
              >
                双扫描器闭环
              </button>
            </div>
            <p>
              {blocked
                ? '闭环仅支持自研单车仿真，不支持车队、物理车、布局对照或自动切入。'
                : mounted
                  ? '前左和后右扫描器为地图与碰撞监控提供观测。不是相机或 RTX 导航；仅适用于仿真。'
                  : '车体中心三层理想射线驱动导航。安装设备不会自动改变导航数据源。'}
            </p>
            {mounted && <p>闭环要求双扫描器同时在线。请将测距延迟与丢失率设为零。</p>}
          </div>
          {!integrated && (values.roof_lidar || values.front_camera) && (
            <p>
              支架相对车身中心，前 +X、左 +Y。高度为顶板至雷达扫描面。水平时相机低 80
              mm。高货允许遮挡，不能与设备相交。
            </p>
          )}
        </>
      )}
      <div className="structureInputs">
        {options
          .filter(([key, o]) => o.group === group && (group !== 'load' || key === 'loaded' || values.loaded))
          .filter(([key]) => {
            if (group !== 'sensors') return true
            if (['integrated_sensors', 'mounted_navigation'].includes(key)) return false
            if (key === 'front_lift_mm') return values.low_front
            if (key === 'rear_lift_mm') return values.low_rear
            if (key === 'record_depth') return values.front_camera && values.record_rgb
            if (key === 'record_rgb' || key.startsWith('camera_')) return values.front_camera
            if (key.startsWith('mast_')) return !integrated && (values.front_camera || values.roof_lidar)
            if (key === 'scan_record') return values.roof_lidar || values.low_front || values.low_rear
            if (key.startsWith('scan_')) return values.scan_record || mounted
            return true
          })
          .map(([key, o]) => {
            const changed = key in values
            if (typeof o.value === 'boolean')
              return (
                <label className="toggle" key={key}>
                  <input
                    type="checkbox"
                    disabled={mounted && ['low_front', 'low_rear'].includes(key)}
                    checked={Boolean(values[key] ?? o.value)}
                    onChange={(e) => update(key, e.target.checked)}
                  />
                  {integrated && key === 'roof_lidar' ? '安装板下水平激光雷达' : o.label}
                </label>
              )
            const high = key.endsWith('_lift_mm') && liftLimit !== undefined ? liftLimit : o.high
            const linked = o.linked
            const automatic = linked === null ? o.value : (o.value * d.size[linked]) / spec.size[linked]
            return (
              <div key={key} className={changed ? 'tuned' : ''}>
                <Numeric
                  label={o.label}
                  value={Number(values[key] ?? automatic)}
                  step={o.step}
                  bounds={group === 'sensors' ? [o.low, high] : undefined}
                  set={(n) => update(key, n)}
                />
                <small>
                  {changed ? (
                    <button onClick={() => restore(key)} title={'恢复 ' + o.label}>
                      <RotateCcw />
                      {linked === null ? '恢复默认' : '恢复联动'}
                    </button>
                  ) : linked !== null ? (
                    '随车身联动'
                  ) : (
                    `${o.low} – ${high}`
                  )}
                </small>
              </div>
            )
          })}
      </div>
      {group === 'sensors' && (
        <button type="button" onClick={() => restore()}>
          恢复传感器组
        </button>
      )}
      <p>
        {group === 'sensors'
          ? '独立记录中的延迟只改变可用时间戳。RGB-D 记录需要完整 Kit 渲染环境。几何可见不代表传感器实测通过。'
          : group === 'drive'
            ? '左右对称安装。手动修改轴距或轮距后，改车长宽不会再缩放该项。'
            : group === 'caster'
              ? '脚轮须预留完整回转空间。差速车的脚轮轴距和轮距填 0 表示自动布置。'
              : group === 'load'
                ? '偏移相对平台中心。载荷影响包络和工位换算，不代表物理质量或额定载重。'
                : group === 'deck'
                  ? '四个安装孔随平台尺寸联动。孔径受板面尺寸约束，导出前请核对实际孔径。'
                  : '圆角和急停按钮按机柜可用空间限幅。扫描平面高度决定传感器标定，不移动装饰窗口。'}
      </p>
    </div>
  )
}
