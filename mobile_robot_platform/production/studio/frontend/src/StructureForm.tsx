import { RotateCcw } from 'lucide-react'
import type { StructureGroup } from './api'
import { Numeric, type Props } from './Workspace'
import './vehicle.css'
export const groups: Record<StructureGroup, string> = {
  body: '机柜与传感',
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
  choose,
}: Props & { group: StructureGroup; choose: (group: StructureGroup) => void }) {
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
  function update(key: string, value: number | boolean) {
    edit({ structure: { model: d.model, values: { ...values, [key]: value } } })
  }
  function restore(key?: string) {
    const next = Object.fromEntries(
      Object.entries(values).filter(([k]) => (key ? k !== key : spec.controls[k]?.group !== group)),
    )
    edit({ structure: Object.keys(next).length ? { model: d.model, values: next } : null })
  }
  return (
    <div className="structureForm">
      <div className="bar">
        <div className="segment">
          {(Object.keys(groups) as StructureGroup[])
            .filter(
              (g) =>
                (d.vehicle_source !== 'supplier' || g === 'drive') && options.some(([, o]) => o.group === g),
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
      <div className="structureInputs">
        {options
          .filter(([key, o]) => o.group === group && (group !== 'load' || key === 'loaded' || values.loaded))
          .map(([key, o]) => {
            const changed = key in values
            if (typeof o.value === 'boolean')
              return (
                <label className="toggle" key={key}>
                  <input
                    type="checkbox"
                    checked={Boolean(values[key] ?? o.value)}
                    onChange={(e) => update(key, e.target.checked)}
                  />
                  {o.label}
                </label>
              )
            const linked = o.linked
            const automatic = linked === null ? o.value : (o.value * d.size[linked]) / spec.size[linked]
            return (
              <div key={key} className={changed ? 'tuned' : ''}>
                <Numeric
                  label={o.label}
                  value={Number(values[key] ?? automatic)}
                  step={o.step}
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
                    `${o.low} – ${o.high}`
                  )}
                </small>
              </div>
            )
          })}
      </div>
      <p>
        {group === 'drive'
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
