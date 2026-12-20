type Values = Record<string, number>
const basic: Record<string, string> = {
  body_kg: '车体质量 kg',
  wheel_kg: '单个驱动轮 kg',
  cargo_kg: '载荷 kg',
  static_mu: '静摩擦系数',
  dynamic_mu: '动摩擦系数',
  torque_nm: '驱动转矩 Nm',
  drive_damping: '驱动阻尼',
}
const center = ['com_x_mm', 'com_y_mm', 'com_z_mm']
const inertia = ['ixx', 'iyy', 'izz', 'ixy', 'ixz', 'iyz']
export const defaults = {
  body_kg: 80,
  wheel_kg: 2,
  cargo_kg: 0,
  static_mu: 0.8,
  dynamic_mu: 0.65,
  torque_nm: 12,
  drive_damping: 20,
}
export function clean(value: Values): Values {
  return Object.fromEntries(Object.entries(value).filter(([, v]) => v != null))
}
export function PhysicsFields({ values, set }: { values: Values; set: (p: Values) => void }) {
  const field = (key: string, label: string) => (
    <label key={key}>
      {label}
      <input
        type="number"
        step="any"
        required
        value={Number.isFinite(values[key]) ? values[key] : ''}
        onChange={(e) => set({ ...values, [key]: e.target.valueAsNumber })}
      />
    </label>
  )
  function toggle(fields: string[], enabled: boolean) {
    const out = { ...values }
    for (const k of fields)
      if (enabled) out[k] = k.startsWith('com_') ? 0 : NaN
      else delete out[k]
    if (!enabled && fields === center) for (const k of inertia) delete out[k]
    set(out)
  }
  return (
    <>
      <div className="physicalGrid">{Object.entries(basic).map(([k, label]) => field(k, label))}</div>
      <label className="toggle">
        <input
          type="checkbox"
          checked={center[0] in values}
          onChange={(e) => toggle(center, e.target.checked)}
        />{' '}
        自定义车体质心
      </label>
      {center[0] in values && (
        <>
          <p>以车身水平外廓中心、地面为原点，X 向前，Y 向左，Z 向上。</p>
          <div className="physicalGrid">{center.map((k, i) => field(k, 'XYZ'[i] + ' mm'))}</div>
          <label className="toggle">
            <input
              type="checkbox"
              checked={'ixx' in values}
              onChange={(e) => toggle(inertia, e.target.checked)}
            />{' '}
            自定义质心处惯量矩阵（kg·m²）
          </label>
          {'ixx' in values && (
            <div className="physicalGrid">{inertia.map((k) => field(k, k.toUpperCase()))}</div>
          )}
        </>
      )}
    </>
  )
}

export function DesignDrive({ draft, edit, template }: import('./Workspace').Props) {
  if (draft.vehicle_source === 'supplier' || (draft.model === 'original' && template.original === 'carter'))
    return null
  const data = draft.design_physics
  const loaded = !!draft.structure?.values.loaded
  return (
    <div className="jointSetup">
      <h3>驱动方式</h3>
      <div className="segment">
        <button
          type="button"
          aria-pressed={!data}
          className={!data ? 'selected' : ''}
          onClick={() => {
            if (data && confirm('切换为运动学将清除本车物理参数，保留路线和底盘。继续吗？'))
              edit({ design_physics: null })
          }}
        >
          运动学
        </button>
        <button
          type="button"
          aria-pressed={!!data}
          className={data ? 'selected' : ''}
          onClick={() => {
            if (!data)
              edit({
                design_physics: {
                  ...defaults,
                  ...clean(template.physics_defaults ?? {}),
                  ...clean(draft.vendor?.physics ?? {}),
                },
              })
          }}
        >
          PhysX 关节驱动
        </button>
      </div>
      {!data ? (
        <small>按底盘运动学计算行驶轨迹。要测试驱动力、轮滑和制动响应，请选择 PhysX。</small>
      ) : (
        <>
          <p>Isaac Sim 将按轮组和载荷生成动态机构。质量、摩擦和电机参数请按实车核对。</p>
          <PhysicsFields values={data} set={(design_physics) => edit({ design_physics })} />
          {loaded !== !!data.cargo_kg && (
            <p className="jointStatus">
              {loaded ? '已安装载荷，请填写正的载荷质量。' : '未安装载荷，载荷质量应为 0。'}
            </p>
          )}
        </>
      )}
    </div>
  )
}
