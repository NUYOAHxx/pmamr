import type { RobotPlan, VehicleProfile } from './api'

const labels: Record<string, string> = {
  Left: '左轮',
  Right: '右轮',
  FrontLeft: '左前轮',
  FrontRight: '右前轮',
  RearLeft: '左后轮',
  RearRight: '右后轮',
  FrontLeft_steer: '左前转向',
  RearRight_steer: '右后转向',
}
function keys(model: string) {
  if (model === 'differential') return ['Left', 'Right']
  if (model === 'dual_steer') return ['FrontLeft', 'RearRight', 'FrontLeft_steer', 'RearRight_steer']
  if (model === 'mecanum' || model === 'orthogonal_omni')
    return ['FrontLeft', 'FrontRight', 'RearLeft', 'RearRight']
  return []
}
export function mappingIssue(v: VehicleProfile, original: string) {
  if (v.vehicle_source !== 'supplier') return ''
  const plan = v.robot_plan
  if (!plan?.key) return '请选择厂商车辆文件'
  if (!plan.physical) return ''
  const axes = keys(v.model === 'original' ? original : v.model)
  if (v.structure?.values.loaded) return '请关闭参数化载荷，使用已装载的原车模型'
  if (!axes.length) return '请选择与原车匹配的底盘'
  if (!plan.body?.trim()) return '请填写底盘刚体名称'
  const names = axes.map((k) => plan.joints?.[k]?.name?.trim())
  if (names.some((x) => !x)) return '请填写所有驱动和转向关节名称'
  if ([plan.body, ...names].some((n) => !/^[_\p{ID_Start}][_\p{ID_Continue}]*$/u.test(n ?? '')))
    return '请输入节点名称，请勿填写路径或空格'
  if (new Set(names).size !== names.length) return '每个关节只能使用一次'
  if (Object.keys(plan.joints ?? {}).length !== axes.length) return '底盘已变更，请重新核对映射'
  return ''
}
export function driveLabel(v: VehicleProfile) {
  return v.vehicle_source === 'supplier'
    ? v.robot_plan?.physical
      ? '原车关节驱动'
      : '厂商外观 · 等效驱动'
    : '自建车辆'
}
export function JointMapping({
  profile: v,
  original,
  update,
}: {
  profile: VehicleProfile
  original: string
  update: (patch: Partial<RobotPlan>) => void
}) {
  const plan = v.robot_plan
  if (v.vehicle_source !== 'supplier' || !plan) return null
  const axes = keys(v.model === 'original' ? original : v.model)
  const issue = mappingIssue(v, original)
  const change = (k: string, name: string, sign: number) =>
    update({
      joints: Object.fromEntries(
        axes.map((key) => [key, key === k ? { name, sign } : (plan.joints?.[key] ?? { name: '', sign: 1 })]),
      ),
    })
  return (
    <div className="jointSetup">
      <h3>导航驱动方式</h3>
      <div className="segment">
        <button
          type="button"
          className={!plan.physical ? 'selected' : ''}
          aria-pressed={!plan.physical}
          onClick={() => update({ physical: false })}
        >
          等效驱动
        </button>
        <button
          type="button"
          className={plan.physical ? 'selected' : ''}
          aria-pressed={!!plan.physical}
          onClick={() => update({ physical: true })}
        >
          原车关节驱动
        </button>
      </div>
      {!plan.physical ? (
        <p>按所选底盘参数计算运动，Isaac Sim 加载厂商外观。适合先检查路线与停车空间。</p>
      ) : (
        <>
          <p>Isaac Sim 驱动原车关节，按刚体实测位姿导航。请按厂商资料填写名称，转向零位应与底盘定义一致。</p>
          {plan.name === 'drive-test.usda' && axes[0] === 'Left' && (
            <button
              type="button"
              onClick={() =>
                update({
                  body: 'Body',
                  joints: { Left: { name: 'DriveLeft', sign: 1 }, Right: { name: 'DriveRight', sign: 1 } },
                })
              }
            >
              填入示例车关节
            </button>
          )}
          <label>
            底盘刚体名称
            <input
              value={plan.body || ''}
              placeholder="例如 Body"
              onChange={(e) => update({ body: e.target.value.trim() })}
            />
          </label>
          <div className="jointRow">
            <span>轮位</span>
            <span>关节名称</span>
            <span>方向</span>
          </div>
          {axes.map((k) => {
            const { name = '', sign = 1 } = plan.joints?.[k] ?? {}
            return (
              <div className="jointRow" key={k}>
                <b>{labels[k]}</b>
                <input
                  aria-label={labels[k] + '关节名称'}
                  value={name}
                  placeholder={k.endsWith('_steer') ? '位置驱动' : '速度驱动'}
                  onChange={(e) => change(k, e.target.value.trim(), sign)}
                />
                <select
                  aria-label={labels[k] + '方向'}
                  value={sign}
                  onChange={(e) => change(k, name, +e.target.value)}
                >
                  <option value={1}>正向</option>
                  <option value={-1}>反向</option>
                </select>
              </div>
            )
          })}
          <small>方向相对底盘电机正方向。先在空旷场地做低速轮速检查，确认正反转和轮位。</small>
          {issue ? (
            <p role="status" className="jointStatus">
              {issue}
            </p>
          ) : (
            <p className="flowNote">已填写 {axes.length} 个关节 · 挂载时核验刚体和驱动属性</p>
          )}
        </>
      )}
    </div>
  )
}
