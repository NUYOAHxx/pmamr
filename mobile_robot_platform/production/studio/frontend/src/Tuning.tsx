import { Numeric, type Props } from './Workspace'
import './navigation.css'
export function Tuning({ draft: d, template: t, edit }: Props) {
  const name = d.model === 'original' ? t.original : d.model
  const p = t.profiles?.[name]
  if (!p) return <p>请更新 Studio 服务以加载参数。</p>
  const values = d.motion ?? {}
  const set = (k: string, n: number) => edit({ motion: { ...values, [k]: n } })
  const motionField = (k: string, label: string, defaultValue = Number(p[k]), step = 0.01) => (
    <div className="tuningField" key={k}>
      <Numeric label={label} step={step} value={values[k] ?? defaultValue} set={(v) => set(k, v)} />
    </div>
  )
  if (d.model === 'original') return <p>原车运动标定只读。切换参数化底盘后可调整。</p>
  return (
    <details className="tuning" open>
      <summary>运动控制参数 · {Object.keys(values).length ? '已调整' : '默认'}</summary>
      <Numeric label="最大前进速度 m/s" step={0.1} value={d.speed} set={(speed) => edit({ speed })} />
      {motionField('reverse', '倒车限速 m/s')}
      {!!p.lateral && motionField('lateral', '底盘横移上限 m/s')}
      {motionField('yaw_rate', '最大角速度 rad/s')}
      {motionField('linear_accel', '线加速度 m/s²')}
      {motionField('angular_accel', '角加速度 rad/s²')}
      {motionField('fine_speed', '精停速度 m/s（≤ 0.05）', Number(p.fine_speed), 0.005)}
      <button
        disabled={!Object.keys(values).length && d.speed === Number(p.forward ?? t.draft.speed)}
        onClick={() => edit({ motion: {}, speed: Number(p.forward ?? t.draft.speed) })}
      >
        恢复运动默认参数
      </button>
    </details>
  )
}
