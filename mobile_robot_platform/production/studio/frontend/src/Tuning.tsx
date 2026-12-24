import { RotateCcw } from 'lucide-react'
import { Numeric, type Props } from './Workspace'
import './navigation.css'
export function Tuning({ draft: d, template: t, edit }: Props) {
  const name = d.model === 'original' ? t.original : d.model
  const p = t.profiles?.[name]
  if (!p) return <p>请更新 Studio 服务以加载参数。</p>
  const values = d.motion ?? {}
  const set = (k: string, n: number) => edit({ motion: { ...values, [k]: n } })
  const forward = Number(p.forward ?? t.draft.speed)
  const edited = Object.keys(values).length > 0 || d.speed !== forward
  const motionField = (k: string, label: string, defaultValue = Number(p[k]), step = 0.01) => (
    <div className="tuningField" key={k}>
      <Numeric label={label} step={step} value={values[k] ?? defaultValue} set={(v) => set(k, v)} />
      <small>
        默认 {Number(defaultValue.toFixed(5))}
        <button
          type="button"
          title="还原"
          aria-label={'还原：' + label}
          disabled={!(k in values)}
          onClick={() => {
            const next = { ...values }
            delete next[k]
            edit({ motion: next })
          }}
        >
          <RotateCcw />
        </button>
      </small>
    </div>
  )
  if (d.model === 'original') return <p>原车运动标定只读。切换参数化底盘后可调整。</p>
  return (
    <details className="tuning" open>
      <summary>
        <span>运动控制参数</span>
        <em data-on={edited || undefined}>{edited ? '已调整' : '默认'}</em>
      </summary>
      <div className="tuningGrid">
      <div className="tuningField">
        <Numeric label="最大前进速度 m/s" step={0.01} value={d.speed} set={(speed) => edit({ speed })} />
        <small>
          默认 {forward}
          <button
            type="button"
            title="还原"
            aria-label="还原：最大前进速度"
            disabled={d.speed === forward}
            onClick={() => edit({ speed: forward })}
          >
            <RotateCcw />
          </button>
        </small>
      </div>
      {motionField('reverse', '倒车限速 m/s')}
      {!!p.lateral && motionField('lateral', '底盘横移上限 m/s')}
      {motionField('yaw_rate', '最大角速度 rad/s')}
      {motionField('linear_accel', '线加速度 m/s²')}
      {motionField('angular_accel', '角加速度 rad/s²')}
      {motionField('fine_speed', '精停速度 m/s（≤ 0.05）', Number(p.fine_speed), 0.005)}
      </div>
      <button
        type="button"
        className="tuningReset"
        disabled={!Object.keys(values).length && d.speed === Number(p.forward ?? t.draft.speed)}
        onClick={() => edit({ motion: {}, speed: Number(p.forward ?? t.draft.speed) })}
      >
        <RotateCcw />
        <span>恢复运动默认参数</span>
      </button>
    </details>
  )
}
