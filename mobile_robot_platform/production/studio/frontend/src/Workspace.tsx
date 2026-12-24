import { lazy, Suspense, useState } from 'react'
import { Box, Navigation } from 'lucide-react'
import { standardSize, models, type Draft, type Template } from './api'

export type Props = {
  draft: Draft
  edit: (patch: Partial<Draft>) => void
  template: Template
}

export function Numeric({
  label,
  value,
  set,
  step = 1,
  bounds,
  inputId,
}: {
  label: string
  value: number
  set: (n: number) => void
  step?: number
  bounds?: [number, number]
  inputId?: string
}) {
  const [text, change] = useState<string>()
  const [invalid, markInvalid] = useState(false)
  const Wrapper = inputId ? 'div' : 'label'
  return (
    <Wrapper>
      {!inputId && label}
      <input
        id={inputId}
        aria-label={inputId ? label : undefined}
        required={!!inputId}
        type="number"
        min={bounds?.[0]}
        max={bounds?.[1]}
        step={bounds && step < 1 ? 'any' : step}
        value={text ?? Number(value.toFixed(5))}
        onChange={(e) => {
          markInvalid(false)
          change(e.target.value)
        }}
        onKeyDown={(e) => {
          if (e.key === 'Enter') e.currentTarget.blur()
        }}
        onBlur={(event) => {
          if (bounds && !event.currentTarget.validity.valid) {
            markInvalid(true)
            change(undefined)
            return
          }
          if (text && Number.isFinite(+text)) set(+text)
          change(undefined)
        }}
      />
      {invalid && bounds && (
        <small role="alert">
          未应用，已恢复原值。请输入 {bounds.join('–')} 范围内的
          {step === 2 ? '偶数' : step === 1 ? '整数' : '数值'}。
        </small>
      )}
    </Wrapper>
  )
}

export function VehicleForm({ draft: d, edit, template: t }: Props) {
  const original = d.model === 'original'
  const choose = (model: string) => {
    if (
      (d.structure ||
        d.vendor ||
        (d.robot_plan?.physical && Object.keys(d.robot_plan.joints ?? {}).length)) &&
      !confirm('切换底盘将重置自定义结构、规格表关联和关节映射，是否继续？')
    )
      return
    edit({
      model,
      ...(d.robot_plan?.physical ? { robot_plan: { ...d.robot_plan, joints: {} } } : {}),
      structure: null,
      vendor: null,
      motion: {},
      nav_tuning: {},
      ...(!t.synthetic
        ? model === 'original'
          ? { size: t.draft.size, speed: t.draft.speed }
          : original
            ? { size: standardSize, speed: Number(t.profiles?.[model]?.forward ?? t.draft.speed) }
            : {}
        : {}),
      controller:
        d.controller === 'rpp' &&
        !['differential', 'carter'].includes(model === 'original' ? t.original : model)
          ? 'dwb'
          : d.controller,
    })
  }
  const options = [
    ...(!t.synthetic ? [{ value: 'original', label: `沿用现场标定 · ${models[t.original]}` }] : []),
    ...Object.entries(models)
      .filter(([v]) => v !== 'carter')
      .map(([value, label]) => ({ value, label })),
  ]
  const supplier = d.vehicle_source === 'supplier'
  return (
    <div className="chassisForm">
      <h3>
        <Box /> 车辆参数
      </h3>
      <div className="chassisChoices" role="group" aria-label="底盘方案">
        {options.map((o) => (
          <button
            key={o.value}
            aria-pressed={o.value === d.model}
            onClick={() => choose(o.value)}
          >
            {o.label}
          </button>
        ))}
      </div>
      {original ? (
        <p className="chassisNote">保留原始轮组、载荷和限速。切换到标准底盘会替换整车配置。</p>
      ) : (
        <>
          <div className="fields chassisDims">
            {['长', '宽', '高'].map((v, i) => (
              <Numeric
                key={v}
                label={v + ' mm'}
                value={d.size[i]}
                set={(n) => edit({ size: d.size.map((x, k) => (k === i ? n : x)) })}
              />
            ))}
          </div>
          <div className="chassisMeta">
            {!d.vendor && !supplier && (
              <button
                disabled={d.size.every((v, i) => v === standardSize[i])}
                onClick={() => edit({ size: standardSize })}
              >
                使用预设 840 × 510 × 612 mm
              </button>
            )}
            <div className="chassisStatusRow">
              {supplier ? (
                <p className="chassisNote">按厂商数据填写导航外廓。尺寸用于通行和停靠计算，不缩放模型。</p>
              ) : (
                <p className="chassisStatus">
                  <i aria-hidden="true" />
                  {d.structure?.values.loaded ? '已安装载荷' : '空载'} ·{' '}
                  {d.structure ? '使用自定义结构' : '轮位随尺寸联动'}
                </p>
              )}
              {(() => {
                const control = t.structures?.[d.model]?.controls.loaded
                if (!control) return null
                const values = d.structure?.values ?? {}
                return (
                  <label className="loadToggle">
                    <input
                      type="checkbox"
                      checked={Boolean(values.loaded ?? control.value)}
                      onChange={(e) =>
                        edit({
                          structure: {
                            model: d.model,
                            values: { ...values, loaded: e.target.checked },
                          },
                        })
                      }
                    />
                    {control.label}
                  </label>
                )
              })()}
            </div>
          </div>
        </>
      )}
    </div>
  )
}

export function NavigationChoices({ draft: d, edit, template: t, member }: Props & { member?: boolean }) {
  const model = d.model === 'original' ? t.original : d.model
  return (
    <>
      <h3>
        <Navigation /> 导航策略
      </h3>
      {!['differential', 'carter'].includes(model) && (
        <>
          <label>
            行驶策略
            <select
              value={d.nav_tuning?.travel_mode ?? 0}
              onChange={(e) =>
                edit({
                  nav_tuning: { ...d.nav_tuning, travel_mode: +e.target.value },
                })
              }
            >
              <option value={0}>直路朝前 · 转弯绕障自动调整（默认）</option>
              <option value={1}>自由全向 · 导航可横移</option>
              <option value={2}>全程禁止横移</option>
            </select>
          </label>
          <p>
            {d.nav_tuning?.travel_mode === 1
              ? '导航可侧行、斜行和倒车。'
              : d.nav_tuning?.travel_mode === 2
                ? '导航只前进或转向，精停和进出工位时也不横移，必要时可直线倒车。'
                : '直路优先车头朝前。弯道或前方有障碍时，可横移、斜行或倒车。通过后恢复朝前，末端仍可横移精停。'}
          </p>
        </>
      )}
      <div className="navAlgorithms">
        <label>
          全局规划器
          <select value={d.planner} onChange={(e) => edit({ planner: e.target.value })}>
            <option value="navfn">NavFn</option>
            <option value="smac">Smac</option>
          </select>
        </label>
        <label>
          局部控制器
          <select value={d.controller} onChange={(e) => edit({ controller: e.target.value })}>
            <option value="dwb">DWB</option>
            <option value="mppi">MPPI</option>
            {['differential', 'carter'].includes(model) && <option value="rpp">RPP</option>}
          </select>
        </label>
      </div>
      {!member && (
        <div className="navRtf">
          <label className="toggle">
            <input
              type="checkbox"
              checked={d.low_rtf}
              onChange={(e) => edit({ low_rtf: e.target.checked })}
            />
            低实时率模式 <small>LOW RTF</small>
          </label>
          <p>适合算力共享时使用。物理反馈超时仍为 0.75 秒。</p>
        </div>
      )}
    </>
  )
}

const VehicleEditor = lazy(() => import('./VehicleEditor'))
export function Assembly(props: Props & { member: boolean }) {
  return (
    <Suspense fallback={<p>载入车辆设计器…</p>}>
      <VehicleEditor
        key={[props.draft.source, props.draft.model, props.draft.vendor?.product].join(':')}
        {...props}
      />
    </Suspense>
  )
}
