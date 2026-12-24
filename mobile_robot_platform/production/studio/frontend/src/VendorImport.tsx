import { useState } from 'react'
import { api, request, download, message, models, type Draft } from './api'
import type { Props } from './Workspace'

const motionLabels: Record<string, string> = {
  reverse: '倒车限速 m/s',
  lateral: '横移上限 m/s',
  yaw_rate: '最大角速度 rad/s',
  linear_accel: '线加速度 m/s²',
  angular_accel: '角加速度 rad/s²',
  fine_speed: '精停速度 m/s',
}
const chassis = Object.entries(models).filter(([k]) =>
  ['differential', 'mecanum', 'orthogonal_omni', 'dual_steer'].includes(k),
)
type Preview = { patch: Partial<Draft> }
export default function VendorImport(
  props: Props & { exportAction: React.ReactNode; toolbar?: React.ReactNode },
) {
  const { draft: d, edit, template } = props
  const [open, show] = useState(false),
    [busy, wait] = useState(false),
    [error, warn] = useState('')
  const [spec, setSpec] = useState<File>()
  const [preview, review] = useState<Preview>()
  const [example, choose] = useState(d.model === 'original' ? 'differential' : d.model)
  async function getFile(guide: boolean) {
    try {
      const body = guide
        ? await (await request('vendor/guide')).blob()
        : new Blob([JSON.stringify(await api('vendor/template/' + example), null, 2)])
      download(body, guide ? 'AMR-厂商资料清单.md' : 'amr-spec.json')
    } catch (e) {
      warn(message(e))
    }
  }
  const inspect = async () => {
    wait(true)
    warn('')
    review(undefined)
    try {
      if (!spec || !spec.name.toLowerCase().endsWith('.json')) throw Error('请选择 JSON 规格表')
      if (spec.size > 65536) throw Error('规格表不得超过 64 KiB')
      const specification = JSON.parse(await spec.text())
      const patch = await api<Partial<Draft>>('vendor/spec', { specification })
      review({ patch })
    } catch (e) {
      warn(e instanceof SyntaxError ? '请按模板检查 JSON 格式' : message(e))
    } finally {
      wait(false)
    }
  }
  return (
    <section className="supplier">
      <div className="bar">
        <h3>{d.vendor ? d.vendor.maker + ' · ' + d.vendor.product : '参数化装配'}</h3>
        {props.toolbar}
        <div className="modelActions">
          <button
            disabled={busy}
            onClick={() => {
              show(!open)
              review(undefined)
              setSpec(undefined)
              warn('')
            }}
          >
            {open ? '收起规格表' : '导入厂商规格'}
          </button>
          {props.exportAction}
        </div>
      </div>
      {d.vendor && (
        <>
          <p>
            {d.vendor.revision && (
              <>
                {d.vendor.revision}
                <br />
              </>
            )}
            此处展示等效底盘。厂商模型文件由「车辆来源」单独选择。
            {!!d.vendor.defaults?.length && (
              <>
                <br />
                导入时未提供的参数　{d.vendor.defaults.join('、')}
              </>
            )}
          </p>
          <button onClick={() => edit({ vendor: null })}>解除规格表关联，保留等效参数</button>
        </>
      )}
      {open && (
        <fieldset
          disabled={busy}
          onChange={() => {
            review(undefined)
            warn('')
          }}
        >
          <h4>1 · 选择规格模板</h4>
          <p>已有规格表可直接进入下一步。此处只读取等效车辆规格。直接加载原车无需填写规格表。</p>
          <div className="supplierFiles">
            <select aria-label="模板底盘" value={example} onChange={(e) => choose(e.target.value)}>
              {chassis.map(([k, v]) => (
                <option key={k} value={k}>
                  {v}
                </option>
              ))}
            </select>
            <button onClick={() => getFile(false)}>下载规格模板</button>
            <button onClick={() => getFile(true)}>下载厂商资料清单</button>
          </div>
          <h4>2 · 读取规格表</h4>
          <label>
            车辆规格 JSON（最大 64 KiB）
            <input type="file" accept=".json" onChange={(e) => setSpec(e.target.files?.[0])} />
          </label>
          <div className="bar">
            <button disabled={!spec} onClick={inspect}>
              {busy ? '校验中…' : '读取并校验'}
            </button>
          </div>
          {error && <p className="alert">{error}</p>}
          {preview && (
            <>
              <p>
                {preview.patch.vendor?.maker} / {preview.patch.vendor?.product} ·{' '}
                {models[preview.patch.model!]} · {preview.patch.size?.join(' × ')} mm · {preview.patch.speed}{' '}
                m/s
              </p>
              <h4>3 · 核对等效试验参数</h4>
              <p>
                {preview.patch.vendor?.revision || '未填写规格版本'} ·{' '}
                {preview.patch.planner
                  ? preview.patch.planner.toUpperCase() + ' / ' + preview.patch.controller?.toUpperCase()
                  : d.controller === 'rpp' && preview.patch.model !== 'differential'
                    ? '全向底盘将改用 DWB'
                    : '沿用项目规划器和控制器'}
              </p>
              <p>
                {preview.patch.vendor?.defaults?.length
                  ? '以下项目采用默认值或按尺寸推算，请复核　' + preview.patch.vendor.defaults.join('、')
                  : '模板中的轮组与运动字段齐全，请核实数值来源。'}
              </p>
              {preview.patch.vendor?.revision?.includes('示例参数') && (
                <p className="alert">这份模板仍标有示例参数。请核对产品数据和版本后再用于选型。</p>
              )}
              {Object.keys(preview.patch.structure?.values ?? {}).length +
                Object.keys(preview.patch.motion ?? {}).length >
                0 && (
                <details>
                  <summary>查看规格表中的轮组与运动参数</summary>
                  <dl className="supplierValues">
                    {Object.entries({ ...preview.patch.structure?.values, ...preview.patch.motion }).map(
                      ([k, v]) => (
                        <div key={k}>
                          <dt>
                            {motionLabels[k] ??
                              template.structures?.[preview.patch.model!]?.controls[k]?.label ??
                              k}
                          </dt>
                          <dd>{String(v)}</dd>
                        </div>
                      ),
                    )}
                  </dl>
                </details>
              )}
              <p>
                应用将替换当前车辆、轮组、载荷和控制参数。未提供的导航调参恢复默认值。仅替换当前选中的车辆。
              </p>
              <button
                className="primary"
                onClick={() => {
                  edit({
                    ...preview.patch,
                    ...(!preview.patch.controller &&
                    d.controller === 'rpp' &&
                    preview.patch.model !== 'differential'
                      ? { controller: 'dwb' }
                      : {}),
                  })
                  show(false)
                  review(undefined)
                  setSpec(undefined)
                }}
              >
                应用到当前车辆
              </button>
            </>
          )}
        </fieldset>
      )}
    </section>
  )
}
