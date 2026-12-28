import { useEffect, useState } from 'react'
import { api, message, models, type Draft, type Template } from './api'
import { controllerLabel, plannerLabel } from './Workspace'
import './navigationTuning.css'

const scenes = { site: 'FAB 现场 · fab_map_true', fab: '历史对照 · FAB 三机台合成场' }
type Scene = keyof typeof scenes
type Run = {
  stage: 'screen' | 'validation'
  changes: Record<string, number>
  stress?: boolean
  drive_response?: { tau_ms: number; affected: number; steps: number }
  site: string
  repeat: number
  eligible: boolean
  observed?: Record<string, number>
  navigation?: { center_mm: number | null; yaw_deg: number | null }
  final?: { center_mm: number | null; yaw_deg: number | null }
  elapsed_s?: number
  precision_s?: number
  intervention_s?: number
  translation?: { reverse_m: number }
  failures?: string[]
  aisle?: { heading_p95_deg: number | null; cross_track_p95_mm: number | null; traversed?: boolean; against_path_m?: number }
}
type Candidate = {
  index: number; changes: Record<string, number>; passed: number; total: number
  by_site?: Record<string, Record<string, number> | null>
  site_regressions?: Record<string, string[]>
}
type Lab = {
  state: 'idle' | 'running' | 'stopping' | 'finished' | 'error' | 'cancelled'
  catalog: Record<string, Record<string, string[]>>
  heading: string[]
  request?: { profile: Draft; scene?: Scene; fields: string[]; mode: string; repeat: number; joint?: boolean; robust?: boolean }
  current?: Run
  rows: Run[]
  error?: string
  summary?: {
    scene?: Scene; decision: string; regressions: string[]; error?: string
    recommended?: Record<string, number>
    baseline?: Record<string, number>
    selected: number | null
    candidates: Candidate[]
    checks: Candidate[]
  }
}
const sites: Record<string, string> = {
  aisle: '通道去程', return: '通道返程', open: '空旷点', turn: '转向点', diagonal: '斜向点',
  near: '近障碍', side: '短横移', reverse: '短倒车',
}
const verdict: Record<string, string> = {
  baseline_failed: '基线试验未通过，无法比较', incomplete: '基线证据不足，已停止筛选', screen_failed: '没有通过初筛的参数',
  validation_failed: '独立复核未通过，保留原值', baseline: '原值排名最优，保留原值',
  tradeoff: '候选未全面优于原值，保留原值', recommend: '候选通过独立复核，可进一步试用',
}
const scores: Record<string, string> = {
  center_mm: '导航中心误差', yaw_deg: '导航航向误差', total_s: '总耗时', intervention_s: '防碰撞介入时长',
  reverse_m: '导航倒行距离', against_path_m: '逆路径方向位移', heading_p95_deg: '直道车头偏角', course_p95_deg: '行进偏角', cross_track_p95_mm: '横偏', off_heading: '未对正里程占比',
}
const siteLabel = (site: string) => {
  const [id, condition] = site.split('@')
  return (sites[id.replace(/^site-/, '')] ?? id) + (condition === 'stress' ? '（扰动）' : '')
}
const stage = (r: Run) => `${r.stage === 'screen' ? '初筛' : '复核'} · ${siteLabel(r.site)}${r.stress ? '（扰动）' : ''} · 第 ${r.repeat} 轮`
const fmt = (v?: number | null) => v == null ? '—' : Number(v.toFixed(5))
const running = (lab?: Lab) => lab?.state === 'running' || lab?.state === 'stopping'

function GoalComparison({ title, group, selected }: { title: string; group?: Candidate[]; selected: number | null }) {
  if (!selected || !group?.length) return null
  const original = group[0].by_site
  const chosen = group.find(c => c.index === selected)
  if (!original || !chosen?.by_site) return null
  const differences = Object.entries(chosen.site_regressions ?? {})
  if (!differences.length) return null
  return <details>
    <summary>{title} · {differences.map(([site]) => siteLabel(site)).join('、')}有指标变差</summary>
    <p>各目标分别取重复试验的最差值，箭头左侧为原值，右侧为候选。</p>
    {differences.map(([site, keys]) => <div className="screenTrial" key={site}>
      <b>{siteLabel(site)}</b>
      {keys.map(k => <p key={k}>{scores[k]} {fmt(original[site]?.[k])} → {fmt(chosen.by_site?.[site]?.[k])} {
        k.endsWith('_s') ? 's' : k.endsWith('_mm') ? 'mm' : k.endsWith('_deg') ? '°' : k.endsWith('_m') ? 'm' : ''}</p>)}
    </div>)}
  </details>
}

export function NavigationTuning({ draft: d, template: t }: { draft: Draft; template: Template }) {
  const [lab, setLab] = useState<Lab>()
  const [error, fail] = useState('')
  const [pending, wait] = useState(false)
  const [scene, setScene] = useState<Scene>('site')
  const [choice, choose] = useState('')
  const [extra, setExtra] = useState<string[]>([])
  const [repeat, times] = useState(2)
  const [direct, setDirect] = useState(false)
  const [joint, setJoint] = useState(false)
  const [robust, setRobust] = useState(false)
  useEffect(() => {
    if (pending) return
    const cancel = new AbortController()
    let timer: number
    async function poll() {
      try {
        const data = await api<Lab>('navigation-tuning', undefined, cancel.signal)
        if (cancel.signal.aborted) return
        setLab(data)
        timer = window.setTimeout(poll, running(data) ? 1500 : 6000)
      } catch (err) {
        if (!cancel.signal.aborted) {
          fail(message(err))
          timer = window.setTimeout(poll, 5000)
        }
      }
    }
    poll()
    return () => { cancel.abort(); clearTimeout(timer) }
  }, [pending])
  const planner = d.planner === 'smac2d' && d.controller !== 'graceful' && d.model !== 'differential' ? 'smac' : d.planner
  const fields = lab?.catalog[d.model]?.[`${planner}/${d.controller}`] ?? []
  const field = fields.includes(choice) ? choice : fields[0]
  const selected = t.nav_fields[field]
  const heading = (key: string) => lab?.heading.includes(key)
  const others = fields.filter(k => k !== field && !heading(k) && !heading(field))
  const targets = [field, ...others.filter(k => extra.includes(k))]
  const paired = targets.length === 2 && joint
  const label = (key: string) => t.nav_fields[key]?.label ?? key
  const describe = (values: Record<string, number>) => Object.entries(values).map(([k, v]) => `${label(k)} ${fmt(v)}`).join('、')
  const preset = t.point_strategies?.[d.model]?.find(s => s.controller === d.controller && s.planner === planner)
  const unsupported = d.vehicle_source === 'supplier' || d.model === 'original' || !field || !preset
  const { model, size, speed, motion, structure, controller } = d
  const active = running(lab)
  const summary = lab?.summary
  const request = lab?.request
  const p = request?.profile
  async function submit(stop: boolean) {
    wait(true)
    fail('')
    try {
      const data = await api<Lab>(`navigation-tuning${stop ? '/stop' : ''}`, stop ? {} : {
        profile: { model, size, speed, motion, structure, planner, controller },
        scene, fields: targets, repeat, joint: paired, robust, mode: direct ? 'direct' : 'strategy',
      })
      setLab(data)
    } catch (err) { fail(message(err)) } finally { wait(false) }
  }
  return <div className="navScreening">
    <h4>自动调参 · 单点对照</h4>
    <p>使用所选车的尺寸、载荷与运动上限，按当前组合的单点预设建立基线。固定 25 mm 栅格、100 mm 净距和严格停车验收。项目地图、工位和手动覆盖不参与，不会写回项目。</p>
    {!active && lab && (unsupported ? <p role="status">请选用支持二维单点预演的自研底盘和组合。</p> : <>
      <label>对照地图<select value={scene} onChange={e => setScene(e.target.value as Scene)}>
        <option value="site">{scenes.site}</option>
        <option value="fab">{scenes.fab}</option>
      </select></label>
      <label>筛选参数<select value={field} onChange={e => { choose(e.target.value); setExtra([]); setJoint(false) }}>
        {fields.map(k => <option key={k} value={k}>{t.nav_fields[k].label}</option>)}
      </select></label>
      <p><code>{field}</code> · {selected.effect}</p>
      {others.length > 0 ? <details className="screenFactors">
        <summary>同批对照 · 已选 {targets.length} 项</summary>
        {others.map(k => <label key={k}>
          <input type="checkbox" checked={extra.includes(k)} onChange={e => setExtra(e.target.checked ? [...extra, k] : extra.filter(v => v !== k))} />
          {label(k)}
        </label>)}
        <p>默认逐项改变，共用原值对照。恰好选择两项可加测联合变化。直道朝向单独对照。</p>
      </details> : heading(field) && <p>直道朝向单独筛选，去程初筛后复核返程、短横移、短倒车和近障碍目标。</p>}
      {targets.length === 2 && <label>
        <input type="checkbox" checked={joint} onChange={e => setJoint(e.target.checked)} />
        加测两个参数同时变化的组合（最多 4 组）
      </label>}
      <label>
        <input type="checkbox" checked={robust} onChange={e => setRobust(e.target.checked)} />
        追加扰动复核
      </label>
      {robust && <p>复核每个目标时追加一次相同轮数的对照。雷达噪声 10 mm、延迟 100 ms、丢帧 5%，导航驱动建速时间常数 80 ms。各条件单独判定。</p>}
      <div className="screenOptions">
        <label>停车方式<select value={direct ? 'direct' : 'strategy'} onChange={e => setDirect(e.target.value === 'direct')}>
          <option value="strategy">{preset.precision_stop ? '预设含追加精停' : '预设不追加精停'}</option>
          <option value="direct">关闭追加精停和可选末段</option>
        </select></label>
        <label>每点重复<select value={repeat} onChange={e => times(Number(e.target.value))}>
          {[1,2,3].map(n => <option key={n} value={n}>{n} 次</option>)}
        </select></label>
      </div>
      <p>先测原值和相邻候选（约 ±20%，受步长与上下限影响），再换目标复核。串行运行需数分钟，期间占用二维预演。{controller === 'nmpc' && 'NMPC 自身的低速对正保持开启。'}</p>
      <button className="screenRun" type="button" disabled={pending} onClick={() => submit(false)}>开始自动调参 · {targets.length} 项</button>
    </>)}
    {error && <p role="alert">{error}</p>}
    {p && request && lab && <div className="screenResult">
      <b>{active ? '正在调参' : '最近一次调参'} · {models[p.model]} · {plannerLabel(p.planner, p.model, p.controller)} + {controllerLabel(p.controller)}</b>
      <p>对照地图 · {scenes[summary?.scene ?? request.scene ?? 'fab']}</p>
      <p>{p.size.join(' × ')} mm · {request.fields.map(label).join('、')} · {request.mode === 'direct' ? '关闭追加精停和可选末段' : '单点预设'}{request.joint && ' · 含联合变化'}{request.robust && ' · 含扰动复核'}</p>
      <div role="status">{lab.state === 'stopping' ? '正在停止…' : active ? (lab.current ? stage(lab.current) : '正在准备基线…') :
        lab.state === 'cancelled' ? '已停止，未给出建议' : lab.error || (summary && verdict[summary.decision])}
        {lab.rows.length > 0 && <p>合格 {lab.rows.filter(r => r.eligible).length} / 已执行 {lab.rows.length} 次</p>}
      </div>
      {active && <button type="button" disabled={pending || lab.state === 'stopping'} onClick={() => submit(true)}>停止调参</button>}
      {summary?.baseline && <p>基线读回 {describe(summary.baseline)}<br />{summary.recommended ? `建议试用 ${describe(summary.recommended)}` : '无替换建议'}</p>}
      {!!summary?.regressions.length && <p>变差的指标包括{summary.regressions.map(k => scores[k] ?? k).join('、')}。</p>}
      {summary && (summary.candidates[0]?.by_site ? <>
        <GoalComparison title="初筛" group={summary.candidates} selected={summary.selected} />
        <GoalComparison title="复核" group={summary.checks} selected={summary.selected} />
      </> : summary.baseline && <p>旧版记录只比较了组内最差值，未逐个目标核对。</p>)}
      {summary?.candidates.map(c => <div className="screenLine" key={c.index}>
        <span>{c.index ? `候选 ${describe(c.changes)}` : '基线'}{summary.selected === c.index ? ' · 进入复核' : ''}</span>
        <span>初筛 {c.passed} / {c.total}</span>
      </div>)}
      {lab.rows.length > 0 && <details><summary>逐次读回与误差 · {lab.rows.length}</summary>
        {lab.rows.map((r, i) => <div className="screenTrial" key={i}>
          <b>{stage(r)} · {r.eligible ? '合格' : '未通过'}</b>
          <p>{Object.keys(r.changes).length ? `候选 ${describe(r.changes)}` : '基线'} · 读回 {r.observed ? describe(r.observed) : '—'}</p>
          <p>导航停稳 · 中心 {fmt(r.navigation?.center_mm)} mm / {fmt(r.navigation?.yaw_deg)}°<br />最终 {fmt(r.final?.center_mm)} mm / {fmt(r.final?.yaw_deg)}°</p>
          <p>导航 {fmt(r.elapsed_s)} s · 精停 {fmt(r.precision_s)} s · 防碰撞介入 {fmt(r.intervention_s)} s
            {r.translation?.reverse_m != null && <> · 导航倒行 {fmt(r.translation.reverse_m)} m</>}</p>
          {r.drive_response && <p>建速 {r.drive_response.tau_ms} ms · 影响 {r.drive_response.affected} / {r.drive_response.steps} 步</p>}
          {r.aisle && <p>直道 P95 车头 {fmt(r.aisle.heading_p95_deg)}° · 横偏 {fmt(r.aisle.cross_track_p95_mm)} mm
            {r.aisle.traversed === false ? ' · 未穿过直道测量段' : r.aisle.against_path_m != null && ` · 逆路径位移 ${fmt(r.aisle.against_path_m)} m`}</p>}
          {!r.eligible && <p className="screenFailure">{r.failures?.join(' · ') || '读回、停稳或采样证据不足'}</p>}
        </div>)}
      </details>}
    </div>}
  </div>
}
