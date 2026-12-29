import { useEffect, useState, type ReactNode } from 'react'
import { CheckCircle2, MapPin, ShieldCheck, TriangleAlert } from 'lucide-react'
import { api, models, type Check, type Draft, type Scene, type Stop } from './api'
import { countVisits } from './RouteEditor'

type Mode = 'single' | 'matrix' | 'fleet'
type Pt = [number, number]

const xy = (pose: number[]) => pose.slice(0, 2).map((v) => v.toFixed(2)).join(', ') + ' m'
const CAR_COLORS = ['#0071e3', '#1f9d55', '#e07b00', '#8b5cf6', '#d70015', '#0ea5e9']
const modeName: Record<Mode, string> = { single: '单车试验', fleet: '车队试验', matrix: '对比选型' }

function stopLabel(s: Stop | undefined, id: string) {
  if (!s) return id
  return s.id + ' · ' + (s.face || s.machine_root || '自由点')
}

type RowProps = {
  label: string
  edit?: { label: string; onClick: () => void }
  children: ReactNode
}
function Row({ label, edit, children }: RowProps) {
  return (
    <>
      <dt>{label}</dt>
      <dd>
        <span className="reviewValue">{children}</span>
        {edit && (
          <button type="button" className="reviewRowEdit" onClick={edit.onClick}>
            {edit.label}
          </button>
        )}
      </dd>
    </>
  )
}

type Marker = { p: Pt; text: string; fill: string; textFill?: string; stroke?: string; title: string }
type Leg = { pts: Pt[]; color: string; dash?: boolean }

function MiniMap({
  draft,
  stops,
  plan,
  check,
  mode,
  clearance,
}: {
  draft: Draft
  stops: Stop[]
  plan?: Draft['fleet_plan']
  check?: Check
  mode: Mode
  clearance: number
}) {
  const [scene, setScene] = useState<Scene>()
  const [mapError, setMapError] = useState('')
  useEffect(() => {
    const ctrl = new AbortController()
    setScene(undefined)
    setMapError('')
    api<Scene>('scene/' + draft.source, draft.layout ?? null, ctrl.signal)
      .then((data) => {
        if (!ctrl.signal.aborted) setScene(data)
      })
      .catch((e) => {
        if (!ctrl.signal.aborted) setMapError(e instanceof Error ? e.message : String(e))
      })
    return () => ctrl.abort()
  }, [draft.source, draft.layout])

  const jobs = plan?.jobs ?? []
  const routes = plan?.routes ?? []
  const profiles = plan?.profiles ?? []
  const keepouts = draft.keepouts ?? []
  const zones = plan?.zones ?? []
  const bays = plan?.bays ?? []
  const legs: Leg[] = []
  const markers: Marker[] = []
  const bounds: Pt[] = []
  const stopOrder = new Map<string, number>()
  const take = (p: Pt) => {
    bounds.push(p)
    return p
  }
  const poseFullOf = (id: string): number[] | null => {
    const s = stops.find((v) => v.id === id)
    if (!s) return null
    const p =
      s.goal_center_map ??
      check?.stations?.find((d) => d.target.id === s.id)?.center ??
      s.station_map
    return p && p.length >= 2 ? [p[0], p[1], p[2] ?? 0] : null
  }
  const poseOf = (id: string): Pt | null => {
    const p = poseFullOf(id)
    return p ? [p[0], p[1]] : null
  }
  const orderStop = (id: string) => {
    if (!stopOrder.has(id)) stopOrder.set(id, stopOrder.size + 1)
    return stopOrder.get(id)!
  }
  const startPt: Pt | null =
    mode === 'fleet' || draft.missing_start ? null : take([draft.start[0], draft.start[1]])

  if (mode !== 'fleet') {
    if (startPt) markers.push({ p: startPt, text: '起', fill: '#1f9d55', title: '起点' })
    const route = mode === 'single' ? draft.route ?? null : null
    const singleGoal = mode === 'single' && !!draft.single_goal && !route
    if (route) {
      const pts: Pt[] = []
      if (startPt) pts.push(startPt)
      route.ids.forEach((id) => {
        const p = poseOf(id)
        if (!p) return
        take(p)
        orderStop(id)
        pts.push(p)
      })
      if (route.return_home && startPt) pts.push(startPt)
      if (pts.length > 1) legs.push({ pts, color: '#0a5fc2' })
    } else if (stops.length && !singleGoal) {
      stops.forEach((s) => {
        const p = poseOf(s.id)
        if (!p) return
        take(p)
        orderStop(s.id)
        if (startPt) legs.push({ pts: [startPt, p], color: '#8aa7c4', dash: true })
      })
    } else if (!draft.missing_goal) {
      const g = take([draft.goal[0], draft.goal[1]])
      markers.push({ p: g, text: '终', fill: '#e07b00', title: '目标' })
      if (startPt) legs.push({ pts: [startPt, g], color: '#0a5fc2' })
    }
  } else {
    jobs.forEach((job, i) => {
      const color = CAR_COLORS[i % CAR_COLORS.length]
      const s: Pt | null = plan?.missing_starts?.includes(i) ? null : take([job[0], job[1]])
      if (s) markers.push({ p: s, text: '起' + (i + 1), fill: color, title: `车 ${i + 1} 起点` })
      const route = routes[i]
      if (route) {
        const pts: Pt[] = []
        if (s) pts.push(s)
        route.ids.forEach((id) => {
          const p = poseOf(id)
          if (!p) return
          take(p)
          orderStop(id)
          pts.push(p)
        })
        if (route.return_home && s) pts.push(s)
        if (pts.length > 1) legs.push({ pts, color })
      } else if (!plan?.missing_goals?.includes(i)) {
        const g = take([job[3], job[4]])
        markers.push({ p: g, text: '终' + (i + 1), fill: color, title: `车 ${i + 1} 目标` })
        if (s) legs.push({ pts: [s, g], color })
      }
    })
  }

  stops.forEach((s) => {
    const order = stopOrder.get(s.id)
    if (!order) return
    const p = poseOf(s.id)
    if (!p) return
    markers.push({
      p,
      text: String(order),
      fill: '#fff',
      textFill: '#a14a00',
      stroke: '#a14a00',
      title: stopLabel(s, s.id),
    })
  })

  for (const [x1, y1, x2, y2] of keepouts) {
    take([x1, y1])
    take([x2, y2])
  }
  for (const z of zones) {
    const [x1, y1, x2, y2] = z.bounds
    take([x1, y1])
    take([x2, y2])
  }
  for (const b of bays) take([b[0], b[1]])

  if (!scene) {
    return (
      <div className="reviewMapCanvas">
        <p className={`reviewMapEmpty${mapError ? ' reviewMapError' : ''}`}>
          {mapError ? `真实场景地图加载失败：${mapError}` : '正在加载真实场景地图…'}
        </p>
      </div>
    )
  }

  const [originX, originY] = [scene.origin?.[0] ?? 0, scene.origin?.[1] ?? 0]
  const X = (x: number) => x - originX
  const Y = (y: number) => scene.height + originY - y
  const P = (x: number, y: number): Pt => [X(x), Y(y)]
  const box = (x1: number, y1: number, x2: number, y2: number) => {
    const ax = X(x1),
      bx = X(x2),
      ay = Y(y1),
      by = Y(y2)
    return { x: Math.min(ax, bx), y: Math.min(ay, by), width: Math.abs(bx - ax), height: Math.abs(by - ay) }
  }
  const unit = Math.max(0.1, scene.width / 70)
  const line = Math.max(0.05, scene.width / 190)
  const boxLine = Math.max(0.04, scene.width / 280)
  const hasTask = !!markers.length || !!legs.length || !!keepouts.length || !!zones.length || !!bays.length

  const primary =
    mode === 'fleet'
      ? jobs.length
        ? { pose: [jobs[0][0], jobs[0][1], jobs[0][2] ?? 0], size: profiles[0]?.size ?? draft.size }
        : null
      : draft.missing_start
        ? null
        : { pose: draft.start, size: draft.size }
  const envL = check ? check.envelope_length_mm / 1000 : primary ? primary.size[0] / 1000 : 0
  const envW = check ? check.envelope_width_mm / 1000 : primary ? primary.size[1] / 1000 : 0
  const spinR = check ? check.spin_diameter_mm / 2000 : 0
  const stopD = check?.stopping_m ?? 0
  const clearM = Math.max(0, draft.static_clearance_m ?? clearance)
  const startX = primary ? primary.pose[0] : 0
  const startY = primary ? primary.pose[1] : 0
  const yawDeg = primary ? ((primary.pose[2] ?? 0) * 180) / Math.PI : 0
  const goalBoxes: { pose: number[]; size: [number, number]; title: string }[] = []
  if (mode !== 'fleet') {
    const route = mode === 'single' ? draft.route ?? null : null
    const singleGoal = mode === 'single' && !!draft.single_goal && !route
    if (route) {
      if (!route.return_home && route.ids.length) {
        const pose = poseFullOf(route.ids[route.ids.length - 1])
        if (pose && envL > 0 && envW > 0) goalBoxes.push({ pose, size: [envL, envW], title: '终点包络' })
      }
    } else if (!(stops.length && !singleGoal)) {
      if (!draft.missing_goal && draft.goal.length >= 2 && envL > 0 && envW > 0)
        goalBoxes.push({ pose: draft.goal, size: [envL, envW], title: '终点包络' })
    }
  } else {
    jobs.forEach((job, i) => {
      if (plan?.missing_goals?.includes(i)) return
      const route = routes[i]
      let pose: number[] | null = null
      if (route) {
        if (!route.return_home && route.ids.length) pose = poseFullOf(route.ids[route.ids.length - 1])
      } else if (job.length >= 5) pose = [job[3], job[4], job[5] ?? 0]
      const size = profiles[i]?.size ?? draft.size
      if (pose && size[0] > 0 && size[1] > 0)
        goalBoxes.push({
          pose,
          size: [size[0] / 1000, size[1] / 1000],
          title: `车 ${i + 1} 终点包络`,
        })
    })
  }

  return (
    <>
      <div className="reviewMapCanvas">
        <svg
          className="reviewMapSvg"
          viewBox={`0 0 ${scene.width} ${scene.height}`}
          role="img"
          aria-label="真实场景任务地图"
        >
          <image
            href={'data:image/png;base64,' + scene.png}
            x={0}
            y={0}
            width={scene.width}
            height={scene.height}
            preserveAspectRatio="none"
          />
          {keepouts.map(([x1, y1, x2, y2], i) => {
            const r = box(x1, y1, x2, y2)
            return (
              <rect
                key={'k' + i}
                {...r}
                fill="#d7001514"
                stroke="#d70015"
                strokeWidth={boxLine}
                strokeDasharray={`${boxLine * 4} ${boxLine * 3}`}
              />
            )
          })}
          {zones.map((z, i) => {
            const r = box(z.bounds[0], z.bounds[1], z.bounds[2], z.bounds[3])
            return (
              <rect
                key={'z' + i}
                {...r}
                fill="#0071e30f"
                stroke="#0071e3"
                strokeWidth={boxLine}
                strokeDasharray={`${boxLine * 4} ${boxLine * 3}`}
              />
            )
          })}
          {bays.map((b, i) => {
            const [x, y] = P(b[0], b[1])
            return (
              <circle
                key={'b' + i}
                cx={x}
                cy={y}
                r={unit * 0.55}
                fill="#fff"
                stroke="#713da2"
                strokeWidth={boxLine}
              />
            )
          })}
          {primary && (
            <g className="reviewMapMeasuresLayer">
              {spinR > 0 && (
                <circle
                  cx={X(startX)}
                  cy={Y(startY)}
                  r={spinR}
                  fill="#0071e30f"
                  stroke="#0071e3"
                  strokeWidth={boxLine * 1.25}
                  strokeDasharray={`${boxLine * 4} ${boxLine * 3}`}
                >
                  <title>旋转半径 {spinR.toFixed(2)} m（直径 {check?.spin_diameter_mm.toFixed(0)} mm）</title>
                </circle>
              )}
              <g transform={`translate(${X(startX).toFixed(2)} ${Y(startY).toFixed(2)}) rotate(${(-yawDeg).toFixed(1)})`}>
                <rect
                  x={-(envL / 2 + clearM)}
                  y={-(envW / 2 + clearM)}
                  width={envL + clearM * 2}
                  height={envW + clearM * 2}
                  fill="#e08b2a16"
                  stroke="#c76b0c"
                  strokeWidth={boxLine * 1.25}
                  strokeDasharray={`${boxLine * 4} ${boxLine * 3}`}
                >
                  <title>静态净距 {clearM > 0 ? '+' + (clearM * 1000).toFixed(0) + ' mm' : '> 0 mm'}</title>
                </rect>
                <rect
                  x={-envL / 2}
                  y={-envW / 2}
                  width={envL}
                  height={envW}
                  rx={boxLine}
                  fill="#0071e324"
                  stroke="#0071e3"
                  strokeWidth={boxLine * 1.3}
                >
                  <title>包络 {envL.toFixed(2)} × {envW.toFixed(2)} m</title>
                </rect>
                <line
                  x1={envL / 2}
                  y1={0}
                  x2={envL / 2 + Math.max(0.12, envW * 0.45)}
                  y2={0}
                  stroke="#0071e3"
                  strokeWidth={boxLine * 1.4}
                />
                {stopD > 0 && (
                  <g>
                    <line
                      x1={envL / 2}
                      y1={0}
                      x2={envL / 2 + stopD}
                      y2={0}
                      stroke="#bf6519"
                      strokeWidth={boxLine * 1.7}
                    >
                      <title>理想制动 {stopD.toFixed(2)} m</title>
                    </line>
                    <polygon
                      points={`${envL / 2 + stopD},0 ${envL / 2 + stopD - Math.max(0.1, unit * 0.5)},${-Math.max(0.07, unit * 0.32)} ${envL / 2 + stopD - Math.max(0.1, unit * 0.5)},${Math.max(0.07, unit * 0.32)}`}
                      fill="#bf6519"
                    />
                  </g>
                )}
              </g>
            </g>
          )}
          {goalBoxes.map((g, i) => {
            const [gl, gw] = g.size
            if (!(gl > 0 && gw > 0)) return null
            const yaw = ((g.pose[2] ?? 0) * 180) / Math.PI
            return (
              <g
                key={'goalenv' + i}
                className="reviewMapGoalEnvelope"
                transform={`translate(${X(g.pose[0]).toFixed(2)} ${Y(g.pose[1]).toFixed(2)}) rotate(${(-yaw).toFixed(1)})`}
              >
                <rect
                  x={-gl / 2}
                  y={-gw / 2}
                  width={gl}
                  height={gw}
                  rx={boxLine}
                  fill="#0071e31f"
                  stroke="#0071e3"
                  strokeWidth={boxLine * 1.3}
                >
                  <title>{g.title} {gl.toFixed(2)} × {gw.toFixed(2)} m</title>
                </rect>
                <line
                  x1={gl / 2}
                  y1={0}
                  x2={gl / 2 + Math.max(0.12, gw * 0.45)}
                  y2={0}
                  stroke="#0071e3"
                  strokeWidth={boxLine * 1.4}
                />
              </g>
            )
          })}
          {legs.map((leg, i) => (
            <polyline
              key={'l' + i}
              points={leg.pts.map((p) => P(p[0], p[1]).join(',')).join(' ')}
              fill="none"
              stroke={leg.color}
              strokeWidth={line}
              strokeLinecap="round"
              strokeLinejoin="round"
              strokeDasharray={leg.dash ? `${boxLine * 5} ${boxLine * 4}` : undefined}
              opacity={0.9}
            />
          ))}
          {markers.map((m, i) => {
            const [x, y] = P(m.p[0], m.p[1])
            const wide = m.text.length > 1
            return (
              <g key={'m' + i} transform={`translate(${x.toFixed(2)} ${y.toFixed(2)})`}>
                <title>{m.title}</title>
                <circle
                  r={wide ? unit * 1.12 : unit}
                  fill={m.fill}
                  stroke={m.stroke ?? '#fff'}
                  strokeWidth={m.stroke ? boxLine * 1.4 : boxLine}
                />
                <text
                  textAnchor="middle"
                  y={wide ? unit * 0.27 : unit * 0.34}
                  fontSize={wide ? unit * 0.76 : unit * 0.96}
                  fontWeight={700}
                  fill={m.textFill ?? '#fff'}
                >
                  {m.text}
                </text>
              </g>
            )
          })}
        </svg>
      </div>
      {primary && (
        <div className="reviewMapMeasures" aria-label="场景图中的车辆约束">
          <span>
            <i className="mEnv" />
            包络 {envL.toFixed(2)} × {envW.toFixed(2)} m
            {goalBoxes.length > 0 ? '（起点 / 终点）' : ''}
          </span>
          {spinR > 0 && (
            <span>
              <i className="mSpin" />
              旋转半径 {spinR.toFixed(2)} m
            </span>
          )}
          {stopD > 0 && (
            <span>
              <i className="mStop" />
              理想制动 {stopD.toFixed(2)} m
            </span>
          )}
          <span>
            <i className="mClear" />
            静态净距 {clearM > 0 ? '+' + (clearM * 1000).toFixed(0) + ' mm' : '> 0 mm'}
            {draft.static_clearance_m != null ? '（项目覆盖）' : ''}
          </span>
        </div>
      )}
      <div className="reviewMapFoot">
        <span className="reviewMapLegend">
          <i style={{ background: '#1f9d55' }} />
          起点
          <i style={{ background: '#e07b00' }} />
          终点
          <i style={{ background: '#a14a00' }} />
          工位
          {!!keepouts.length && (
            <>
              <i style={{ background: '#d70015' }} />
              禁行区
            </>
          )}
          {!!zones.length && (
            <>
              <i style={{ background: '#0071e3' }} />
              交通区
            </>
          )}
        </span>
        <span>{hasTask ? '连线表示任务顺序，实际路径由导航规划' : '尚未放置任务点'}</span>
      </div>
    </>
  )
}

export type ReviewBriefProps = {
  mode: Mode
  draft: Draft
  sceneName: string
  vehicle: string
  navText: string
  taskSummary: string
  stops: Stop[]
  plan?: Draft['fleet_plan']
  clearance: number
  dirty: boolean
  survey: boolean
  compatible: boolean
  check?: Check
  issue?: string
  nav: (id: number) => void
  children?: ReactNode
}

export default function ReviewBrief({
  mode,
  draft,
  sceneName,
  vehicle,
  navText,
  taskSummary,
  stops,
  plan,
  clearance,
  dirty,
  survey,
  compatible,
  check,
  issue,
  nav,
  children,
}: ReviewBriefProps) {
  const jobs = plan?.jobs ?? []
  const routes = plan?.routes ?? []
  const profiles = plan?.profiles ?? []
  const singleGoal = mode === 'single' && !!draft.single_goal && !draft.route
  const fleetMissing = mode === 'fleet' ? Math.max(0, 2 - jobs.length) : 0
  const needsPoint =
    mode === 'fleet'
      ? !!plan?.missing_starts?.length || !!plan?.missing_goals?.some((i) => !routes[i])
      : !!draft.missing_start || (!!draft.missing_goal && (singleGoal || !stops.length))

  const blockers: { text: string; action?: { label: string; run: () => void } }[] = []
  if (!compatible)
    blockers.push({
      text: 'Studio 前后端版本不一致，准备试验已停用',
      action: { label: '刷新页面', run: () => window.location.reload() },
    })
  if (survey)
    blockers.push({
      text: '配准试算尚未计入项目，应用或放弃后才能准备',
      action: { label: '前往地图配准', run: () => nav(6) },
    })
  if (fleetMissing) blockers.push({ text: `车队至少需要两辆车，还需添加 ${fleetMissing} 辆` })
  if (mode === 'fleet') {
    ;(plan?.missing_starts ?? []).forEach((i) =>
      blockers.push({ text: `车 ${i + 1} 起点待放置`, action: { label: '去放置', run: () => nav(0) } }),
    )
    ;(plan?.missing_goals ?? []).forEach((i) => {
      if (!routes[i])
        blockers.push({ text: `车 ${i + 1} 终点待放置`, action: { label: '去放置', run: () => nav(0) } })
    })
  } else {
    if (draft.missing_start)
      blockers.push({ text: '起点待放置', action: { label: '去放置', run: () => nav(0) } })
    if (draft.missing_goal && (singleGoal || !stops.length))
      blockers.push({
        text: singleGoal ? '临时终点待放置' : '目标待放置',
        action: { label: '去放置', run: () => nav(0) },
      })
  }
  if (needsPoint && !blockers.some((b) => b.text.includes('待放置')))
    blockers.push({ text: '起点或目标待补齐', action: { label: '去补齐', run: () => nav(0) } })
  if (issue) blockers.push({ text: issue })

  const warnings = check?.safety_warnings ?? []
  const awaitingCheck = mode !== 'fleet' && !check
  const kind = blockers.length
    ? 'blocked'
    : awaitingCheck
      ? 'pending'
      : warnings.length
        ? 'warn'
        : 'ok'
  const headline = {
    blocked: `暂不能准备 · ${blockers.length} 项待处理`,
    pending: '正在校验输入…',
    warn: '输入预检通过 · 有安全提醒',
    ok: mode === 'fleet' ? '默认车型预检通过 · 实际任务请做全队预检' : '输入预检通过',
  }[kind]
  const StatusIcon = kind === 'ok' ? CheckCircle2 : kind === 'pending' ? ShieldCheck : TriangleAlert
  const notes: string[] = []
  if (dirty)
    notes.push(
      mode === 'single'
        ? '准备时将保存当前项目。'
        : '设计尚未保存。要下次继续编辑，请先点击顶部「保存项目」。',
    )

  const keepouts = draft.keepouts ?? []
  const useStops = mode === 'single' ? stops.length > 0 && !singleGoal : stops.length > 0
  const jobType =
    mode === 'fleet'
      ? plan?.supply
        ? '双车补料'
        : !routes.some(Boolean) && !plan?.auto
          ? '点到点'
          : plan?.dispatch === 'rounds'
            ? '分轮调度'
            : '异步巡回'
      : mode === 'matrix'
        ? stops.length
          ? `全部 ${stops.length} 个工位`
          : '地图目标'
        : draft.route
          ? `巡回 · ${draft.route.ids.length} 站 × ${draft.route.cycles} 圈`
          : stops.length && !singleGoal
            ? `逐站复位 · ${stops.length} 站 × ${draft.station_repeats ?? 1} 趟`
            : '临时终点'

  const matrix = draft.matrix_plan
  const matrixScope = (() => {
    if (!matrix) return '导航策略（默认）'
    const parts: string[] = []
    parts.push(matrix.all ? '全底盘' : models[draft.model] ?? draft.model ?? '原车')
    if (matrix.planners?.length) parts.push('规划 ' + matrix.planners.map((p) => p.toUpperCase()).join('/'))
    if (matrix.controllers?.length)
      parts.push('控制 ' + matrix.controllers.map((c) => c.toUpperCase()).join('/'))
    if (matrix.sweep) parts.push(`${matrix.sweep.key} × ${matrix.sweep.values.length} 档`)
    if (matrix.secondary) parts.push(`${matrix.secondary.key} × ${matrix.secondary.values.length} 档`)
    if (matrix.loads) parts.push('载荷')
    if (matrix.sensor_layouts) parts.push('传感器布局')
    const sweepAxes = matrix.axes.filter(([l, h]) => l !== h)
    if (sweepAxes.length) parts.push('尺寸扫描')
    return parts.join(' · ')
  })()

  return (
    <section className="card padded reviewBrief">
      <div className="reviewHead">
        <h3>
          <span className="trialStepNo">{mode === 'single' ? 2 : 1}</span>核对{mode === 'matrix' ? '选型基准' : '任务'}
        </h3>
        <span className={`reviewModeBadge mode-${mode}`}>{modeName[mode]}</span>
      </div>
      <div className="reviewSummaryRow">
        <strong>{taskSummary}</strong>

        <div className={`reviewStatus ${kind}`} role={kind === 'blocked' ? 'alert' : 'status'}>
        <div className="reviewStatusHead">
          <StatusIcon size={15} />
          <b>{headline}</b>
        </div>
        {!!blockers.length && (
          <ul>
            {blockers.map((b, i) => (
              <li key={i}>
                <span>{b.text}</span>
                {b.action && (
                  <button type="button" onClick={b.action.run}>
                    {b.action.label}
                  </button>
                )}
              </li>
            ))}
          </ul>
        )}
        {!!warnings.length && (
          <ul className="reviewWarnings">
            {warnings.map((w) => (
              <li key={w}>
                <span>{w}</span>
              </li>
            ))}
          </ul>
        )}
        {notes.map((n) => (
          <p key={n}>{n}</p>
        ))}
        </div>
      </div>

      <div className="reviewBody">
        <div className="reviewInfo">
      <dl className="reviewFacts">
        <Row label="项目" edit={{ label: '切换', onClick: () => nav(2) }}>
          {draft.name}
        </Row>
        <Row label="场景" edit={{ label: '修改', onClick: () => nav(6) }}>
          {sceneName} · {stops.length} 个工位
          {survey ? ' · 配准待确认' : ''}
        </Row>

        {mode === 'fleet' ? (
          <>
            <Row label="任务类型" edit={{ label: '修改', onClick: () => nav(0) }}>
              {jobType}
              {plan?.auto ? ' · 自动分析通道' : ''}
              {plan?.standby ? ` · 备用位 ${plan.standby}` : ''}
            </Row>
            <Row label="车队" edit={{ label: '修改', onClick: () => nav(0) }}>
              <ul className="reviewFleet">
                {jobs.map((job, i) => {
                  const m = profiles[i] ?? draft
                  const route = routes[i]
                  const missStart = plan?.missing_starts?.includes(i)
                  const missGoal = plan?.missing_goals?.includes(i) && !route
                  return (
                    <li key={i}>
                      <i style={{ background: CAR_COLORS[i % CAR_COLORS.length] }} />
                      <b>车 {i + 1}</b>
                      <span>
                        {models[m.model] ?? m.model ?? '车型'} · {m.size.join(' × ')} mm
                      </span>
                      <span className="reviewFleetTask">
                        {missStart
                          ? '起点待放置'
                          : route
                            ? `起点 → ${route.ids.join(' → ')}${route.return_home ? ' → 起点' : ''} · ${route.cycles} 圈`
                            : `${xy(job.slice(0, 2))} → ${missGoal ? '终点待放置' : xy(job.slice(3, 5))}`}
                      </span>
                    </li>
                  )
                })}
                {!jobs.length && <li className="reviewMissing">尚未添加车辆</li>}
              </ul>
            </Row>
            <Row label="禁行区" edit={{ label: '修改', onClick: () => nav(6) }}>
              {keepouts.length ? `${keepouts.length} 个 · 写入试验地图` : '无'}
            </Row>
            <Row label="交通区" edit={{ label: '修改', onClick: () => nav(6) }}>
              {plan?.zones.length ?? 0} 个{plan?.auto ? ' · 自动分析通道' : ''}
              {plan?.bays?.length ? ` · 退让位 ${plan.bays.length} 个` : ''}
            </Row>
          </>
        ) : (
          <>
            <Row label={mode === 'matrix' ? '基准车辆' : '车辆'} edit={{ label: '修改', onClick: () => nav(1) }}>
              {vehicle} · {draft.size.join(' × ')} mm
            </Row>
            <Row label={mode === 'matrix' ? '基准导航' : '导航'} edit={{ label: '修改', onClick: () => nav(12) }}>
              {navText}
            </Row>
            <Row label="起点" edit={{ label: '调整', onClick: () => nav(0) }}>
              {draft.missing_start ? <em className="reviewMissing">待放置</em> : xy(draft.start)}
            </Row>
            {mode === 'single' && draft.route ? (
              <>
                <Row label="巡回" edit={{ label: '修改', onClick: () => nav(0) }}>
                  {draft.route.ids.length} 站 × {draft.route.cycles} 圈 · 共 {countVisits(draft.route)} 段
                  {draft.route.return_home ? ' · 每圈返回起点' : ''}
                </Row>
                <Row label="站点顺序">
                  <span className="reviewPath">
                    {draft.route.ids.map((id) => stopLabel(stops.find((s) => s.id === id), id)).join(' → ')}
                    {draft.route.return_home ? ' → 起点' : ''}
                  </span>
                </Row>
              </>
            ) : useStops ? (
              <>
                <Row label="工位" edit={{ label: '修改', onClick: () => nav(6) }}>
                  <span className="reviewPath">{stops.map((s) => stopLabel(s, s.id)).join('、')}</span>
                </Row>
                <Row label={mode === 'matrix' ? '每站趟数' : '逐站复位'} edit={{ label: '修改', onClick: () => nav(0) }}>
                  {mode === 'matrix'
                    ? `每站 ${draft.station_repeats ?? 1} 趟`
                    : `${stops.length} 站 × 每站 ${draft.station_repeats ?? 1} 趟 · 每趟从起点重新出发`}
                </Row>
              </>
            ) : (
              <Row label="目标" edit={{ label: '调整', onClick: () => nav(0) }}>
                {draft.missing_goal ? <em className="reviewMissing">待放置</em> : xy(draft.goal)}
              </Row>
            )}
            {mode === 'matrix' && (
              <Row label="对比范围" edit={{ label: '修改', onClick: () => nav(0) }}>
                {matrixScope}
              </Row>
            )}
            {mode === 'single' && (
              <Row label="禁行区" edit={{ label: '修改', onClick: () => nav(6) }}>
                {keepouts.length ? `${keepouts.length} 个 · 写入试验地图` : '无'}
              </Row>
            )}
          </>
        )}
      </dl>

      {mode === 'matrix' && (
        <p className="reviewMatrixNote">
          各方案使用相同起点，{stops.length ? '逐个测试全部工位' : '驶向地图目标'}。不沿用巡回顺序或车队调度。
        </p>
      )}

      {check && (
        <div className="reviewMetrics" aria-label="预检指标">
          <div>
            <small>包络</small>
            <b>
              {check.envelope_width_mm.toFixed(0)} × {check.envelope_length_mm.toFixed(0)} ×{' '}
              {check.envelope_height_mm.toFixed(0)} mm
            </b>
          </div>
          <div>
            <small>旋转直径</small>
            <b>{check.spin_diameter_mm.toFixed(0)} mm</b>
          </div>
          <div>
            <small>理想制动</small>
            <b>{check.stopping_m.toFixed(2)} m</b>
          </div>
          <div>
            <small>含扫描与更新延迟估算</small>
            <b>{check.estimated_stop_m == null ? '—' : check.estimated_stop_m.toFixed(2) + ' m'}</b>
          </div>
          <div>
            <small>静态净距</small>
            <b>
              &gt; {((draft.static_clearance_m ?? clearance) * 1000).toFixed(0)} mm
              {draft.static_clearance_m != null ? '（项目覆盖）' : ''}
            </b>
          </div>
          <p className="reviewMetricNote">
            净距取自场景配置或场景画幅中的项目覆盖值。路径可达性、碰撞与精停结果仍需由实际仿真验证。
          </p>
        </div>
      )}
        </div>

      <div className="reviewMap">
        <div className="reviewMapHead">
          <span>任务场景图</span>
          <button type="button" onClick={() => nav(6)}>
            <MapPin size={13} />
            在场景中查看
          </button>
        </div>
        <MiniMap draft={draft} stops={stops} plan={plan} check={check} mode={mode} clearance={clearance} />
      </div>
      </div>

      <div className="reviewFoot">
        <p className="reviewNext">
          {blockers.length
            ? '处理上述问题后才能准备试验。'
            : '确认无误后准备试验；准备完成后前往仿真运行，挂载场景并确认启动。'}
        </p>

        <div className="actions">
          <button onClick={() => nav(0)}>{mode === 'fleet' ? '编辑车辆与路线' : '修改任务'}</button>
          <button onClick={() => nav(6)}>修改场景与工位</button>
        </div>
      </div>
      {children}
    </section>
  )
}
