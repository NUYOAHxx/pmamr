import { confirmAction } from './confirmAction'
import './style.css'
import './designFlow.css'
import './workflow.css'
import './studioLayout.css'
import { mappingIssue, driveLabel } from './JointMapping'
import RobotTrial from './RobotTrial'
import Validation from './Validation'
import Guide from './Guide'
import Projects from './Projects'
import { Fleet, snapshot } from './Advanced'
import Matrix from './Matrix'
import { memo, type ReactElement, useEffect, useState, useMemo } from 'react'
import { createRoot } from 'react-dom/client'
import {
  Undo2,
  Redo2,
  House,
  ListChecks,
  ListOrdered,
  ChevronDown,
  BookOpen,
  Activity,
  ArrowLeft,
  ArrowRight,
  Box,
  CheckCircle2,
  ChevronsRight,
  Clipboard,
  Copy,
  FolderOpen,
  History as Clock,
  Layers3,
  Factory,
  Map,
  Monitor,
  Save,
  ShieldCheck,
  TriangleAlert,
  X,
} from 'lucide-react'
import {
  api,
  standardSize,
  message,
  models,
  type Draft,
  type Prepared,
  type Setup,
  type Station,
  type Project,
  type Check,
} from './api'
import { Assembly, RoutePreview } from './Workspace'
import RouteEditor, { countVisits } from './RouteEditor'
import History from './History'
import SceneEditor, { type Survey } from './SceneEditor'
import Simulation from './Simulation'
import TrialQueue, { useTrialQueue } from './TrialQueue'

import { Sidebar, SystemStatus, useEngine, isDesign, type EngineStatus } from './StudioShell'
const pages = [
  ['任务设计', Map],
  ['车辆设计', Box],
  ['项目与资源', FolderOpen],
  ['结果分析', Clock],
  ['联合验收', ShieldCheck],
  ['仿真运行', Monitor],
  ['场景设计', Factory],
  ['使用指南', BookOpen],
  ['工作首页', House],
  ['试验与选型', ListChecks],
  ['系统设置', Activity],
  ['执行队列', ListOrdered],
] as const

function WorkspaceSwitcher({ items, page, nav, numbered }: {
  items: readonly { id: number; detail: string }[]
  page: number
  nav: (id: number) => void
  numbered: boolean
}) {
  return (
    <div className="workspaceSteps" role="group" aria-label={numbered ? '设计步骤' : '试验中心'}>
      {items.map(({ id, detail }, index) => {
        const [title, Icon] = pages[id]
        return (
          <button key={id} aria-label={title} aria-description={detail} title={detail}
            aria-current={page === id ? (numbered ? 'step' : 'page') : undefined}
            onClick={() => id !== page && nav(id)}>
            <Icon aria-hidden="true" />
            <span><b>{numbered && `${index + 1} · `}{title}</b><small>{detail}</small></span>
          </button>
        )
      })}
    </div>
  )
}

const tips = [
  '安排每台车的到站顺序和循环次数。完成后进入试验与选型。',
  '按实际轮组生成装配，设计参数与单车试验共用。',
  '复用车辆与场景，管理项目版本和回收站。',
  '选择一条记录，先看验收状态和关键指标，再查看明细、回放或准备重测。',
  '准备标准试验并复核联合仿真证据。',
  '选好试验并挂载场景后，仍需确认启动。关闭页面不会停止正在运行的试验。',
  '在画布上布置车辆和工位，划定通行区域。切换二维和三维时保留同一套坐标。',
  '从创建项目到验收结果，了解每一步要做什么。',
  '新建场景项目，或从最近的设计继续工作。',
  '沿用当前任务，或比较不同方案。准备只生成试验，进入「仿真运行」确认后才会启动 Isaac Sim。',
  '检查仿真引擎和导航服务连接，查看数据目录和启动参数。',
]
function PathText({ value }: { value: string }) {
  const [feedback, set] = useState('复制完整路径')
  return (
    <div className="copy">
      <code>{value.split('/').at(-1) || value}</code>
      <button
        onClick={async () => {
          try {
            await navigator.clipboard.writeText(value)
            set('已复制')
          } catch {
            window.prompt('请复制完整路径', value)
          }
        }}
      >
        <Copy />
        {feedback}
      </button>
    </div>
  )
}
function quote(value: string) {
  return "'" + value.replace(/'/g, "'\\''") + "'"
}
function launchCommand(paths: NonNullable<Setup['paths']>, multiline = true) {
  const parts = ['python -B -m studio --open --home ' + quote(paths.home), '--runs ' + quote(paths.runs)]
  if (paths.launcher) parts.push('--isaac-sim ' + quote(paths.launcher))
  for (const p of paths.courses) parts.push('--course ' + quote(p))
  for (const p of paths.history) parts.push('--history ' + quote(p))
  for (const p of paths.usd) parts.push('--usd ' + quote(p))
  for (const p of paths.robots) parts.push('--robot ' + quote(p))
  return multiline ? parts.join(' \\\n  ') : parts.join(' ')
}
function DirRow({ label, value, note }: { label: string; value: string; note?: string }) {
  const [feedback, set] = useState('复制')
  return (
    <div className="dirRow">
      <span>{label}</span>
      <code>{value}</code>
      <button
        className="ghost small"
        onClick={async () => {
          try {
            await navigator.clipboard.writeText(value)
            set('已复制')
          } catch {
            window.prompt('请复制完整路径', value)
          }
        }}
      >
        <Copy />
        {feedback}
      </button>
      {note && <small>{note}</small>}
    </div>
  )
}
function Environment({ station: s, paths, engine }: { station?: Station; paths?: Setup['paths']; engine?: EngineStatus }) {
  const [copied, setCopied] = useState('复制启动命令')
  return (
    <section className="card padded env">
      <div className="auditStats">
        <div>
          <span>Isaac Sim</span>
          <b>{!engine ? '正在连接' : engine.online ? '已连接' : engine.starting ? '启动中' : engine.operation || engine.waiting ? '等待回执' : '未连接'}</b>
        </div>
        <div>
          <span>时间线</span>
          <b>
            {!engine?.online
              ? '待连接'
              : engine.busy
                ? '已占用'
                : engine.timeline === 'stopped'
                  ? '已停止'
                  : engine.timeline === 'playing'
                    ? '播放中'
                    : '请核对'}
          </b>
        </div>
        <div>
          <span>ROS 2 · 导航服务</span>
          <b>{s?.online ? '在线' : '未连接'}</b>
        </div>
        <div>
          <span>通信目录</span>
          <b>{!s ? '待检查' : s.socket_ok ? '路径可用' : '路径过长'}</b>
        </div>
      </div>
      <details>
        <summary>服务详情与试验目录</summary>
        <p>
          {engine?.online ? engine.run : engine?.message}　{s?.reason}
        </p>
        {s?.online && (
          <p>
            RViz2 自动启动 · {s.rviz ? '启用' : '未启用'}　显示环境 · {s.display ? '已配置' : '未配置'}
            <br />
            {s.packages.join(' · ') || '未报告已安装的插件'}
          </p>
        )}
        {s && <PathText value={s.path} />}
        <p>连接中断时仍可准备试验。挂载和启动导航试验前会复查服务与依赖。</p>
      </details>
      <details className="dirBlock">
        <summary className="dirHead">
          <h3>
            <FolderOpen />
            目录与配置
          </h3>
          <small>由 Studio 启动参数决定，页面内不可修改；调整后重启 Studio 生效。</small>
        </summary>
        {paths ? (
          <div className="dirList">
            {paths.launcher && <DirRow label="引擎启动脚本" value={paths.launcher} note="从仿真运行页手动启动" />}
            <DirRow label="数据目录" value={paths.home} note="项目数据库与回收目录" />
            <DirRow label="试验目录" value={paths.runs} note="新车试验写入此处，Kit 需指向同一目录" />
            {paths.courses.map((p) => (
              <DirRow key={p} label="受信单车配置" value={p} />
            ))}
            {paths.history.map((p) => (
              <DirRow key={p} label="历史目录" value={p} note="只读，可在结果分析中查看" />
            ))}
            {paths.usd.map((p) => (
              <DirRow key={p} label="USD 根文件" value={p} />
            ))}
            {paths.robots.map((p) => (
              <DirRow key={p} label="原车模型" value={p} />
            ))}
          </div>
        ) : (
          <p className="dirHint">正在读取启动参数…</p>
        )}
        {paths && (
          <div className="dirCmd">
            <code>{launchCommand(paths)}</code>
            <button
              className="ghost small"
              onClick={async () => {
                try {
                  await navigator.clipboard.writeText(launchCommand(paths, false))
                  setCopied('已复制')
                } catch {
                  window.prompt('请复制启动命令', launchCommand(paths, false))
                }
              }}
            >
              <Copy />
              {copied}
            </button>
          </div>
        )}
        <ul className="dirNote">
          <li>
            <strong>为什么页面内不能改</strong>
            <span>目录就是信任边界：Studio 只读写启动时授权的路径，避免页面误改后指向错误目录。</span>
          </li>
          <li>
            <strong>内网机换目录</strong>
            <span>
              在上面这条命令里改成内网路径后重新启动即可，例如把 <code>--runs</code> 指到
              <code>/mnt/intranet/mrp/runs</code>、把 <code>--course</code> 指到内网共享的
              <code>course.json</code>。用 <code>Start Studio.command</code> 启动时参数会原样透传。
            </span>
          </li>
          <li>
            <strong>仿真端指向同一目录</strong>
            <span>
              Kit 启动前设置 <code>MRP_STUDIO=1</code> 与 <code>MRP_RUNS=…</code>，必须和
              <code>--runs</code> 完全一致，否则挂载会失败。
            </span>
          </li>
          <li>
            <strong>其他电脑怎么打开</strong>
            <span>
              服务只监听 <code>127.0.0.1</code>。在运行 Studio 的内网机上直接打开
              <code>http://127.0.0.1:8765/</code>；需要从别的机器访问时用 SSH 隧道
              <code>ssh -L 8765:127.0.0.1:8765 用户@内网主机</code>。
            </span>
          </li>
        </ul>
      </details>
    </section>
  )
}
// Retain at most one scene while switching design tools. Freeze its props while hidden
// so editing vehicle dimensions does not rebuild the invisible scene on each keystroke.
const SceneContents = memo(function SceneContents({ children }: { children: ReactElement; visible: boolean }) {
  return children
}, (_, next) => !next.visible)

function App() {
  const [keepScene, retainScene] = useState(false)
  const [sceneReady, reportScene] = useState(false)
  const [baseMode, editBase] = useState(false)
  const [vehicleReturn, setVehicleReturn] = useState<number | null>(null)
  const [carIndex, selectCar] = useState(0)
  const [sceneTool, setSceneTool] = useState('')
  const [flat, toggleFlat] = useState(false)
  function arrange(tool: string) {
    nav(6)
    setSceneTool(tool)
  }

  const [past, setPast] = useState<Draft[]>([]),
    [future, setFuture] = useState<Draft[]>([])
  function replaceDraft(d: Draft) {
    setPast([])
    setFuture([])
    change(d)
  }
  const [chosen, choose] = useState(() => sessionStorage.getItem('mrp.lastRun') || '')
  useEffect(() => {
    if (chosen) sessionStorage.setItem('mrp.lastRun', chosen)
    else sessionStorage.removeItem('mrp.lastRun')
  }, [chosen])
  const [survey, measure] = useState<Survey[] | null>(null)
  const [setup, init] = useState<Setup>(),
    [station, report] = useState<Station>(),
    [draft, change] = useState<Draft>(),
    [project, link] = useState<Project>()
  const [viewingUsd, viewUsd] = useState(false)
  const nav = (n: number) => {
    if (n === 6 && !keepScene) reportScene(false)
    retainScene(n === 6 || (isDesign(n) && keepScene && !viewingUsd))
    if (n === 1) editBase(false)
    setVehicleReturn(null)
    if (!isDesign(n)) setSceneTool('')
    viewUsd(false)
    go(n)
    window.scrollTo(0, 0)
  }
  const [page, go] = useState(8),
    [busy, working] = useState(''),
    [error, warn] = useState(''),
    [result, ready] = useState<Prepared>()
  const trialQueue = useTrialQueue()
  const { engine, reportEngine } = useEngine(page)
  const [compact, setCompact] = useState(() => localStorage.getItem('mrp.compact') === '1')
  const [validation, validated] = useState<{
    draft: Draft
    check?: Check
    issue?: string
  }>()
  useEffect(() => {
    api<Setup>('start')
      .then((data) => {
        init(data)
        const chosen = data.projects.find(
          (p) =>
            p.id === localStorage.getItem('mrp.current') &&
            data.templates.some((t) => t.draft.source === p.draft.source),
        )
        link(chosen)
        change(chosen?.draft || data.templates[0]?.draft)
      })
      .catch((e) => warn(message(e)))
    const poll = () =>
      api<Station>('station')
        .then((state) => report(previous => JSON.stringify(previous) === JSON.stringify(state) ? previous : state))
        .catch(() => report(undefined))
    poll()
    const timer = setInterval(poll, 3000)
    return () => clearInterval(timer)
  }, [])
  const memberIndex =
    page === 1 && !baseMode && draft?.mode === 'fleet'
      ? Math.min(carIndex, (draft.fleet_plan?.jobs.length ?? 0) - 1)
      : -1
  const editing = useMemo(() => {
    if (!draft || memberIndex < 0) return draft
    const plan = draft.fleet_plan!
    const row = plan.jobs[memberIndex]
    const member = plan.profiles?.[memberIndex] ?? snapshot(draft)
    return {
      ...draft,
      vehicle_source: 'design' as const,
      robot_plan: null,
      design_physics: null,
      ...member,
      start: row.slice(0, 3),
      goal: row.slice(3, 6),
    }
  }, [draft, memberIndex])
  const [vehicleStatus, vehicleChecked] = useState<{ input: Draft; error: string }>()
  useEffect(() => {
    if (page !== 1 || !editing || (editing.vehicle_source === 'supplier' && !editing.robot_plan?.key)) return
    const ctrl = new AbortController()
    const timer = setTimeout(
      () =>
        api('vehicle-check', editing, ctrl.signal)
          .then(() => {
            if (!ctrl.signal.aborted) vehicleChecked({ input: editing, error: '' })
          })
          .catch((e) => {
            if (!ctrl.signal.aborted) vehicleChecked({ input: editing, error: message(e) })
          }),
      300,
    )
    return () => {
      ctrl.abort()
      clearTimeout(timer)
    }
  }, [editing, page])
  useEffect(() => {
    if (!draft || ![0, 6, 9].includes(page) || draft.mode === 'fleet') return
    const ctrl = new AbortController()
    const id = setTimeout(
      () =>
        api<Check>('check', draft, ctrl.signal)
          .then((check) => validated({ draft, check }))
          .catch((e) => {
            if (!ctrl.signal.aborted) validated({ draft, issue: message(e) })
          }),
      280,
    )
    return () => {
      clearTimeout(id)
      ctrl.abort()
    }
  }, [draft, page])
  const t = setup?.templates.find((item) => item.draft.source === draft?.source)
  const dirty = !!draft && draft !== (project?.draft || t?.draft)
  useEffect(() => {
    function guard(e: BeforeUnloadEvent) {
      e.preventDefault()
      e.returnValue = true
    }
    if (dirty || survey) window.addEventListener('beforeunload', guard)
    return () => window.removeEventListener('beforeunload', guard)
  }, [dirty, survey])
  if (!setup || !draft || !t)
    return (
      <section className="padded">
        {error || setup?.warnings.join(' · ') || (setup ? '没有可用场景，请检查模板。' : '正在加载项目…')}
        {(error || setup) && <button onClick={() => window.location.reload()}>重新连接</button>}
      </section>
    )
  const edit = (patch: Partial<Draft>) => {
    // Freeze legacy shared settings before the first edit to the default vehicle.
    const plan = draft.fleet_plan
    const fleet_plan =
      plan && !plan.profiles ? { ...plan, profiles: plan.jobs.map(() => snapshot(draft)) } : plan
    setPast((items) => [...items.slice(-49), draft])
    setFuture([])
    change({
      ...draft,
      fleet_plan,
      ...(!draft.stops?.length && patch.stops?.length && !draft.route ? { single_goal: true } : {}),
      ...patch,
    })
    choose('')
    warn('')
  }
  const props = { draft, edit, template: t }
  const runPrepared = (id: string) => {
    choose(id)
    nav(5)
  }
  async function prepareFleet() {
    if (!project || !draft || busy || !setup) return
    working('准备车队')
    warn('')
    try {
      let saved = project
      if (dirty) {
        saved = await api<Project>(`projects?project=${project.id}&revision=${project.revision}`, draft)
        init({ ...setup, projects: [saved, ...setup.projects.filter((p) => p.id !== saved.id)] })
        link(saved)
        replaceDraft(saved.draft)
        localStorage.setItem('mrp.current', saved.id)
      }
      const result = await api<Prepared>(`projects/${saved.id}/prepare-fleet?revision=${saved.revision}`, {})
      choose(result.id)
      ready(result)
    } catch (e) {
      warn(message(e))
    } finally {
      working('')
    }
  }
  const singleGoal = draft.single_goal && !draft.route && draft.mode === 'single'
  const current = validation?.draft === draft ? validation : undefined,
    check = current?.check
  const supplier = draft.vehicle_source === 'supplier'
  const activeVehicle = editing!
  const missing =
    mappingIssue(activeVehicle, t.original) ||
    (vehicleStatus?.input === activeVehicle ? vehicleStatus.error : '正在检查车辆参数…')
  const isVendor = activeVehicle.vehicle_source === 'supplier'
  const plan = draft.fleet_plan
  const profiles = plan?.profiles ?? plan?.jobs.map(() => snapshot(draft)) ?? []
  const updateVehicle = (patch: Partial<Draft>) => {
    if (memberIndex < 0 || !plan) return edit(patch)
    const updated = snapshot({ ...activeVehicle, ...patch })
    edit({ fleet_plan: { ...plan, profiles: profiles.map((p, i) => (i === memberIndex ? updated : p)) } })
  }
  const vehicleProps = { draft: activeVehicle, edit: updateVehicle, template: t }
  const vehicleKey = [project?.id, memberIndex, activeVehicle.source, isVendor].join(':')

  const mode = draft.mode ?? 'single'
  const stops = draft.stops ?? []
  const jobs = draft.fleet_plan?.jobs ?? []
  const fleetMissing = mode === 'fleet' ? Math.max(0, 2 - jobs.length) : 0
  const selection = { carIndex: Math.min(carIndex, Math.max(0, jobs.length - 1)), selectCar }
  const vehicle = supplier
    ? (draft.robot_plan?.name || '待选厂商车') +
      ' · ' +
      driveLabel(draft) +
      ' · ' +
      (models[draft.model] || models[t.original])
    : (draft.design_physics ? '自建 PhysX · ' : '') +
      (draft.vendor?.product || models[draft.model === 'original' ? t.original : draft.model])
  const xy = (pose: number[]) =>
    pose
      .slice(0, 2)
      .map((v) => v.toFixed(2))
      .join(', ') + ' m'
  const taskSummary =
    mode === 'fleet'
      ? (jobs.length || 1) +
        ' 辆车 · ' +
        (draft.fleet_plan?.supply
          ? '双车补料'
          : draft.fleet_plan?.dispatch === 'rounds'
            ? '分轮调度'
            : '异步巡回')
      : mode === 'single' && draft.route
        ? draft.route.ids.length + ' 站 × ' + draft.route.cycles + ' 圈 · ' + countVisits(draft.route) + ' 段'
        : stops.length && !singleGoal
          ? mode === 'matrix'
            ? '全部 ' + stops.length + ' 个工位 × 每站 ' + (draft.station_repeats ?? 1) + ' 趟'
            : stops.length + ' 站 × ' + (draft.station_repeats ?? 1) + ' 趟 · 逐站复位'
          : '临时终点'
  const inDesign = isDesign(page) && !viewingUsd
  const designItems = [
    { id: 1, detail: mode === 'fleet' ? `${jobs.length} 辆车` : vehicle },
    { id: 6, detail: `${survey ? '配准待确认' : t.name} · ${stops.length} 个工位` },
    { id: 0, detail: taskSummary },
  ]
  const queueSummary = trialQueue.problem ? '队列更新异常' : trialQueue.revision < 0 ? '正在同步'
    : `${trialQueue.ids.length} 项 · ${trialQueue.running ? '执行中' : '安排顺序'}`
  const trialItems = [
    { id: 9, detail: taskSummary },
    { id: 11, detail: queueSummary },
    { id: 4, detail: '按需核验仿真证据' },
  ]
  const inTrials = trialItems.some(item => item.id === page)
  const compatible = setup.api_version === 31
  async function open(d: Draft, p?: Project, target = 1) {
    if (p && p.id === project?.id && (dirty || survey)) {
      nav(target)
      return
    }
    if ((dirty || survey) && !(await confirmAction('切换项目', '当前未保存的修改和未应用的配准试算将丢失。', '放弃并切换', true))) return
    measure(null)
    localStorage.setItem('mrp.current', p?.id || '')
    selectCar(0)
    replaceDraft(d)
    link(p)
    warn('')
    choose('')
    nav(target)
  }
  function editVehicleFromTask() {
    setVehicleReturn(0)
    editBase(false)
    viewUsd(false)
    go(1)
    window.scrollTo(0, 0)
  }
  async function create(d: Draft, page: number, fleet = false) {
    if (!setup || busy || !compatible) return
    if ((dirty || survey) && !(await confirmAction('新建项目', '当前未保存的修改和未应用的配准试算将丢失。', '放弃并新建', true))) return
    if (fleet && !d.fleet_plan?.jobs.length) {
      d = {
        ...d,
        mode: 'fleet',
        fleet_plan: {
          jobs: [[...d.start, ...d.goal, 1]],
          profiles: [snapshot(d)],
          routes: [d.route ?? null],
          zones: [],
          auto: false,
          dispatch: 'async',
        },
      }
    }
    working('新建项目')
    try {
      const saved = await api<Project>('projects', d)
      init({ ...setup, projects: [saved, ...setup.projects] })
      measure(null)
      link(saved)
      selectCar(0)
      replaceDraft(saved.draft)
      localStorage.setItem('mrp.current', saved.id)
      choose('')
      warn('')
      nav(page)
    } catch (e) {
      warn(message(e))
    } finally {
      working('')
    }
  }
  async function manage(p: Project, action: string) {
    if (!setup || busy || !compatible) return
    const removing = action === 'archive'
    if (removing && project?.id === p.id && (dirty || survey)) {
      warn('请先保存当前修改并处理配准试算，再移入回收站。')
      return
    }
    if (action !== 'restore' && !(await confirmAction(
      removing ? '移入回收站' : '永久删除项目',
      `${p.draft.name} #${p.id.slice(0, 8)} ${removing ? '可从回收站恢复' : '删除后无法恢复'}。历史试验会保留。`,
      removing ? '移入回收站' : '永久删除', true))) return
    working('更新项目')
    try {
      const updated = await api<Project>(
        'projects/' + p.id + '/recycle?revision=' + p.revision + '&action=' + action,
        {},
      )
      const list = setup.projects.filter((v) => v.id !== p.id),
        trash = (setup.trash ?? []).filter((v) => v.id !== p.id)
      if (removing) trash.unshift(updated)
      if (action === 'restore') list.unshift(updated)
      init({ ...setup, projects: list, trash })
      if (removing && project?.id === p.id) {
        link(undefined)
        selectCar(0)
        replaceDraft(setup.templates[0].draft)
        localStorage.removeItem('mrp.current')
        choose('')
      }
      warn('')
    } catch (e) {
      warn(message(e))
    } finally {
      working('')
    }
  }
  async function submit(action: '保存' | '另存' | '准备') {
    if (!setup || !draft || busy || !compatible) return
    working(action)
    warn('')
    try {
      let saved = project
      if (dirty || !saved || action === '另存') {
        const overwrite = saved && action !== '另存' ? `?project=${saved.id}&revision=${saved.revision}` : ''
        saved = await api<Project>(
          'projects' + overwrite,
          action === '另存' ? { ...draft, name: draft.name.slice(0, 75) + ' · 副本' } : draft,
        )
        const id = saved.id
        init({
          ...setup,
          projects: [saved, ...setup.projects.filter((p) => p.id !== id)],
        })
        link(saved)
        replaceDraft(saved.draft)
        localStorage.setItem('mrp.current', id)
      }
      if (action === '准备') {
        const prepared = await api<Prepared>(`projects/${saved.id}/prepare?revision=${saved.revision}`, {})
        choose(prepared.id)
        ready(prepared)
      }
    } catch (e) {
      warn(message(e))
    } finally {
      working('')
    }
  }
  const preflight = (
    <div className="card preflight">
      <h3>
        {current?.issue ? <TriangleAlert /> : <ShieldCheck />}
        {check
          ? mode === 'fleet'
            ? '默认车型预检通过，实际任务请做全队预检'
            : '输入预检通过'
          : current?.issue
            ? mode === 'fleet'
              ? '当前为默认车型，车队请以全队预检为准'
              : '请修正配置'
            : '校验输入中…'}
      </h3>
      {current?.issue && <div className="alert">{current.issue}</div>}
      {check && (
        <div className="blocks">
          {[
            ['包络宽度', check.envelope_width_mm.toFixed(1) + ' mm'],
            ['旋转直径', check.spin_diameter_mm.toFixed(1) + ' mm'],
            ['理想前进制动距离', check.stopping_m.toFixed(2) + ' m'],
            ['含扫描与更新延迟估算', check.estimated_stop_m?.toFixed(2) + ' m'],
            ['静态净距要求', +(t.clearance * 1000).toFixed(2) + ' mm'],
          ].map(([label, val]) => (
            <div key={label}>
              <small>{label}</small>
              <strong>{val}</strong>
            </div>
          ))}
        </div>
      )}
      {check?.safety_warnings?.map(text=><p key={text} className="safetyWarning">{text}</p>)}
      {page === 0 ? (
        <>
          <p>检查配置、车辆和起终点静态空间。路径可达性、碰撞与精停结果需由实际仿真验证。</p>
          {check && (
            <p>
              静态净距是现场属性，由场景 course.json 的 <code>clearance_m.static</code>{' '}
              决定，按包络每侧外扩，用于预检、导航代价地图、停靠换算和验收。项目内不单独调整；修改场景配置后需重启 Studio，重新准备试验后生效。
            </p>
          )}
        </>
      ) : (
        <p>净距取自场景配置，完整说明见任务设计。路径可达性、碰撞与精停结果仍需由实际仿真验证。</p>
      )}
    </div>
  )
  return (
    <>
      <div className={'shell studioShell' + (compact ? ' compact' : '')} inert={!!busy || !!result}>
        <Sidebar page={page} nav={nav} compact={compact} toggle={() => {
          localStorage.setItem('mrp.compact', compact ? '0' : '1')
          setCompact(!compact)
        }} />
        <main>
          <header className="studioTop">
            {((page !== 8 || dirty) && [0, 1, 2, 6, 8, 9].includes(page)) ? (
              <>
              <div>
                <span>项目</span>
                <ChevronsRight />
                <input
                  aria-label="项目名称"
                  maxLength={80}
                  value={draft.name}
                  onChange={(e) => edit({ name: e.target.value })}
                />
                <small>{dirty ? '未保存' : project ? '已保存 · v' + project.revision : '新草稿'}</small>
              </div>
              <div>
                <button
                  title="撤销上次编辑"
                  aria-label="撤销"
                  disabled={!past.length || !!survey}
                  onClick={() => {
                    change(past.at(-1)!)
                    setPast(past.slice(0, -1))
                    setFuture([draft, ...future])
                    choose('')
                    warn('')
                  }}
                >
                  <Undo2 />
                </button>
                <button
                  title="重做"
                  aria-label="重做"
                  disabled={!future.length || !!survey}
                  onClick={() => {
                    change(future[0])
                    setFuture(future.slice(1))
                    setPast([...past, draft])
                    choose('')
                    warn('')
                  }}
                >
                  <Redo2 />
                </button>
                <button onClick={() => submit('保存')} disabled={!dirty && !!project}>
                  <Save />
                  保存项目
                </button>
                {project && (
                  <button onClick={() => submit('另存')}>
                    <Copy />
                    另存
                  </button>
                )}
              </div>
              </>
            ) : (
              <div className="projectContext"><strong>{draft.name}</strong>
                <small>{dirty ? '未保存' : project ? '已保存 · v' + project.revision : '新草稿'}</small>
              </div>
            )}
            <SystemStatus engine={engine} station={station} nav={nav} />
          </header>
          <article className={isDesign(page) ? 'designSpace' : inTrials ? 'trialSpace' : page === 5 ? 'monitorSpace' : ''}>
            {!compatible && (
              <div className="alert">页面与后台版本不一致。请重启 Studio 后刷新，暂时仅查看已有记录。</div>
            )}
            <div className={inDesign || inTrials ? 'heading workspaceHeading' : 'heading'}>
              <div>
                <h1>{inDesign ? '设计工作台' : viewingUsd ? 'USD 查看器' : inTrials ? '试验中心' : pages[page][0]}</h1>
                {!inDesign && !viewingUsd && !inTrials && page !== 5 && <p>{tips[page]}</p>}
                {inTrials && (
                  <>
                    <button className="summaryTrigger" popoverTarget="designSummary">设计摘要 <ChevronDown /></button>
                    <div id="designSummary" popover="auto">
                      <h3>当前设计</h3>
                      {designItems.map(({ id, detail }) => (
                        <button key={id} onClick={() => nav(id)}>
                          <b>{pages[id][0]}</b><span>{detail}</span><ArrowRight />
                        </button>
                      ))}
                    </div>
                  </>
                )}
              </div>
              {(inDesign || inTrials) && (
                <WorkspaceSwitcher items={inDesign ? designItems : trialItems} page={page} nav={nav} numbered={inDesign} />
              )}
              {page === 10 && <button onClick={() => nav(4)}>联合验收 <ArrowRight /></button>}
              {page === 4 && <button onClick={() => nav(10)}>检查服务连接</button>}
              {viewingUsd && <button onClick={() => nav(8)}>返回工作首页</button>}
              {page === 6 && !viewingUsd && (
                <button
                  className="primary"
                  disabled={!sceneReady || !!survey || fleetMissing > 0}
                  title={
                    survey
                      ? '配准试算尚未计入项目，请在「地图配准」应用或放弃试算'
                      : fleetMissing
                        ? `当前车队至少需要两辆车，请先再添加 ${fleetMissing} 辆车`
                        : !sceneReady
                          ? '正在读取场景…'
                          : undefined
                  }
                  onClick={() => nav(0)}
                >
                  {fleetMissing ? `还需添加 ${fleetMissing} 辆车` : '下一步 · 任务设计'} <ArrowRight />
                </button>
              )}
              {page === 0 && (
                <button className="primary" disabled={!!survey || fleetMissing > 0} onClick={() => nav(9)}>
                  {fleetMissing ? `还需添加 ${fleetMissing} 辆车` : '下一步 · 试验与选型'} <ArrowRight />
                </button>
              )}
              {page === 9 && (
                <button
                  className="primary"
                  disabled={!chosen}
                  title={!chosen ? '请先在下方准备当前试验' : undefined}
                  onClick={() => nav(5)}
                >
                  {chosen ? '查看仿真运行' : '准备后进入仿真运行'} <ArrowRight />
                </button>
              )}
              {page === 5 && (
                <button className="primary" onClick={() => nav(3)}>
                  结果分析 <ArrowRight />
                </button>
              )}
              {page === 3 && (
                <div className="headingActions">
                  <button onClick={() => nav(4)}>联合验收</button>
                  <button onClick={() => nav(9)}>返回试验与选型</button>
                </div>
              )}
              {page === 2 && (
                <button className="primary" onClick={() => nav(8)}>
                  新建场景项目
                </button>
              )}
              {page === 1 && (
                <>
                  {vehicleReturn === 0 ? (
                    <button className="primary" onClick={() => nav(0)}>
                      <ArrowLeft />
                      返回任务设计
                    </button>
                  ) : (
                    <button disabled={!!missing} title={missing} className="primary" onClick={() => nav(6)}>
                      下一步 · 场景设计 <ArrowRight />
                    </button>
                  )}
                </>
              )}
            </div>
            {error && <div className="alert">{error}</div>}
            {page === 8 && chosen && (
              <div className="card padded resumeRun">
                <b>最近选择 · {chosen}</b>
                <button onClick={() => nav(5)}>返回仿真运行</button>
                <button onClick={() => nav(3)}>查看对应结果</button>
              </div>
            )}
            {page === 11 && <TrialQueue queue={trialQueue} run={runPrepared} history={id => { choose(id); nav(3) }} />}
            {page === 10 && <Environment station={station} paths={setup.paths} engine={engine} />}
            {page === 4 && (
              <>
                {compatible ? (
                  <Validation
                    station={station}
                    open={runPrepared}
                    history={(id) => {
                      choose(id)
                      nav(3)
                    }}
                  />
                ) : (
                  <section className="card padded">
                    <p>后端版本与页面不一致，暂时无法读取验收状态。重启 Studio 后刷新页面即可恢复。</p>
                  </section>
                )}
              </>
            )}

            {survey && page !== 6 && (
              <div className="alert">
                配准试算尚未计入项目。准备试验前，请在「场景设计 → 地图配准」应用或放弃试算。
                {page !== 6 && <button onClick={() => nav(6)}>返回配准</button>}
              </div>
            )}
            {keepScene && isDesign(page) && (
              <div hidden={page !== 6}>
                <SceneContents visible={page === 6}>
              <SceneEditor
                {...selection}
                flat={flat}
                toggleFlat={toggleFlat}
                sceneTool={sceneTool}
                projects={setup.projects}
                key={`${draft.source}:${sceneTool}`}
                {...props}
                survey={survey}
                measure={measure}
                reportScene={reportScene}
                viewingUsd={viewingUsd}
                viewUsd={viewUsd}
                check={check}
                issue={current?.issue}
              />
                </SceneContents>
              </div>
            )}
            {(page === 0 || page === 9) && (
              <section className="flowHead card">
                <div className="flowChoices">
                  {(['single', 'fleet', 'matrix'] as const)
                    .map((k) => (
                      <button
                        key={k}
                        aria-pressed={mode === k}
                        onClick={() => {
                          if (mode !== k) edit({ mode: k })
                        }}
                      >
                        <strong>
                          {k === 'single'
                            ? page === 0
                              ? '单车任务'
                              : '单车试验'
                            : k === 'fleet'
                              ? page === 0
                                ? '多车任务'
                                : '车队试验'
                              : page === 0
                                ? '选型目标'
                                : '对比选型'}
                        </strong>
                        <small>
                          {k === 'single'
                            ? '单点、逐站或巡回'
                            : k === 'fleet'
                              ? '多台车各自执行任务'
                              : page === 0
                                ? '共用起点与测试目标'
                                : '比较车型、尺寸和导航'}
                        </small>
                      </button>
                    ))}
                </div>
                {page === 9 && <button onClick={() => nav(0)}>返回任务设计</button>}
                {page === 9 && !chosen && (
                  <p className="flowHint flowHintWide">
                    尚未选中试验。修改设计或切换试验类型后需要重新准备；准备完成后会自动选中该试验，可点右上角「查看仿真运行」。
                  </p>
                )}
              </section>
            )}
            {page === 0 && (
              <div className="flowContext">
                <strong>{taskSummary}</strong>
                <span>
                  {mode === 'fleet' ? '车队独立配置' : vehicle}　·　工位库 {stops.length} 个
                </span>
                {mode !== 'fleet' && <button onClick={() => nav(1)}>修改车辆</button>}
                <button onClick={() => nav(6)}>返回场景设计 · 编辑位置与车辆</button>
              </div>
            )}
            {(page < 2 || page === 6 || page === 9) && station?.socket_ok === false && (
              <div className="alert">目录太长，无法创建通信接口。请联系管理员缩短试验目录路径。</div>
            )}
            {page === 1 && (
              <>
                <section className="card vehicleOrigin" aria-label="车辆来源">
                  <div className="vehicleTarget">
                    {mode === 'fleet' && profiles.length > 0 ? (
                      <label>
                        正在编辑
                        <select
                          value={memberIndex}
                          onChange={(e) => {
                            const i = +e.target.value
                            editBase(i < 0)
                            if (i >= 0) selectCar(i)
                          }}
                        >
                          {profiles.map((v, i) => (
                            <option key={i} value={i}>
                              车 {i + 1} ·{' '}
                              {v.vehicle_source === 'supplier'
                                ? v.robot_plan?.name || '待选模型'
                                : models[v.model === 'original' ? t.original : v.model]}
                            </option>
                          ))}
                          <option value={-1}>单车方案与新增车辆默认值</option>
                        </select>
                      </label>
                    ) : (
                      <h3>车辆来源</h3>
                    )}
                  </div>
                  <div className="flowChoices">
                    <button
                      aria-pressed={!isVendor}
                      onClick={() => isVendor && updateVehicle({ vehicle_source: 'design' })}
                    >
                      <strong>参数化建模</strong>
                      <small>按尺寸和轮组生成车辆</small>
                    </button>
                    <button
                      aria-pressed={isVendor}
                      onClick={() => !isVendor && updateVehicle({ vehicle_source: 'supplier' })}
                    >
                      <strong>厂商模型</strong>
                      <small>由 Isaac Sim 加载 URDF 或 USD</small>
                    </button>
                  </div>
                  {memberIndex >= 0 && (
                    <label>
                      复制车型与导航
                      <select
                        value=""
                        onChange={(e) => {
                          const origin =
                            e.target.value === 'base'
                              ? draft
                              : setup.projects.find((p) => p.id === e.target.value)?.draft
                          if (
                            origin &&
                            confirm('替换车 ' + (memberIndex + 1) + ' 的车型与导航参数？保留位置和路线。')
                          )
                            updateVehicle(snapshot(origin))
                        }}
                      >
                        <option disabled value="">
                          从已有方案选择…
                        </option>
                        <option value="base">当前单车方案</option>
                        {setup.projects
                          .filter((p) => p.draft.model !== 'original' || p.draft.source === draft.source)
                          .map((p) => (
                            <option key={p.id} value={p.id}>
                              {p.draft.name} · #{p.id.slice(0, 6)}
                            </option>
                          ))}
                      </select>
                    </label>
                  )}
                </section>
                {missing && missing !== '正在检查车辆参数…' && (
                  <p className="alert" role="status">
                    {missing}
                  </p>
                )}
                {memberIndex >= 0 &&
                  plan &&
                  profiles.some(
                    (p) =>
                      !p.vendor &&
                      p.vehicle_source !== 'supplier' &&
                      p.model !== 'original' &&
                      p.size.some((v, i) => v !== standardSize[i]),
                  ) && (
                    <details className="fleetPreset">
                      <summary>车队批量尺寸设置</summary>
                      <button
                        onClick={() => {
                          if (confirm('将车队中未绑定规格表的参数化车辆统一改为 840 × 510 × 612 mm？'))
                            edit({
                              fleet_plan: {
                                ...plan,
                                profiles: profiles.map((p) =>
                                  p.vendor || p.vehicle_source === 'supplier' || p.model === 'original'
                                    ? p
                                    : { ...p, size: standardSize },
                                ),
                              },
                            })
                        }}
                      >
                        全队参数化车辆恢复预设尺寸
                      </button>
                    </details>
                  )}
                {isVendor ? (
                  compatible && (
                    <RobotTrial key={vehicleKey} {...vehicleProps} page={1} nav={nav} open={runPrepared} />
                  )
                ) : (
                  <div className="workspace vehicleWorkspace" key={vehicleKey}>
                    <Assembly {...vehicleProps} member={memberIndex >= 0} />
                  </div>
                )}
              </>
            )}
            {(page === 0 || page === 9) && (
              <div className={page === 9 ? 'trialReview' : page === 0 ? 'workspace trials' : 'workspace'}>
                <div>
                  {page === 9 ? (
                    <section className="card padded reviewBrief">
                      <h3>1 · 核对{mode === 'matrix' ? '选型基准' : '任务'}</h3>
                      <strong>{taskSummary}</strong>
                      <dl>
                        <dt>项目</dt>
                        <dd>{draft.name}</dd>
                        <dt>场景</dt>
                        <dd>{t.name}</dd>
                        {!!draft.keepouts?.length && (
                          <>
                            <dt>禁行区</dt>
                            <dd>{draft.keepouts.length} 个 · 写入试验地图</dd>
                          </>
                        )}
                        {mode === 'fleet' ? (
                          <>
                            <dt>交通区</dt>
                            <dd>
                              {draft.fleet_plan?.zones.length ?? 0} 个
                              {draft.fleet_plan?.auto ? ' · 自动分析通道' : ''}
                            </dd>
                          </>
                        ) : (
                          <>
                            <dt>车辆</dt>
                            <dd>
                              {vehicle} · {draft.size.join(' × ')} mm
                            </dd>
                            <dt>导航</dt>
                            <dd>
                              {draft.planner.toUpperCase()} / {draft.controller.toUpperCase()} · {draft.speed}{' '}
                              m/s
                            </dd>
                            <dt>起点</dt>
                            <dd>{xy(draft.start)}</dd>
                            <dt>目标</dt>
                            <dd>
                              {mode === 'single' && draft.route
                                ? draft.route.ids.join(' → ') + (draft.route.return_home ? ' → 起点' : '')
                                : stops.length && !singleGoal
                                  ? stops.map((s) => s.id).join('、')
                                  : xy(draft.goal)}
                            </dd>
                          </>
                        )}
                      </dl>
                      {mode === 'matrix' && (
                        <p>
                          各方案使用相同起点，{stops.length ? '逐个测试全部工位' : '驶向地图目标'}
                          。不沿用巡回顺序或车队调度。
                        </p>
                      )}
                      {dirty && (
                        <p>
                          {mode === 'single'
                            ? '准备时将保存当前项目。'
                            : '设计尚未保存。要下次继续编辑，请先点击顶部「保存项目」。'}
                        </p>
                      )}
                      <div className="actions">
                        <button onClick={() => nav(0)}>
                          {mode === 'fleet' ? '编辑车辆与路线' : '修改任务'}
                        </button>
                        <button onClick={() => nav(6)}>修改场景与工位</button>
                      </div>
                      {supplier && compatible && !survey && mode === 'single' && (
                        <details className="flowExtra">
                          <summary>可选 · 厂商模型物理检查</summary>
                          <RobotTrial {...props} page={9} nav={nav} open={runPrepared} />
                        </details>
                      )}
                    </section>
                  ) : (
                    <RoutePreview {...selection} {...props} docks={check?.stations} />
                  )}
                  {page === 0 && mode !== 'fleet' && preflight}
                </div>
                <div className="trialControls">
                  {page === 9 && (!compatible || survey) && (
                    <section className="card padded trialBlocked">
                      <h3>{survey ? '配准试算待处理' : '版本不一致'}</h3>
                      <p>
                        {survey
                          ? '配准试算尚未计入项目。应用或放弃试算后才能准备试验。'
                          : 'Studio 前后端版本不一致，准备试验已停用。请重启 Studio 后刷新页面。'}
                      </p>
                      <button onClick={() => (survey ? nav(6) : window.location.reload())}>
                        {survey ? '前往地图配准' : '刷新页面'}
                        <ArrowRight />
                      </button>
                    </section>
                  )}
                  {page === 9 && mode === 'single' && compatible && !survey && preflight}
                  {mode === 'single' && (
                    <section className="card padded">
                      {page === 0 && (
                        <RouteEditor
                          arrange={arrange}
                          stops={draft.stops ?? []}
                          route={draft.route}
                          singleGoal={!!singleGoal}
                          selectGoal={() => edit({ single_goal: true, route: null })}
                          change={(route) => edit({ route, single_goal: false })}
                        />
                      )}
                      {page === 0 && !singleGoal && !draft.route && !!draft.stops?.length && (
                        <label>
                          每站独立重复次数
                          <select
                            value={draft.station_repeats ?? 1}
                            onChange={(e) => edit({ station_repeats: +e.target.value })}
                          >
                            {Array.from({ length: 10 }, (_, i) => (
                              <option key={i} value={i + 1}>
                                {i + 1} 次
                              </option>
                            ))}
                          </select>
                        </label>
                      )}
                      {page !== 0 && (
                        <>
                          <h3>2 · 准备单车试验</h3>
                          <p>
                            {check
                              ? '确认后准备试验，再前往仿真运行挂载场景并确认启动。'
                              : current?.issue
                                ? '请先修正输入预检中的问题。'
                                : '正在核对车辆和目标位置…'}
                          </p>
                          <button
                            className="primary"
                            disabled={!compatible || !!survey || !check || station?.socket_ok === false}
                            onClick={() => submit('准备')}
                          >
                            <Layers3 />
                            {draft.route
                              ? '准备单车巡回'
                              : !singleGoal && draft.stops?.length
                                ? `准备 ${draft.stops.length} 个工位 · ${draft.stops.length * (draft.station_repeats ?? 1)} 趟`
                                : '准备单车试验'}{' '}
                            <ArrowRight />
                          </button>
                        </>
                      )}
                    </section>
                  )}
                  {page === 0 && mode === 'matrix' && (
                    <section className="card padded">
                      <h3>设置共同测试条件</h3>
                      <p>
                        {stops.length
                          ? '使用场景中的共同起点，每个方案都会测试全部工位。'
                          : '所有方案共用场景中的起点和临时终点。'}
                      </p>
                      <p>下一步选择要比较的车型、尺寸和导航策略。切回单车或多车可继续编辑原任务。</p>
                    </section>
                  )}
                  {page === 9 && compatible && !survey && mode === 'matrix' && (
                    <Matrix runPrepared={runPrepared} key={draft.source} {...props} />
                  )}
                  {compatible && !survey && mode === 'fleet' && (
                    <Fleet
                      {...selection}
                      arrange={arrange}
                      runPrepared={runPrepared}
                      review={page === 9}
                      {...props}
                      editVehicle={editVehicleFromTask}
                      prepareFleet={prepareFleet}
                    />
                  )}
                </div>
              </div>
            )}
            {page === 9 && (
              <section className="card padded standardTrial">
                <div>
                  <h3>
                    <ShieldCheck />
                    独立标准验收
                  </h3>
                  <p>
                    使用内置 FAB 示例，不读取也不修改当前项目，用于核对平台自身的导航、净距与精停指标。
                  </p>
                </div>
                <button onClick={() => nav(4)}>
                  前往联合验收 <ArrowRight />
                </button>
              </section>
            )}
            {page === 7 && <Guide nav={nav} />}
            {(page === 2 || page === 8) && (
              <Projects
                key={page}
                home={page === 8}
                apply={(profile) => {
                  edit(profile)
                  nav(1)
                  editBase(true)
                }}
                setup={setup}
                draft={draft}
                current={project}
                dirty={dirty}
                open={open}
                create={create}
                manage={manage}
                navigate={(target, selected) => {
                  if (selected && selected !== mode) edit({ mode: selected })
                  if (target === 3) choose('')
                  nav(target)
                }}
                view={() => {
                  nav(6)
                  viewUsd(true)
                }}
              />
            )}
            {page === 3 && (
              <History
                initial={chosen}
                onRemoved={(name) => {
                  void trialQueue.sync()
                  choose((current) => current === name ? '' : current)
                  if (sessionStorage.getItem('mrp.activeRun') === name) sessionStorage.removeItem('mrp.activeRun')
                }}
                run={runPrepared}
                prepare={() => nav(9)}
                repeat={async (id, subset, limit, policy) => {
                  if (busy) return
                  working('新建试验')
                  warn('')
                  try {
                    ready(
                      await api<Prepared>(
                        limit
                          ? `finalists/${encodeURIComponent(id)}?limit=${limit}&policy=${policy ?? 'speed'}`
                          : `repeat/${encodeURIComponent(id)}?subset=${subset}`,
                        {},
                      ),
                    )
                  } catch (e) {
                    warn(message(e))
                  } finally {
                    working('')
                  }
                }}
              />
            )}
            {page === 5 && (
              <Simulation
                trialQueue={trialQueue}
                manageQueue={() => nav(11)}
                initial={chosen}
                prepare={() => nav(9)}
                environment={() => nav(10)}
                reportEngine={reportEngine}
                station={station}
                remember={choose}
                history={(name) => {
                  choose(name)
                  nav(3)
                }}
              />
            )}
          </article>
        </main>
      </div>
      {busy && (
        <div className="overlay">
          <div className="card padded">正在{busy}…</div>
        </div>
      )}
      {result && (
        <div className="overlay">
          <section className="card padded" role="dialog" aria-label="准备完成">
            <div className="bar">
              <h3>
                <CheckCircle2 />
                试验已准备并通过输入校验
              </h3>
              <button aria-label="关闭" onClick={() => ready(undefined)}>
                <X />
              </button>
            </div>

            {!!result.skipped && (
              <div className="alert">
                {result.skipped} 趟未通过通行预检，批次将跳过这些试验。请查看运行记录。
              </div>
            )}
            <p>
              本次试验 {result.id} 已准备，尚未启动。进入「仿真运行」，确认仿真引擎与导航服务
              已连接，选择「打开场景并挂载」，就绪后再启动仿真。
            </p>
            <details>
              <summary>核对场景与试验路径</summary>
              <PathText value={result.usd} />
              <PathText value={result.path} />
              <p>请保留原场景和试验目录。修改设计后需重新准备试验。</p>
            </details>
            <button
              className="primary"
              onClick={() => {
                choose(result.id)
                ready(undefined)
                nav(5)
              }}
            >
              <Monitor />
              仿真运行
            </button>
            <button
              onClick={() => {
                choose(result.id)
                ready(undefined)
                nav(3)
              }}
            >
              <Clipboard />
              查看运行记录
            </button>
          </section>
        </div>
      )}
    </>
  )
}
createRoot(document.getElementById('root')!).render(<App />)
