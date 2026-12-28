import { useEffect, useState } from 'react'
import { api, download, labels, message, models, type Station } from './api'
import { ListChecks, ClipboardCheck, Download, RefreshCw } from 'lucide-react'
import './acceptance.css'

const scenarios = [
  ['chassis', '四底盘导航', '4 趟 · 同一起点和目标'],
  ['physical', '自建 PhysX 机构', '4 趟 · 实测关节与车体反馈'],
  ['docking', '重复切入与退出', '12 趟 · 每种底盘 3 次，申请切入 200 mm'],
  ['patrol', '双舵轮巡回', '6 段 · A → B → 起点，连续 2 圈'],
  ['async', '双车独立巡回', '差速车 4 段，麦克纳姆车 2 段'],
  ['shared', '共享工位', '双车访问 A，检查预约和释放'],
  ['traffic', '通道会车', '对向任务与两个退让位，需人工确认是否触发退让'],
]
type Round = { id: string; created: string }
type Manual = { title: string; step: string; status: string; evidence: string; modified?: string }
type Trial = { name: string; status: string; packages: string[]; count?: number; reason?: string }
type Review = Round & {
  passed: boolean
  audited: string | null
  control: { scene?: string; passed: boolean; checks: { action: string; model: string; passed: boolean; reason?: string }[] }
  manual: Manual[]
  runs: Record<string, Trial>
  history: { scenario: string; name: string }[]
}
const states: Record<string, string> = {
  ...labels,
  unchecked: '待复核',
  passed: '复核通过',
  pending: '等待结果',
  recorded: '待复核',
}
const names = Object.fromEntries(scenarios.map(([k, v]) => [k, v]))
const time = (v: string) => new Date(v).toLocaleString()
export default function Validation({
  open,
  history,
  station,
}: {
  open: (id: string) => void
  history: (id: string) => void
  station?: Station
}) {
  const [list, all] = useState<Round[]>([]),
    [data, show] = useState<Review>(),
    [busy, work] = useState('读取轮次'),
    [error, warn] = useState('')
  const [historyLimit, setHistoryLimit] = useState(50)
  const [edit, change] = useState<{ index: number; status: string; evidence: string }>()
  useEffect(() => {
    if (!edit || !data) return
    sessionStorage.setItem('mrp.note.' + data.id, JSON.stringify(edit))
  }, [edit, data])
  async function request(label: string, fn: () => Promise<void>) {
    work(label)
    show((old) => (old ? { ...old, audited: null, passed: false } : old))
    warn('')
    try {
      await fn()
    } catch (e) {
      warn(message(e))
    } finally {
      work('')
    }
  }
  async function load(id?: string, audit = false) {
    const rounds = await api<Round[]>('acceptance')
    all(rounds)
    const key = id || rounds.find((v) => v.id === sessionStorage.getItem('mrp.review'))?.id || rounds[0]?.id
    if (key) {
      const v = await api<Review>('acceptance/' + key + '?audit=' + audit)
      show(v)
      setHistoryLimit(50)
      const saved = sessionStorage.getItem('mrp.note.' + key)
      if (saved) {
        try {
          const pending = JSON.parse(saved)
          if (
            Number.isInteger(pending.index) &&
            v.manual[pending.index] &&
            typeof pending.evidence === 'string'
          )
            change(pending)
        } catch {
          sessionStorage.removeItem('mrp.note.' + key)
        }
      }
      sessionStorage.setItem('mrp.review', key)
    }
  }
  useEffect(() => {
    void request('读取轮次', () => load())
  }, [])
  function create() {
    void request('创建轮次并检查运动学', async () => load((await api<Round>('acceptance', {})).id))
  }
  function prepare(k: string) {
    if (!data) return
    void request('逐项生成并校验输入，请留在本页', async () => {
      try {
        await api('acceptance/' + data.id + '/prepare/' + k, {})
      } finally {
        await load(data.id)
      }
    })
  }
  function save() {
    if (!edit || !data) return
    void request('保存人工记录', async () => {
      await api('acceptance/' + data.id + '/note', edit)
      sessionStorage.removeItem('mrp.note.' + data.id)
      change(undefined)
      await load(data.id)
    })
  }
  const locked = !!busy || !!edit
  const rows = Object.values(data?.runs ?? {})
  const missing = station?.online
    ? [...new Set(rows.flatMap((r) => r.packages).filter((p) => !station.packages.includes(p)))]
    : []
  const checks = data?.control.checks ?? []
  const failed = checks.filter((c) => !c.passed)
  const manual = data?.manual ?? []
  const count = rows.filter((v) => v.status === 'passed').length
  return (
    <section className="card padded acceptance">
      <div className="bar">
        <h3>
          <ClipboardCheck />
          联合仿真验收
        </h3>
        <div className="auditActions">
          {list.length > 0 && (
            <select
              aria-label="验收轮次"
              disabled={locked}
              value={data?.id ?? ''}
              onChange={(e) => request('读取轮次', () => load(e.target.value))}
            >
              {list.map((r) => (
                <option value={r.id} key={r.id}>
                  {time(r.created)} · {r.id.slice(0, 6)}
                </option>
              ))}
            </select>
          )}
          <button className={data ? '' : 'primary'} disabled={locked} onClick={create}>
            {data ? '新建轮次' : '开始新一轮验收'}
          </button>
        </div>
      </div>
      <p>{data && data.control.scene !== 'fab_map_true' ? '历史轮次使用 FAB 合成场景。' : '现场验收使用 fab_map_true 和配套 USD。切入试验采用自由停车点，机台对接需另验。'}创建轮次只检查运动学。准备后仍需在仿真运行页逐项启动。</p>
      {busy && <p role="status">{busy}…</p>}
      {error && (
        <p role="alert" className="alert">
          {error}
        </p>
      )}
      {data && (
        <>
          <div className="auditStats">
            {[
              ['运动学检查', checks.length - failed.length, checks.length],
              ['标准试验已准备', rows.length, scenarios.length],
              ['原始证据复核通过', count, scenarios.length],
              ['人工核对通过', manual.filter((v) => v.status === 'passed').length, manual.length],
            ].map(([label, n, total]) => (
              <div key={label}>
                <span>{label}</span>
                <strong>
                  {n} <small>/ {total}</small>
                </strong>
                <progress max={+total} value={+n} />
              </div>
            ))}
          </div>
          <details className="motionResults">
            <summary>查看四底盘运动学明细</summary>
            {Object.entries(models)
              .filter(([k]) => checks.some((c) => c.model === k))
              .map(([k, label]) => (
                <p key={k}>
                  <b>{label}</b>　
                  {checks
                    .filter((c) => c.model === k)
                    .map(
                      (c) =>
                        ((
                          ({
                            forward: '前进',
                            reverse: '倒车',
                            turn: '转弯',
                            spin: '原地旋转',
                            lateral: '横移',
                            diagonal: '斜行',
                            dock: '精停',
                          }) as Record<string, string>
                        )[c.action] || c.action) + (c.passed ? ' ✓' : ' ×'),
                    )
                    .join('　')}
                </p>
              ))}
            <small>这里只验证运动学计算，物理反馈须在标准试验中单独核对。</small>
          </details>
          {failed.map((c) => (
            <p className="alert" key={c.model + c.action}>
              {models[c.model]} · {c.action} · {c.reason}
            </p>
          ))}
          {missing.length > 0 && <p className="alert">本轮缺少导航组件 · {missing.join('、')}</p>}
          <div className="bar">
            <h3>
              <ListChecks />
              标准试验
            </h3>
            <div className="auditActions">
              {rows.length < scenarios.length && (
                <button className="primary" disabled={locked} onClick={() => prepare('all')}>
                  准备缺少的 {scenarios.length - rows.length} 项
                </button>
              )}
              <button
                disabled={locked}
                onClick={() => request('读取运行记录并复核原始证据', () => load(data.id, true))}
              >
                <RefreshCw />
                刷新并复核证据
              </button>
            </div>
          </div>
          <p>复核会重新读取原始轨迹和验收文件。每项只统计最新试验。复测会保留旧记录。</p>
          {scenarios.map(([k, title, desc], i) => {
            const r = data.runs[k]
            return (
              <div className="auditRow" key={k}>
                <span className="auditNo">0{i + 1}</span>
                <div>
                  <b>{title}</b>
                  <small>{desc}</small>
                </div>
                <div>
                  <b data-state={r?.status}>{r ? states[r.status] || r.status : '未准备'}</b>
                  <small>
                    {r?.name}
                    {r?.count ? ' · ' + r.count + ' 趟 / 段' : ''}
                  </small>
                </div>
                <div className="auditActions">
                  {r && (
                    <button disabled={locked} onClick={() => history(r.name)}>
                      看记录
                    </button>
                  )}
                  {r && ['prepared', 'pending', 'running', 'incomplete'].includes(r.status) ? (
                    <button disabled={locked} onClick={() => open(r.name)}>
                      {r.status === 'prepared' ? '前往运行' : '运行状态'}
                    </button>
                  ) : (
                    <button disabled={locked} onClick={() => prepare(k)}>
                      {r ? '准备复测' : '准备'}
                    </button>
                  )}
                </div>
                {r?.reason && <p className="auditIssue">{r.reason}</p>}
              </div>
            )
          })}
          {data.history.length > 0 && (
            <details>
              <summary>旧试验 · {data.history.length}</summary>
              {data.history.slice(0, historyLimit).map((t) => (
                <button disabled={locked} key={t.name} onClick={() => history(t.name)}>
                  {names[t.scenario]} · {t.name}
                </button>
              ))}
              {data.history.length > historyLimit && (
                <button onClick={() => setHistoryLimit(historyLimit + 50)}>加载更多旧试验</button>
              )}
            </details>
          )}
          {edit && (
            <p className="flowNote">第 {edit.index + 1} 项尚未保存。请展开人工验收清单继续填写或取消。</p>
          )}
          <details className="manualChecks">
            <summary>人工验收清单 · {manual.filter((v) => v.status === 'pending').length} 项待核对</summary>
            <p>逐项记录试验编号、观察结果与异常时刻。未实际验证的项目请保留待核对。</p>
            {manual.map((m, index) => (
              <div key={index} className="auditManual">
                <div>
                  <b>
                    {index + 1} · {m.title}
                  </b>
                  <small>{m.step}</small>
                  {m.evidence && <p>{m.evidence}</p>}
                </div>
                {edit?.index === index ? (
                  <div className="auditEdit">
                    <select
                      aria-label="人工结论"
                      value={edit.status}
                      onChange={(e) => change({ ...edit, status: e.target.value })}
                    >
                      <option value="pending">待核对</option>
                      <option value="passed">通过</option>
                      <option value="failed">未通过</option>
                    </select>
                    <textarea
                      aria-label="验收依据"
                      placeholder="试验编号、观察结果与异常时刻"
                      maxLength={600}
                      value={edit.evidence}
                      onChange={(e) => change({ ...edit, evidence: e.target.value })}
                    />
                    <div className="auditActions">
                      <button
                        disabled={!!busy}
                        onClick={() => {
                          sessionStorage.removeItem('mrp.note.' + data.id)
                          change(undefined)
                        }}
                      >
                        取消
                      </button>
                      <button
                        className="primary"
                        disabled={!!busy || (edit.status !== 'pending' && !edit.evidence.trim())}
                        onClick={save}
                      >
                        保存记录
                      </button>
                    </div>
                  </div>
                ) : (
                  <button
                    disabled={locked}
                    data-state={m.status}
                    onClick={() => change({ index, status: m.status, evidence: m.evidence })}
                  >
                    {m.status === 'pending' ? '填写记录' : m.status === 'failed' ? '未通过' : '已通过'}
                  </button>
                )}
              </div>
            ))}
          </details>
          <div className="auditFooter">
            <div>
              <b>
                {data.passed
                  ? '本轮验收通过'
                  : data.audited
                    ? '本轮尚未全部通过'
                    : '待复核 · 输入准备不代表验收通过'}
              </b>
              <small>
                {data.audited ? '复核时间 · ' + time(data.audited) : '完成后请点击「刷新并复核证据」再导出。'}
              </small>
            </div>
            <button
              disabled={locked || !data.audited}
              onClick={() =>
                download(
                  new Blob([JSON.stringify({ ...data, scenarios: names }, null, 2)], {
                    type: 'application/json',
                  }),
                  'MRP-验收-' + data.id.slice(0, 8) + '.json',
                )
              }
            >
              <Download />
              导出验收记录
            </button>
          </div>
        </>
      )}
    </section>
  )
}
