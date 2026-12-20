import { download, labels, type RecordData } from './api'
import type { Frame } from './Replay'
const esc = (v: unknown) =>
  String(v ?? '')
    .replaceAll('&', '&amp;')
    .replaceAll('<', '&lt;')
    .replaceAll('>', '&gt;')
    .replaceAll('"', '&quot;')
function table(header: string[], rows: unknown[][]) {
  return (
    '<table><thead><tr>' +
    header.map((h) => '<th>' + esc(h) + '</th>').join('') +
    '</tr></thead><tbody>' +
    rows.map((row) => '<tr>' + row.map((v) => '<td>' + esc(v) + '</td>').join('') + '</tr>').join('') +
    '</tbody></table>'
  )
}
export function report(data: RecordData, base: RecordData | undefined, frames: Frame[], member: string) {
  const stats = new Map<string, typeof data.rows>(),
    reasons = new Map<string, number>()
  for (const row of data.rows) {
    const key = [row.variant, row.model, row.planner, row.controller].filter(Boolean).join(' / ') || '未标注'
    if (!stats.has(key)) stats.set(key, [])
    stats.get(key)!.push(row)
    if (row.reason) reasons.set(String(row.reason), (reasons.get(String(row.reason)) ?? 0) + 1)
  }
  const p95 = (rows: typeof data.rows, k: string) => {
    const v = rows
      .map((r) => r[k])
      .filter((n): n is number => typeof n === 'number')
      .map(Math.abs)
      .sort((a, b) => a - b)
    return v.length ? v[Math.ceil(v.length * 0.95) - 1].toFixed(3) : '—'
  }
  const groups = Array.from(stats, ([key, rows]) => {
    const counts = ['passed', 'failed', 'rejected'].map((s) => rows.filter((r) => r.status === s).length)
    const [p, f] = counts
    return [
      key,
      rows.length,
      ...counts,
      p + f ? ((100 * p) / (p + f)).toFixed(1) + '%' : '—',
      p95(rows, 'position_error_mm'),
      p95(rows, 'shortest_yaw_error_deg'),
      p95(rows, 'sim_s'),
    ]
  })
  let trace = ''
  if (frames.length) {
    const x = frames.map((f) => f.x),
      y = frames.map((f) => -f.y),
      left = Math.min(...x),
      top = Math.min(...y),
      scale = Math.min(800 / Math.max(0.1, Math.max(...x) - left), 300 / Math.max(0.1, Math.max(...y) - top))
    const pt = (f: Frame) => [(f.x - left) * scale + 30, (-f.y - top) * scale + 30]
    const hits = frames.filter((f) => f.hit)
    trace =
      '<h2>世界坐标轨迹 ' +
      esc(member) +
      '</h2><p>保留 ' +
      frames.length +
      ' 帧，红点表示碰撞计数增加时的车体位置。轮速时间序列使用采样帧。</p><svg viewBox="0 0 860 360"><polyline fill="none" stroke="#0058b0" stroke-width="3" points="' +
      frames.map((f) => pt(f).join(',')).join(' ') +
      '"/>' +
      hits.map((f) => '<circle r="5" fill="#d70015" cx="' + pt(f)[0] + '" cy="' + pt(f)[1] + '"/>').join('') +
      '</svg>'
    if (hits.length)
      trace += table(
        ['时刻 s', '世界 X', '世界 Y', '故障'],
        hits.map((f) => [f.time.toFixed(3), f.x.toFixed(3), f.y.toFixed(3), f.fault]),
      )
    const peak = Math.max(0.01, ...frames.map((f) => Math.max(0, ...f.wheels.map(Math.abs))))
    trace +=
      '<p>轮速幅值最大值 ' +
      peak.toFixed(2) +
      ' rad/s，各轮按颜色区分，横轴为采样顺序。</p><svg viewBox="0 0 860 160"><path d="M0 80H860" stroke="#999"/>' +
      frames[0].wheels
        .map(
          (_, j) =>
            '<polyline fill="none" stroke="hsl(' +
            j * 101 +
            ' 70% 38%)" points="' +
            frames
              .map((f, i) => [(i * 850) / frames.length, 80 - (75 * (f.wheels[j] ?? 0)) / peak].join(','))
              .join(' ') +
            '"/>',
        )
        .join('') +
      '</svg>'
  }
  const html =
    '<!doctype html><html lang="zh"><meta charset="utf-8"><title>MRP · ' +
    esc(data.id) +
    '</title><style>body{max-width:1120px;margin:4% auto;font:14px/1.6 system-ui;color:#0a2540}h1,h2{color:#0058b0}table,svg{width:100%;border-collapse:collapse;margin:14px 0}svg{background:#f5f5f7;break-inside:avoid}th,td{text-align:left;padding:6px;border-bottom:1px solid #d2d2d7;overflow-wrap:anywhere}th{background:#eff5ff}tr{break-inside:avoid}h2{break-after:avoid}@page{size:A4 landscape}</style><body><h1>MRP Studio · 试验分析报告</h1><p>' +
    esc(data.id) +
    ' · ' +
    esc(labels[data.kind] || data.kind) +
    ' · ' +
    esc(labels[data.status] || data.status) +
    ' · ' +
    new Date().toLocaleString() +
    '</p><p>共 ' +
    data.total +
    ' 条，分组与明细覆盖 ' +
    data.rows.length +
    ' 条。通过率只计通过与失败，预筛不作为验收。P95 按有数值的样本绝对值计算。</p>' +
    (data.diagnosis?.issues.length
      ? '<h2>异常诊断 · 分组首条证据</h2>' +
        table(
          ['车辆或记录', '目标', '分类', '数量', '仿真时间 s', '证据', '建议检查'],
          data.diagnosis.issues.map((v) => [
            v.member,
            v.target,
            v.title,
            v.count,
            v.time ?? '—',
            [...v.marks, ...v.evidence].join(' · '),
            v.page + ' · ' + v.action,
          ]),
        )
      : '') +
    (data.diagnosis?.observations.length
      ? '<h2>净距与运行质量</h2>' +
        table(
          ['车辆', '指标', '测量值或下界', '仿真时间 s', '位置与对象'],
          data.diagnosis.observations.map((v) => [
            v.member,
            v.title,
            v.value,
            v.time ?? '—',
            v.marks.join(' · '),
          ]),
        )
      : '') +
    (data.supply?.length
      ? table(
          ['仿真时间 s', '事件', '来源'],
          data.supply.map((e) => [
            e.stamp_ns / 1e9,
            e.label,
            e.source === 'operator' ? '人工确认' : '到站测量',
          ]),
        )
      : '') +
    (data.ranking?.length
      ? '<h2>选型建议</h2><p>同载荷全趟通过的方案 · ' +
        esc(data.policy || '效率优先') +
        '，综合分仅在组内可比。</p>' +
        table(
          [
            '方案',
            '车型',
            '尺寸 mm',
            '载荷',
            '导航',
            '趟数',
            '耗时 s',
            '位置 mm',
            '航向 °',
            '净距下界 mm',
            '综合分',
          ],
          data.ranking.map((r) => [
            r.variant,
            r.model,
            r.size.join(' × '),
            r.load,
            r.nav,
            r.count,
            r.seconds,
            r.error,
            r.yaw,
            r.clearance ?? '—',
            r.score?.toFixed(2) ?? '—',
          ]),
        )
      : '') +
    table(
      ['状态', '完整记录数'],
      Object.entries(data.counts).map(([k, n]) => [labels[k] || k, n]),
    ) +
    table(
      ['指标', data.id, ...(base ? [base.id] : [])],
      Array.from(new Set([...Object.keys(data.metrics), ...Object.keys(base?.metrics ?? {})]), (k) => [
        k,
        data.metrics[k] ?? '—',
        ...(base ? [base.metrics[k] ?? '—'] : []),
      ]),
    ) +
    '<h2>方案对比</h2>' +
    table(
      ['方案 / 底盘 / 导航', '总数', '通过', '失败', '拒绝', '通过率', 'P95 mm', 'P95 °', 'P95 s'],
      groups,
    ) +
    (reasons.size
      ? '<h2>异常与拒绝原因</h2>' +
        table(
          ['原始说明', '次数'],
          [...reasons].sort((a, b) => b[1] - a[1]),
        )
      : '') +
    trace +
    '<h2>试验明细</h2>' +
    table(
      ['记录', '方案', '目标', '状态', '位置 mm', '航向 °', '仿真 s', '原因'],
      data.rows.map((r) => [
        r.run,
        r.variant,
        r.target,
        labels[r.status] || r.status,
        r.position_error_mm,
        r.shortest_yaw_error_deg,
        r.sim_s,
        r.reason,
      ]),
    ) +
    '</body></html>'
  download(new Blob([html], { type: 'text/html;charset=utf-8' }), 'MRP-' + data.id + '.html')
}
