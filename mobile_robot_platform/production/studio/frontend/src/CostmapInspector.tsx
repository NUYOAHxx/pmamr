import { useEffect, useMemo, useRef, useState } from 'react'
import { api } from './api'

type Grid = {
  status: 'live' | 'stale'
  age: number
  robot: string
  frame: string
  width: number
  height: number
  step: number
  cells: string
  resolution: number
  origin: [number, number, number]
}
type ScanPair = {
  status: 'live' | 'stale'
  age: number
  stamp_ns: number
  footprint: number[][]
  scans: Record<string, (number | null)[]>
  geometry: Record<string, { origin: number[]; yaw_deg: number }>
}
function Rays({ pair }: { pair: ScanPair }) {
  const [range, setRange] = useState(3)
  const scale = 145 / range
  return (
    <>
      <p>
        {pair.status === 'live' ? '桥接发布快照' : '历史快照 · 非实时'} · 仿真{' '}
        {(pair.stamp_ns / 1e9).toFixed(2)} s
      </p>
      <label>
        显示半径
        <select value={range} onChange={(e) => setRange(+e.target.value)}>
          {[1, 3, 6, 12].map((n) => (
            <option key={n} value={n}>
              {n} m
            </option>
          ))}
        </select>
      </label>
      <svg
        viewBox="-155 -155 310 310"
        style={{ width: '100%', maxHeight: 320, background: '#f5f7fa' }}
        role="img"
        aria-label="双扫描器发布回波，车头向上"
      >
        {[0.25, 0.5, 0.75, 1].map((r) => (
          <circle key={r} r={145 * r} fill="none" stroke="#d6dde4" />
        ))}
        <polygon
          points={pair.footprint.map(([x, y]) => `${-y * scale},${-x * scale}`).join(' ')}
          fill="#47556a"
        />
        {Object.entries(pair.scans).map(([topic, values]) => {
          const {
            origin: [x, y],
            yaw_deg,
          } = pair.geometry[topic]
          const color = topic === 'scan_low_front' ? '#0068bb' : '#bf5414'
          return (
            <g key={topic} transform={`translate(${-y * scale} ${-x * scale})`}>
              <circle r={3} fill={color} />
              {values.map((v, i) => {
                const angle = ((i - 180 + yaw_deg) * Math.PI) / 180
                const u = -Math.sin(angle),
                  w = -Math.cos(angle)
                if (v === -1) return null
                const projection = -y * u - x * w
                const edge =
                  -projection + Math.sqrt(Math.max(0, projection ** 2 + range ** 2 - x * x - y * y))
                if (v === null || v > edge)
                  return i % 6 === 0 ? (
                    <line
                      key={i}
                      x2={u * edge * scale}
                      y2={w * edge * scale}
                      stroke={color}
                      opacity={0.14}
                      strokeWidth={0.5}
                    />
                  ) : null
                return <circle key={i} cx={u * v * scale} cy={w * v * scale} r={1.5} fill={color} />
              })}
            </g>
          )
        })}
      </svg>
      {Object.entries(pair.scans).map(([key, arr]) => {
        const hits = arr.filter((n): n is number => n !== null && n >= 0)
        const blind = arr.filter((n) => n === -1).length
        return (
          <p key={key}>
            {key === 'scan_low_front' ? '蓝 · 前左' : '橙 · 后右'} · 命中 {hits.length} · 无回波{' '}
            {arr.length - blind - hits.length} · 盲区 {blind} · 最近回波{' '}
            {hits.length ? Math.min(...hits).toFixed(3) + ' m' : '—'}
          </p>
        )
      })}
      <small>
        车头向上。点为回波，淡线为未命中或超出显示半径的抽样方向。距离从扫描器光心起算，不是车身净距。每秒最多更新一次。
      </small>
    </>
  )
}

type Result = ScanPair | Grid | { status: 'waiting' | 'unsupported' | 'error' }

function Preview({ url }: { url: string }) {
  const [result, setResult] = useState<Result>({ status: 'waiting' })
  const [hover, setHover] = useState('')
  const canvas = useRef<HTMLCanvasElement>(null)
  useEffect(() => {
    let stopped = false
    let controller: AbortController
    let timer: number
    async function poll() {
      controller = new AbortController()
      const timeout = window.setTimeout(() => controller.abort(), 5000)
      try {
        const data = await api<Result>(url, undefined, controller.signal)
        if (!stopped) setResult(data)
      } catch {
        if (!stopped) setResult({ status: 'error' })
      } finally {
        clearTimeout(timeout)
      }
      if (!stopped) timer = window.setTimeout(poll, 1200)
    }
    void poll()
    return () => {
      stopped = true
      controller.abort()
      clearTimeout(timer)
    }
  }, [url])
  const grid = 'cells' in result ? result : null
  const data = useMemo(() => (grid ? atob(grid.cells) : ''), [grid])
  const w = grid ? Math.ceil(grid.width / grid.step) : 0
  const h = grid ? Math.ceil(grid.height / grid.step) : 0
  useEffect(() => {
    const ctx = canvas.current?.getContext('2d')
    if (!grid || !ctx) return
    const pixels = ctx.createImageData(w, h)
    for (let i = 0; i < data.length; i++) {
      const cost = data.charCodeAt(i)
      const offset = ((h - 1 - Math.floor(i / w)) * w + (i % w)) * 4
      const t = cost / 100
      pixels.data[offset] = cost === 255 ? 150 : 245 - 235 * t
      pixels.data[offset + 1] = cost === 255 ? 150 : 250 - 217 * t
      pixels.data[offset + 2] = cost === 255 ? 150 : 255 - 175 * t
      pixels.data[offset + 3] = 255
    }
    ctx.putImageData(pixels, 0, 0)
    setHover('')
  }, [grid, data, w, h])
  if ('scans' in result) return <Rays pair={result} />
  if (url.includes('/scans?') && result.status === 'unsupported') return <p>此试验未启用双扫描器闭环。</p>
  if (!grid)
    return (
      <p role="status">
        {result.status === 'error'
          ? '代价地图读取失败'
          : result.status === 'unsupported'
            ? '此试验不支持 Nav2 代价地图'
            : '等待 Nav2 完整栅格，未发布或旧版桥接不支持预览。'}
      </p>
    )
  return (
    <>
      <p>
        {grid.status === 'stale' ? '已过期 · 最后快照' : '实时'} · {grid.age.toFixed(1)} s 前 · {grid.robot} /{' '}
        {grid.frame}
      </p>
      <canvas
        ref={canvas}
        width={w}
        height={h}
        aria-label={`${grid.robot} ${grid.frame} 代价地图`}
        style={{
          width: '100%',
          maxHeight: 320,
          aspectRatio: `${w}/${h}`,
          height: 'auto',
          maxWidth: `${(320 * w) / h}px`,
          imageRendering: 'pixelated',
          display: 'block',
          margin: 'auto',
          cursor: 'crosshair',
        }}
        onPointerLeave={() => setHover('')}
        onPointerMove={(e) => {
          const box = e.currentTarget.getBoundingClientRect()
          const x = Math.floor(((e.clientX - box.left) * w) / box.width)
          const y = h - 1 - Math.floor(((e.clientY - box.top) * h) / box.height)
          if (x < 0 || x >= w || y < 0 || y >= h) return
          const cost = data.charCodeAt(y * w + x)
          setHover(`栅格 (${x * grid.step}, ${y * grid.step}) · ${cost === 255 ? '未知' : `代价 ${cost}`}`)
        }}
      />
      <small>{hover || '浅色 0 自由 → 深蓝 100 障碍 · 灰色 未知'}</small>
      <p>
        {grid.width} × {grid.height} · {Number(grid.resolution.toPrecision(4))} m/格{' '}
        {grid.step > 1 && `· ${grid.step} × ${grid.step} 取最大值`}
      </p>
      <small>
        原点 ({grid.origin[0].toFixed(2)}, {grid.origin[1].toFixed(2)}) m · 朝向 {grid.origin[2].toFixed(2)}{' '}
        rad
      </small>
    </>
  )
}

export function CostmapInspector({
  run,
  member,
  robots,
  unsupported,
}: {
  run: string
  member: string
  robots: string[]
  unsupported: boolean
}) {
  const [layer, select] = useState('local')
  const [vehicle, choose] = useState('')
  const [open, expand] = useState(false)
  const robot = robots.includes(vehicle) ? vehicle : robots[0] || ''
  const url = `costmaps/${encodeURIComponent(run)}/${layer}?${new URLSearchParams({ member, robot })}`
  return (
    <details className="telemetry" onToggle={(e) => expand(e.currentTarget.open)}>
      <summary style={{ cursor: 'pointer' }}>Nav2 代价地图与扫描回波</summary>
      {!run ? (
        <p>请先选择试验</p>
      ) : unsupported ? (
        <p>此试验不支持 Nav2 代价地图</p>
      ) : (
        open && (
          <>
            <div className="bar">
              <select aria-label="代价地图图层" value={layer} onChange={(e) => select(e.target.value)}>
                <option value="local">局部代价地图</option>
                <option value="global">全局代价地图</option>
                <option value="scans">双扫描器回波</option>
              </select>
              {robots.length > 1 && (
                <select aria-label="代价地图车辆" value={robot} onChange={(e) => choose(e.target.value)}>
                  {robots.map((r) => (
                    <option key={r}>{r}</option>
                  ))}
                </select>
              )}
            </div>
            <Preview key={url} url={url} />
          </>
        )
      )}
    </details>
  )
}
