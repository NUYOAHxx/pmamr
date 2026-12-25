#!/usr/bin/env node
// Smoke-check the navigation preview layout in a real browser over CDP.
// Usage: node scripts/check-preview.mjs [url]
import { spawn } from 'node:child_process'
import { mkdtempSync, rmSync } from 'node:fs'
import { tmpdir } from 'node:os'
import { join } from 'node:path'

const url = process.argv[2] || 'http://127.0.0.1:5174/'
const port = Number(process.env.PREVIEW_CDP_PORT || 9361)
const profile = mkdtempSync(join(tmpdir(), 'edge-preview-'))
const edge = process.env.EDGE_BIN || '/Applications/Microsoft Edge.app/Contents/MacOS/Microsoft Edge'
const sleep = ms => new Promise(resolve => setTimeout(resolve, ms))
let proc

async function connect() {
  for (let i = 0; i < 40; i++) {
    try {
      const res = await fetch(`http://127.0.0.1:${port}/json/version`)
      if (res.ok) return
    } catch {}
    await sleep(250)
  }
  throw new Error('browser CDP endpoint did not start')
}

async function open() {
  const res = await fetch(`http://127.0.0.1:${port}/json/new?${encodeURIComponent(url)}`, { method: 'PUT' })
  const page = await res.json()
  const ws = new WebSocket(page.webSocketDebuggerUrl)
  await new Promise((resolve, reject) => { ws.onopen = resolve; ws.onerror = reject })
  let id = 0
  const pending = new Map()
  ws.onmessage = event => {
    const msg = JSON.parse(event.data)
    if (msg.id && pending.has(msg.id)) { pending.get(msg.id)(msg); pending.delete(msg.id) }
  }
  const send = (method, params = {}) => new Promise(resolve => {
    const call = ++id
    pending.set(call, resolve)
    ws.send(JSON.stringify({ id: call, method, params }))
  })
  const evaluate = async expression => {
    const result = await send('Runtime.evaluate', { expression, awaitPromise: true, returnByValue: true })
    if (result.result?.exceptionDetails) throw new Error(result.result.exceptionDetails.text)
    return result.result?.result?.value
  }
  return { ws, send, evaluate }
}

async function waitFor(evaluate, expression, message) {
  for (let i = 0; i < 60; i++) {
    if (await evaluate(expression)) return
    await sleep(250)
  }
  throw new Error(message)
}

try {
  proc = spawn(edge, [
    '--headless=new', `--remote-debugging-port=${port}`, `--user-data-dir=${profile}`,
    '--no-first-run', '--disable-gpu', 'about:blank',
  ], { stdio: 'ignore' })
  await connect()
  const { ws, send, evaluate } = await open()
  await send('Page.enable')
  await send('Runtime.enable')
  await waitFor(evaluate, "document.querySelector('#root')?.children.length > 0", 'app did not render')
  // Open the design space, then the navigation-preview workflow step.
  await evaluate(`(() => {
    const buttons = [...document.querySelectorAll('button,a,[role=button]')]
    const design = buttons.find(x => (x.getAttribute('aria-label') || x.textContent.trim()) === '设计工作台')
      || buttons.find(x => /设计工作台/.test(x.getAttribute('aria-label') || '') && x.closest('aside.rail'))
    if (design) design.click()
  })()`)
  await sleep(700)
  // If the design page starts at vehicle setup, advance through the workflow steps.
  for (let i = 0; i < 3; i++) {
    if (await evaluate("!!document.querySelector('.projectNavigation .navEditor, .navEditor')")) break
    const advanced = await evaluate(`(() => {
      const buttons = [...document.querySelectorAll('button,a,[role=button]')]
      const next = buttons.find(x => /导航预演/.test(x.textContent || '') && !x.closest('aside.rail'))
        || buttons.find(x => /下一步/.test(x.textContent || '') && !x.closest('aside.rail'))
      if (next) { next.click(); return true }
      return false
    })()`)
    if (!advanced) break
    await sleep(700)
  }
  await waitFor(evaluate, "!!document.querySelector('.projectNavigation .navEditor, .navEditor')", 'navigation preview did not open')
  const report = []
  for (const width of [1440, 1100, 900, 620]) {
    await send('Emulation.setDeviceMetricsOverride', { width, height: 1000, deviceScaleFactor: 1, mobile: false })
    await sleep(300)
    const row = await evaluate(`(() => ({
      width: innerWidth,
      overflowX: document.documentElement.scrollWidth > innerWidth + 1,
      tabs: document.querySelectorAll('.navGroupTabs button').length,
      cards: document.querySelectorAll('.strategyCombo').length,
      preview: !!document.querySelector('.navDerived .previewHead, .previewHead'),
    }))()`)
    report.push({ ...row, width })
    if (row.overflowX) throw new Error(`horizontal overflow at ${width}px`)
  }
  console.log(JSON.stringify({ ok: true, url, layout: report }, null, 2))
  ws.close()
} finally {
  proc?.kill('SIGTERM')
  await sleep(300)
  rmSync(profile, { recursive: true, force: true })
}
