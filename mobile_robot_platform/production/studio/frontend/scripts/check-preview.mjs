#!/usr/bin/env node
// Smoke-check the navigation preview layout in a real browser over CDP.
// Usage: node scripts/check-preview.mjs [url] [--fleet-scope | --reset [--history] | --bench [--workspaces] | --random [--align-before-goal] [--link-grid-goal]]
import { spawn } from 'node:child_process'
import { mkdtempSync, rmSync } from 'node:fs'
import { tmpdir } from 'node:os'
import { join } from 'node:path'

const url = process.argv.slice(2).find(s => !s.startsWith('--')) || 'http://127.0.0.1:5174/'
const port = Number(process.env.PREVIEW_CDP_PORT || 9361)
const webgl = process.argv.includes('--webgl')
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
    if (result.result?.exceptionDetails) throw new Error(result.result.exceptionDetails.exception?.description ?? result.result.exceptionDetails.text)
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

// Browser-only live and replay data. Real parameter and map compilers still
// receive the editor's drafts, but no run ever leaves the disposable page.
function mockFleetRuns() {
  const original = window.fetch
  window.fleetDialogs = []
  for (const type of ['alert', 'confirm', 'prompt']) window[type] = () => {
    window.fleetDialogs.push(type)
    return false
  }
  let job = { state: 'idle' }, traces
  window.fetch = async (path, init) => {
    const endpoint = new URL(path, location.href).pathname
    if (endpoint === '/api/planar/project') {
      window.runRequest = JSON.parse(init.body)
      const project = window.compiledDraft
      const members = project.members.map((m, i) => ({
        ...m, x:m.start[0], y:m.start[1], yaw:0, speed:0, plan:[],
        stage:i ? 'precision' : 'navigation', phase:i ? 'hold' : 'follow_path',
      }))
      const id = 'browser-fleet'
      job = { id, state:'running', planned:2, project, rows:[], spec:project.members[0],
        live:{ ...members[0], job:id, leg:0, members } }
      window.finishFleet = () => {
        const rows = members.map((_, i) => ({
          scene:'project', failures:[], navigation_passed:true,
          navigation_outcome:{center_error_m:.002, yaw_error_rad:.001},
          precision:{passed:true, corrected:true, center_error_m:.000006, yaw_error_rad:0, hold_s:.5},
          peer_brakes:i ? 0 : 2, routes:[{kind:i ? 'bay' : 'goal', points:17,
            requested_s:.05, granted_s:.1, released_s:.4, blockers:i ? [] : ['robot02']}],
        }))
        traces = members.map((m, i) => {
          const sample = (t, dx) => [t, m.x+dx, m.y, 0, 0, 0, null, null, null, null, null, null, null, 0, null, null, .000006]
          return { columns:['seconds','x','y','yaw'], goal:project.stops[i][1],
            samples:[sample(.1, 0), sample(.2, .1)],
            precision:{ samples:[[m.x+.12, m.y, 0, 'hold']] },
            fleet_precision_samples:i ? [sample(.3,.11), sample(.4,.12), sample(.5,.13)] : [sample(.3,.11)] }
        })
        job = { ...job, state:'finished', rows }
      }
      return Response.json(job)
    }
    if (endpoint === '/api/planar' || endpoint === '/api/planar/live') return Response.json(job)
    if (endpoint === '/api/planar/history') return Response.json([])
    if (endpoint.startsWith('/api/planar/trace/browser-fleet/')) {
      return Response.json({ ...traces[Number(endpoint.split('/').at(-1))], members:traces })
    }
    if (endpoint.startsWith('/api/planar/') && endpoint !== '/api/planar/preview') throw Error('Unexpected fleet request ' + endpoint)
    const response = await original(path, init)
    if (response.ok && endpoint === '/api/planar/preview') window.mapInput = JSON.parse(init.body)
    if (response.ok && endpoint === '/api/navigation-preview') {
      window.navInput = JSON.parse(init.body)
      window.navGoal = (await response.clone().json()).goal
    }
    return response
  }
}

// Measure the first layout after a DOM change separately from two animation
// frames and data readiness. No project is saved and no ROS job is started.
async function benchmark(rounds, workspaces) {
  const rows = []
  const wait = ms => new Promise(resolve => setTimeout(resolve, ms))
  performance.setResourceTimingBufferSize(5000)
  const labels = workspaces
    ? ['工作首页', '试验中心', '执行队列', '仿真运行', '结果分析', '项目与资源', '系统设置', '使用指南', '设计工作台']
    : ['参数清单', '参数设置', '行驶策略', '2 · 场景', '1 · 车辆', '3 · 导航']
  for (let round = 0; round <= rounds; round++) {
    for (const label of labels) {
      const btn = workspaces
        ? document.querySelector((label === '执行队列' ? '.workspaceSteps' : '.rail nav') + ' button[aria-label="' + label + '"]')
        : [...document.querySelectorAll('button')].find(b => b.offsetWidth && !b.closest('[inert]') && b.textContent.trim().startsWith(label))
      if (!btn) throw new Error('Missing visible button ' + label)
      let first
      const obs = new MutationObserver(() => {
        if (first == null) {
          document.querySelector('article').getBoundingClientRect()
          first = performance.now() - start
        }
      })
      obs.observe(document.querySelector('article'), { childList: true, subtree: true, attributes: true })
      const start = performance.now()
      btn.click()
      await new Promise(resolve => requestAnimationFrame(() => requestAnimationFrame(resolve)))
      const frames = performance.now() - start
      await wait(650)
      obs.disconnect()
      if (!first) throw new Error('No observed update for ' + label)
      if (workspaces && btn.getAttribute('aria-current') !== 'page')
        throw new Error('Workspace selection did not change to ' + label)
      const requests = performance.getEntriesByType('resource')
        .filter(entry => entry.startTime >= start && entry.name.includes('/api/'))
        .map(entry => ({ api: new URL(entry.name).pathname.slice(5), ms: entry.responseEnd - start, bytes: entry.decodedBodySize }))
        .filter(({ api }) => !/^(station|kit|trial-queue|planar(\/live)?)$/.test(api))
      rows.push({ round, label, first, frames, requests })
    }
  }
  return { width: innerWidth, height: innerHeight, dpr: devicePixelRatio, rows }
}

try {
  proc = spawn(edge, [
    '--headless=new', `--remote-debugging-port=${port}`, `--user-data-dir=${profile}`,
    '--no-first-run', webgl ? '--enable-unsafe-swiftshader' : '--disable-gpu', 'about:blank',
  ], { stdio: 'ignore' })
  await connect()
  const { ws, send, evaluate } = await open()
  await send('Page.enable')
  await send('Runtime.enable')
  await waitFor(evaluate, "document.querySelector('#root')?.children.length > 0", 'app did not render')
  await send('Emulation.setDeviceMetricsOverride', { width: 1920, height: 1200, deviceScaleFactor: 1, mobile: false })
  const click = async label => {
    const query = `[...document.querySelectorAll('button')].find(b => b.offsetWidth && !b.disabled && b.textContent.trim().startsWith(${JSON.stringify(label)}))`
    await waitFor(evaluate, '!!' + query, 'Missing ' + label)
    await evaluate(query + '.click()')
  }
  // A launch button normally persists a new project. Keep this fixture entirely
  // in the disposable browser. All parameter and map previews use the real API.
  const fleetScope = process.argv.includes('--fleet-scope')
  await evaluate(`(() => {
    const original = window.fetch
    window.fetch = async (path, init) => {
      if (path === '/api/projects' && init?.method === 'POST') {
        const draft = JSON.parse(init.body)
        if (${fleetScope}) {
          Object.assign(draft, {mode:'fleet', precision_stop:false, controller:'dwb',planner:'navfn',
            model:'differential', speed:.6, size:[840,510,612], motion:{}, nav_tuning:{}, fleet_plan:{
              jobs:[[3,6,0,5,6,0,2],[9,6,0,11,6,0,1]],auto:false,zones:[],bays:[],
              profiles:['differential','mecanum'].map(model=>({model,planner:'navfn',controller:'dwb',
                speed:.6,size:[840,510,612],motion:{},nav_tuning:{}}))}})
        }
        return Response.json({id:'browser-fixture', revision:1, draft})
      }
      const response = await original(path, init)
      if (response.ok && String(path).split('?')[0] === '/api/planar/preview') window.compiledDraft = await response.clone().json()
      return response
    }
  })()`)
  if (fleetScope) await evaluate(`(${mockFleetRuns.toString()})()`)
  await click(fleetScope ? '多车测试项目' : '单车测试项目')
  await click('3 · 导航')
  await waitFor(evaluate, "!!document.querySelector('#navInspector')", 'navigation preview did not open')
  await sleep(1000)
  const livePoint = process.argv.includes('--live-point')
  const openPreset = async () => {
    const preset = "[...document.querySelectorAll('#navInspector .strategyPresetItem')].find(e=>e.querySelector('strong')?.textContent==='NavFn + MPPI')"
    if (!await evaluate('!!' + preset)) await click('展开全部')
    await waitFor(evaluate, '!!' + preset, 'Missing combination preset')
    await evaluate(preset + '.click()')
    await waitFor(evaluate, "!!document.querySelector('.strategyInlinePanel') && !document.querySelector('dialog[open]')", 'Missing inline preview')
  }
  if (fleetScope) {
    const toggle = `document.querySelector('#navInspector .precisionSlot input[aria-label="全队精停"]')`
    const fleetReady = (on, i = 0) => `window.compiledDraft?.members?.length === 2 &&
      window.compiledDraft.precision_stop === ${on} && !window.compiledDraft.arrival_profile &&
      window.compiledDraft.members.every(m => m.precision_stop === ${on}) &&
      [window.mapInput, window.navInput].every(d => d?.mode === 'fleet' && d.precision_stop === false &&
        (d.fleet_plan?.precision_stop ?? false) === ${on} && d.fleet_plan.profiles.every(p => !('precision_stop' in p))) &&
      window.navInput.model === window.compiledDraft.members[${i}].model &&
      window.navInput.controller === window.compiledDraft.members[${i}].controller &&
      Math.abs(window.navGoal?.xy_goal_tolerance * 1000 - window.compiledDraft.members[${i}].goal_mm) < 1e-8 &&
      ${toggle}?.checked === ${on} && !${toggle}.disabled &&
      document.querySelector('.runModeBar')?.textContent.includes('全队精停 ${on ? '开启' : '关闭'}') &&
      ['0.01 mm','0.01°','0.5 秒','${on ? '独立精停' : '不追加精停'}'].every(s =>
        document.querySelector('.arrivalRule')?.textContent.includes(s))`
    await waitFor(evaluate, fleetReady(false), 'Missing or incorrect default fleet precision')
    await evaluate(`window.offKey = window.compiledDraft.key; ${toggle}.click()`)
    await waitFor(evaluate, `${fleetReady(true)} && window.compiledDraft.key !== window.offKey &&
      window.mapInput.fleet_plan.precision_stop === true`, 'Fleet precision did not reach both compilers')
    await click('展开全部')
    await click('Smac Hybrid + Graceful')
    await waitFor(evaluate, `['应用后 Nav2', '全队精停开启'].every(s =>
      document.querySelector('.strategyInlinePanel')?.textContent.includes(s)) &&
      window.navInput.fleet_plan.precision_stop && !document.querySelector('dialog[open]')`, 'Missing inline fleet checker')
    await click('应用组合预设')
    await waitFor(evaluate, `${fleetReady(true)} && window.compiledDraft.members[0].settings.nav_tuning.graceful_slowdown_m === .5 &&
      window.compiledDraft.members[1].controller === 'dwb' &&
      window.compiledDraft.members[1].settings.nav_tuning.graceful_slowdown_m == null`, 'Preset not isolated to selected car')
    await click('仅车 1')
    await waitFor(evaluate, `window.compiledDraft.arrival_profile === 'point-1mm-v2' &&
      !window.compiledDraft.members && !${toggle} && [window.mapInput, window.navInput].every(d =>
        d.mode === 'single' && d.precision_stop === false && !d.fleet_plan) &&
      document.querySelector('#navInspector')?.textContent.includes('车身中心 / 航向 ≤ 1 mm / 1°')`, 'Fleet precision leaked into isolated job')
    await click('全队')
    await waitFor(evaluate, fleetReady(true), 'Did not restore fleet precision')
    await evaluate(`(() => {
      const select = document.querySelector('select[aria-label="配置车辆"]')
      select.value = '1'
      select.dispatchEvent(new Event('change', { bubbles:true }))
    })()`)
    await waitFor(evaluate, fleetReady(true, 1), 'Second vehicle lost fleet settings')
    await evaluate(`${toggle}.click()`)
    await waitFor(evaluate, `${fleetReady(false, 1)} && window.mapInput.fleet_plan.precision_stop === false`,
      'Switching off from the second vehicle failed')
    await evaluate(`${toggle}.click()`)
    await waitFor(evaluate, fleetReady(true, 1), 'Could not re-enable fleet precision')
    await click('启动预演')
    await waitFor(evaluate, `window.runRequest?.key === window.compiledDraft.key &&
      window.runRequest.draft.fleet_plan.precision_stop && !window.runRequest.draft.precision_stop &&
      ${toggle}.disabled && document.querySelector('.mapHud [data-stage="precision"]')?.textContent.includes('车 2') &&
      document.querySelector('.mapHud [data-stage="navigation"]')?.textContent.includes('车 1')`, 'Wrong fleet request or live stages')
    await evaluate('window.finishFleet()')
    await waitFor(evaluate, `document.querySelectorAll('.fleetArrival').length === 2 &&
      document.querySelector('.runErrorCell')?.textContent.includes('0.00600 mm') &&
      ['多车到位','精停达标','联合制动 2 次','联合制动 0 次'].every(s =>
        document.querySelector('.runResult')?.textContent.includes(s))`, 'Missing fleet arrival evidence')
    await click('任务路线')
    await waitFor(evaluate, `['实际路线预约','退让位','17 个路径点','申请 0.050 s','放行 0.100 s','释放 0.400 s','阻塞车辆 · 车 2']
      .every(s => document.querySelector('.dockBody')?.textContent.includes(s))`, 'Missing actual route or blocker evidence')
    await click('回放')
    await waitFor(evaluate, `document.querySelector('.replayRange')?.max === '4' &&
      document.querySelector('.replayTime')?.textContent.includes('0.50 s') &&
      document.querySelectorAll('.mapHud [data-stage="precision"]').length === 2 &&
      document.querySelector('.replayPhase')?.textContent.includes('车 1 · 到站精停末帧')`, 'Replay stopped before the last fleet precision frame')
    await evaluate(`document.querySelector('button[aria-label="首帧"]').click()`)
    await waitFor(evaluate, `document.querySelectorAll('.mapHud [data-stage="navigation"]').length === 2 &&
      document.querySelector('.replayTime')?.textContent.includes('0.10 s')`, 'Replay did not rewind both vehicles')
    if (await evaluate("window.fleetDialogs.length || !!document.querySelector('dialog[open]')")) throw Error('Unexpected fleet dialog')
    console.log('Fleet precision, preset isolation, live stages, reservations, joint braking and synchronized replay checked')
  } else if (livePoint || process.argv.includes('--live-stations')) {
    // Run only on an isolated Studio with a disposable two-station template.
    const toggle = "document.querySelector('#navInspector .navAlgorithms .precisionSlot input')"
    if (livePoint) {
      await openPreset()
      await evaluate("document.querySelector('.strategyInlineActions button:last-child').click()")
      if (await evaluate(toggle + '.checked')) throw new Error('Cancel changed precision')
      await openPreset()
      await click('应用组合预设')
      if (await evaluate(toggle + '.checked')) throw new Error('Preset changed precision')
      await evaluate(toggle + '.click()')
      await waitFor(evaluate, toggle + ".checked && document.querySelector('.runModeBar')?.textContent.includes('直行') && document.querySelector('.runModeBar')?.textContent.includes('MPPI')", 'Missing compiled approach')
    }
    if (!await evaluate(toggle + '?.checked')) throw new Error('Expected precision next to the controller')
    if (webgl) {
      await click('三维')
      await waitFor(evaluate, "document.querySelector('.rehearsalViewport canvas')?.width > 0", 'WebGL canvas unavailable')
      await click('跟随车辆')
    }
    await evaluate(`(() => {
      window.stats48 = {frames:{},stages:[], phases:{}, changes: {}, seen: {}, traces:0}
      const q = window.stats48
      const request = window.fetch
      window.fetch = async (...args) => {
        const r = await request(...args)
        const path = new URL(r.url).pathname
        if (path.includes('planar/trace/')) q.traces++
        if (r.ok && path.endsWith('/planar/live')) {
          const {live, state} = await r.clone().json()
          if (state === 'running' && live?.stage) {
            const k = live.leg+'-'+live.stage
            const pos = [live.x, live.y, live.yaw].join(',')
            if (q.seen[k] !== pos) q.changes[k] = (q.changes[k]||0)+1
            q.seen[k]=pos
            q.frames[k]=(q.frames[k]||0)+1
            if (q.stages.at(-1)!==k) q.stages.push(k)
            q.phases[live.phase] = true
          }
          q.state = state
        }
        return r
      }
    })()`)
    await click('启动预演')
    let prev = '', seen = new Set(), curveVisible = false
    const poses = new Map()
    for (let i=0; i<900; i++) {
      await sleep(200)
      const data=await evaluate(`(() => {const el = [...document.querySelectorAll('.mapHud')].find(e=>e.offsetWidth)
        const car=document.querySelector('svg [data-object="vehicle"]')
        return {state:stats48.state,stage:el?.dataset.stage,text:el?.innerText,frames:stats48.frames,
          location: car && car.getAttribute('transform')+car.firstElementChild.getAttribute('transform')}
      })()`)
      if (data.stage && data.location) {
        if (!poses.has(data.stage)) poses.set(data.stage, new Set())
        poses.get(data.stage).add(data.location)
      }
      if (data.stage==='navigation' && /退站|到站精停/.test(data.text)) throw new Error('Wrong navigation phase')
      if (data.stage === 'precision' && data.text.includes('行进中对正') && data.text.includes('最终目标')) curveVisible = true
      if (data.stage && data.stage!==prev) {
        console.log('HUD',JSON.stringify(data))
        prev=data.stage
        seen.add(prev)
        if (process.env.PREVIEW_SCREENSHOT_DIR) {
          const capture=await send('Page.captureScreenshot',{format:'png'})
          ;(await import('node:fs')).writeFileSync(join(process.env.PREVIEW_SCREENSHOT_DIR, 'live-'+i+'-'+prev+'.png'), Buffer.from(capture.result.data,'base64'))
        }
      }
      if (i>10 && ['finished','error','cancelled'].includes(data.state)) break
    }
    const stats=await evaluate('window.stats48')
    console.log('stats', JSON.stringify(stats), 'distinct vehicle poses',
      JSON.stringify(Object.fromEntries([...poses].map(([k,s])=>[k,s.size]))))
    const stages = livePoint ? ['navigation','precision'] : ['navigation','precision','departure']
    if (!webgl && poses.size && !stages.every(k => poses.get(k)?.size>3))
      throw new Error('Vehicle did not move on the fallback canvas')
    const expected = livePoint ? ['0-precision'] : ['0-precision','0-departure','1-precision']
    if (!stages.every(stage => seen.has(stage)) || stats.state!=='finished' ||
        !expected.every(k=>stats.changes[k]>2) || !stats.phases.insert)
      throw new Error('Station frames or visible phases missing')
    if (!livePoint && !stats.phases.planning_exit) throw new Error('Missing pre-departure planning stage')
    if (process.argv.includes('--expect-curve') && (!stats.phases.curve || !curveVisible))
      throw new Error('Smooth approach not shown on the live canvas')
    await waitFor(evaluate, "document.querySelector('.runReadiness')?.textContent.includes('上次通过')", 'Live preview did not pass')
  } else if (process.argv.includes('--bench')) {
    const data = await evaluate(`(${benchmark})(${Number(process.env.PREVIEW_ROUNDS || 5)}, ${process.argv.includes('--workspaces')})`)
    console.log(JSON.stringify(data))
  } else {
    async function drawPair(seed, kind) {
      await evaluate(`document.querySelector('button[aria-label="随机目标设置"]').click()`)
      await evaluate(`(() => {
        const form = document.querySelector('dialog.goalOptions[open] form')
        const set = (el, value) => {
          Object.getOwnPropertyDescriptor(Object.getPrototypeOf(el), 'value').set.call(el, value)
          el.dispatchEvent(new Event(el.tagName === 'INPUT' ? 'input' : 'change', { bubbles: true }))
        }
        set(form.querySelector('select'), 'pair')
        set(form.querySelectorAll('select')[1], ${JSON.stringify(kind)})
        set(form.querySelectorAll('select')[2], 'continuous')
        set(form.querySelector('input'), '${seed}')
      })()`)
      await evaluate("document.querySelector('dialog.goalOptions form').requestSubmit()")
      await waitFor(evaluate, `!document.querySelector('dialog.goalOptions[open]') && document.querySelector('dialog.goalOptions')?.textContent.includes('上次种子 ${seed}')`, 'random draw did not complete')
      if (!await evaluate(`performance.getEntriesByType('resource').some(e=>e.name.includes('random-goal?seed=${seed}&kind=${kind}&random_start=true&continuous=true'))`))
        throw new Error('Wrong random goal parameters')
    }
    if (process.argv.includes('--random')) await drawPair(131, 'turn')
    if (process.argv.includes('--reset')) {
      await drawPair(12, 'near')
      // A failed candidate request must never leave a usable Apply button.
      await evaluate(`(() => {
        const old = window.fetch
        window.fetch = (path, init) => {
          if (path === '/api/navigation-preview' && JSON.parse(init.body).controller === 'mppi') {
            window.fetch = old
            return Promise.resolve(Response.json({detail:'测试候选无效'}, {status:422}))
          }
          return old(path, init)
        }
      })()`)
      await openPreset()
      await waitFor(evaluate, "document.querySelector('.strategyInlinePanel')?.textContent.includes('测试候选无效') && document.querySelector('.strategyInlineActions .primary')?.disabled", 'Invalid preset could be applied')
      await evaluate("document.querySelector('.strategyInlineActions button:last-child').click()")
      await openPreset()
      await waitFor(evaluate, "document.querySelector('.strategyInlinePanel')?.textContent.includes('应用后 Nav2')", 'Missing preview of new limits')
      await click('应用组合预设')
      await waitFor(evaluate, "window.compiledDraft?.settings.navigation.controller === 'mppi' && !!document.querySelector('.runPrecision input')", 'MPPI preset not applied')
      const toggle = "document.querySelector('.runPrecision input')"
      await evaluate(`if (!${toggle}.checked) ${toggle}.click()`)
      await waitFor(evaluate, 'window.compiledDraft.precision_stop === true', 'Precision did not turn on')
      await evaluate('window.beforeReset = window.compiledDraft')
      await click('还原当前组合参数')
      await evaluate("document.querySelector('.strategyInlineActions button:last-child').click()")
      if (!await evaluate('window.beforeReset.key === window.compiledDraft.key')) throw Error('Cancel changed draft')
      await click('还原当前组合参数')
      await click('确认还原')
      await waitFor(evaluate, `window.compiledDraft.key !== window.beforeReset.key &&
        window.compiledDraft.precision_stop && window.compiledDraft.settings.navigation.controller === 'mppi' &&
        window.compiledDraft.settings.navigation.planner === 'navfn' &&
        window.compiledDraft.settings.nav_tuning.local_resolution_m === .025 &&
        window.compiledDraft.static_clearance_m === window.beforeReset.static_clearance_m &&
        document.querySelector('.strategySectionTitle')?.textContent.includes('平台默认参数')`, 'Restore did not retain algorithm, map or precision')
      console.log('Preset comparison, cancel and restore checked')
    }
    if (process.argv.includes('--hybrid-approach')) {
      // An unsaved site draft. Check the parameters returned by the real
      // compiler as well as the labels. Never launch ROS or write a project.
      await drawPair(12, 'near')
      const toggle = "document.querySelector('.runPrecision input')"
      const mode = "document.querySelector('#hybridApproach')"
      await evaluate(`(() => {
        const original = window.fetch
        window.fetch = async (...args) => {
          const response = await original(...args)
          if (response.ok && new URL(response.url).pathname === '/api/planar/preview')
            window.testPreview = await response.clone().json()
          return response
        }
      })()`)
      await click('展开全部')
      await click('Smac Hybrid + Graceful')
      await click('应用组合预设')
      await waitFor(evaluate, mode + " && !" + toggle + ".disabled", 'No Hybrid approach choice')
      await evaluate(`if (${toggle}.checked) ${toggle}.click()`)
      await click('任务路线')
      const approach = value => evaluate(`(() => {
        const select = ${mode}
        select.closest('details').open = true
        select.value = '${value}'
        select.dispatchEvent(new Event('change', { bubbles: true }))
      })()`)
      await approach('turn')
      await waitFor(evaluate, `${mode}.value === 'turn' && window.testPreview?.controller_turn?.strategy === 'turn-v1'
        && !window.testPreview.precision_stop && window.testPreview.goal_mm === 1
        && window.testPreview.settings.nav_tuning.graceful_slowdown_m === .5`, 'Wrong controller-only approach')
      await evaluate(toggle + '.click()')
      await waitFor(evaluate, `${mode}.value === '' && window.testPreview?.precision_stop
        && !window.testPreview.controller_turn && window.testPreview.settings.nav_tuning.graceful_slowdown_m === .18`,
        'Switching precision left stale approach fields')
      await approach('turn')
      await waitFor(evaluate, "window.testPreview?.point_alignment === 'turn-v1' && window.testPreview.goal_mm === 15",
        'Precision did not use the selected handoff')
      await approach('')
      await waitFor(evaluate, "window.testPreview?.point_alignment !== 'turn-v1' && !window.testPreview.controller_turn",
        'Could not return to default approach')
      if (process.argv.includes('--reverse-access')) {
        await drawPair(14, 'near')
        await waitFor(evaluate, 'window.testPreview?.forward_access?.reverse_m === .125', 'Missing reverse stroke')
        await evaluate('window.originalPair = JSON.stringify([window.testPreview.start, window.testPreview.stops])')
        await openPreset()
        await click('应用组合预设')
        await waitFor(evaluate, "!!document.querySelector('#alignBeforeGoal')", 'Missing alignment')
        await evaluate("document.querySelector('#alignBeforeGoal').click()")
        await waitFor(evaluate, `window.testPreview.settings.navigation.controller === 'mppi'
          && window.testPreview.settings.navigation.planner === 'navfn' && window.testPreview.precision_stop
          && window.testPreview.point_alignment === 'reverse' && window.testPreview.static_clearance_m === .1
          && window.testPreview.settings.nav_tuning.local_resolution_m === .025
          && !window.testPreview.controller_turn && !window.testPreview.hybrid_approach
          && window.originalPair === JSON.stringify([window.testPreview.start, window.testPreview.stops])
          && document.querySelector('#alignBeforeGoal')?.checked && !document.querySelector('#straightenPivot')`,
          'Wrong reverse-access draft or target changed')
      }
    }
    if (process.argv.includes('--align-before-goal')) {
      const change = (index, value) => evaluate(`(() => {
        const s = document.querySelectorAll('#navInspector .customCombo select')[${index}]
        s.value = '${value}'
        s.dispatchEvent(new Event('change', { bubbles: true }))
      })()`)
      await change(0, 'navfn')
      await change(1, 'graceful')
      await waitFor(evaluate, "!!document.querySelector('#alignBeforeGoal')", 'No alignment option')
      const toggle = "document.querySelector('.runPrecision input')"
      await waitFor(evaluate, toggle + "?.disabled === false", 'No precision toggle')
      await evaluate(`if (!${toggle}.checked) ${toggle}.click()`)
      await waitFor(evaluate, "document.querySelector('#alignBeforeGoal')?.disabled === false", 'Could not enable alignment')
      await evaluate("document.querySelector('#alignBeforeGoal').click()")
      await waitFor(evaluate, "!!document.querySelector('#straightenPivot')", 'Missing pivot option')
      await evaluate("document.querySelector('#straightenPivot').click()")
      await waitFor(evaluate, "document.querySelector('#straightenPivot')?.checked", 'Pivot option did not activate')
      await click('任务路线')
      await waitFor(evaluate, "document.querySelector('#alignBeforeGoal')?.checked && [...document.querySelectorAll('.runEntryNote')].some(el => /整圈转向空间|轴向接管点|提前对正/.test(el.textContent))", 'No point alignment decision in preview')
      await evaluate(toggle + '.click()')
      await waitFor(evaluate, "!document.querySelector('#alignBeforeGoal')?.checked && !document.querySelector('#straightenPivot') && ![...document.querySelectorAll('.runEntryNote')].some(el => /整圈转向空间|轴向接管点|提前对正/.test(el.textContent))", 'Alignment persisted after precision was disabled')
      await change(1, 'dwb')
    }
    if (process.argv.includes('--link-grid-goal')) {
      await evaluate(`(() => {
        const s = document.querySelector('#navInspector .customCombo select')
        s.value = 'smac2d'
        s.dispatchEvent(new Event('change', { bubbles: true }))
      })()`)
      await waitFor(evaluate, "!!document.querySelector('#linkGridGoal')", 'Missing grid endpoint option')
      await evaluate("document.querySelector('#linkGridGoal').click()")
      await click('任务路线')
      await waitFor(evaluate, "document.querySelector('#linkGridGoal')?.checked && [...document.querySelectorAll('span[data-on]')].some(el => el.textContent.includes('平台补线'))", 'Project did not acknowledge the grid endpoint')
    }
    if (process.argv.includes('--history')) {
      // Needs one local historical project. Never start a run or save the draft.
      await click('历史记录')
      const history = "document.querySelector('.runHistoryPick select')"
      await waitFor(evaluate, history + '?.options.length > 1', 'No historical project for the replay check')
      if (!await evaluate("performance.getEntriesByType('resource').some(e => e.name.endsWith('/api/planar/history?compact=true'))")) {
        throw new Error('History selector did not request compact records')
      }
      const selectedJob = await evaluate(`(() => {
        performance.clearResourceTimings()
        const select = ${history}
        select.selectedIndex = 1
        const job = select.value
        select.dispatchEvent(new Event('change', { bubbles: true }))
        return job
      })()`)
      await waitFor(evaluate, "document.querySelector('.viewportTools')?.textContent.includes('冻结地图与包络')", 'No snapshot view')
      await sleep(400)
      const fetched = await evaluate(`performance.getEntriesByType('resource').some(e =>
        ['/api/scene/', '/api/assembly/parts', '/api/registration'].some(p => e.name.includes(p)))`)
      if (fetched) throw new Error('Replay fetched live draft geometry')
      if (!await evaluate(`(() => {
        const job = ${JSON.stringify(selectedJob)}
        return performance.getEntriesByType('resource').some(e => e.name.endsWith('/api/planar/history/' + job)) &&
          [...document.querySelectorAll('.runObsList')].every(el => el.open === !!el.querySelector('.diagBody'))
      })()`)) throw new Error('Failed to load the selected snapshot or deferred diagnostics')
      const closed = "document.querySelector('.runObsList:not([open])')"
      if (await evaluate('!!' + closed)) {
        await evaluate(closed + ".querySelector('summary').click()")
        await waitFor(evaluate, "!!document.querySelector('.runObsList[open] .diagBody')", 'Missing opened diagnostics')
      }
      await click('历史记录')
      await evaluate(`(() => {
        const select = ${history}
        select.selectedIndex = 0
        select.dispatchEvent(new Event('change', { bubbles: true }))
      })()`)
      await waitFor(evaluate, "!!document.querySelector('.viewportTools') && !document.querySelector('.viewportTools').textContent.includes('冻结地图与包络')", 'Did not return to draft')
    }
    await click('参数清单')
    await waitFor(evaluate, "document.querySelectorAll('.navInventory tbody tr').length > 0", 'Missing parameter rows')
    const inventory = await evaluate(`(() => {
      const root = document.querySelector('.navInventory')
      const more = [...root.querySelectorAll('button')].find(b => b.textContent.startsWith('显示全部'))
      const initial = root.querySelectorAll('tbody tr').length
      more?.click()
      return { initial, truncated: !!more }
    })()`)
    if (inventory.truncated) await waitFor(evaluate, `document.querySelectorAll('.navInventory tbody tr').length > ${inventory.initial}`, 'Incomplete parameter inventory')
    await click('行驶策略')
    await click('参数核对')
    await waitFor(evaluate, "!!document.querySelector('.navDerived .previewHead')", 'Missing navigation parameters')
    const report = []
    for (const width of [1440, 1100, 900, 620, 390]) {
      await send('Emulation.setDeviceMetricsOverride', { width, height: 1000, deviceScaleFactor: 1, mobile: false })
      await sleep(300)
      const row = await evaluate(`(() => {
        const stage = document.querySelector('.navMapStage:not([hidden])')
        const bounds = () => ['width','height','x','y'].map(k => stage.firstElementChild.getBoundingClientRect()[k]).join(',')
        const original = bounds()
        const hud = document.createElement('p')
        hud.className = 'mapHud'
        stage.append(hud)
        hud.innerHTML = '<span>前进</span><b>状态</b>'
        const short = bounds()
        hud.innerHTML += '<b>已停稳，正在规划退站和下一段路线</b>'.repeat(12)
        const stable = original === short && short === bounds() && hud.scrollWidth > hud.clientWidth && hud.offsetHeight === 24
        hud.remove()
        return { stable,
        width: innerWidth,
        overflowX: document.documentElement.scrollWidth > innerWidth + 1,
        tabs: document.querySelectorAll('#navInspector .inspectorSwitch button').length,
        choices: document.querySelectorAll('#navInspector .customCombo select').length,
        preview: !!document.querySelector('.navDerived .previewHead'),
      }})()`)
      report.push(row)
      if (!row.stable || row.width !== width || row.overflowX || row.tabs !== 4 || row.choices < 2 || !row.preview)
        throw new Error('Incomplete navigation layout ' + JSON.stringify(row))
    }
    console.log(JSON.stringify({ ok: true, url, inventory, layout: report }, null, 2))
  }
  ws.close()
} finally {
  proc?.kill('SIGTERM')
  await sleep(300)
  rmSync(profile, { recursive: true, force: true, maxRetries: 6, retryDelay: 150 })
}
