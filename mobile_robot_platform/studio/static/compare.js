// Comparison owns its snapshots. Never advance the driver's live state.
const names = {diff:"差速", mecanum:"麦克纳姆", omni4:"四轮全向", dual_steer:"双舵轮"};
const drives = Object.keys(names);
const copy = value => JSON.parse(JSON.stringify(value));
const degrees = 180 / Math.PI;
const fixed = n => n == null ? "—" : n.toFixed(3);
const caveat = "合成运动学定时回放，不能据此计算导航成功率或判定可达性。";
const method = "差速不支持横移，仅将 vy 置零。限速、加减速和转舵会改变实际行程。路程按相邻采样中心累加，旋转取逐步绝对角差。净距与碰撞取各步返回值，— 表示无数据。仿真耗时包含停止时间，首次碰撞按首次检出帧计时。";

export function preset(key) {
  // Number of 50 ms intervals, vx, vy, wz (SI).
  const segments = {
    straight:[[60,.4],[20,0]],
    lateral:[[50,0,.3],[20,0]],
    mixed:[[40,.35],[40,0,.3],[40,0,0,.75],[40,.35],[20,0]]
  };
  return segments[key].flatMap(([count,vx,vy=0,wz=0]) =>
    Array.from({length:count}, () => ({cmd:{vx,vy,wz},dt:.05})));
}

function variant(params, drive, presets) {
  if (drive === params.drive) return copy(params);
  const p = copy(presets[drive]);
  for (const key of ["length","width","height","wheel_radius","wheel_width","max_vx","max_wz","max_wheel_speed"]) {
    if (params[key] != null) p[key] = params[key];
  }
  if (drive !== "diff" && params.drive !== "diff") p.max_vy = params.max_vy;
  return p;
}

export function snapshot({params,scene}, history, title, presets) {
  if (!history?.length) throw Error("驾驶记录为空，请先驾驶或选择预设。");
  const commands = history.map(({cmd:{vx,vy,wz,stop},dt})=>{
    if (![vx,vy,wz,dt].every(Number.isFinite) || dt<0) throw Error("驾驶记录中的速度或步长无效。");
    return {cmd:{vx,vy,wz,...(stop?{stop:true}:{})},dt};
  });
  return {title,scene:copy(scene),vehicles:drives.map(d=>variant(params,d,presets)),commands};
}

// Commit a complete frame only after all four solvers return.
export async function simulate(input, step, progress=()=>{}, cancelled=()=>false) {
  const {vehicles,commands,scene} = input;
  const rows = vehicles.map(({drive})=>({
    drive, distance_m:0, elapsed_s:0, rotation_deg:0, min_clearance_m:null,
    collision:false, first_collision_s:null, ignored_vy_s:0
  }));
  const frames = [];
  // The service samples the initial footprint with dt=0, including overlap.
  let states = vehicles.map(()=>null);
  for (const [index,{cmd,dt}] of [{cmd:{vx:0,vy:0,wz:0},dt:0},...commands].entries()) {
    const next = await Promise.all(vehicles.map((params,i) =>
      step({params,scene,state:states[i],cmd:{...cmd},dt}).catch(error=>{throw Error(names[params.drive]+" · "+error.message)})));
    if (cancelled()) return null;
    const frame = next.map(({x,y,yaw,t,collision,clearance,wheels},i)=>{
      if (![x,y,yaw,t].every(Number.isFinite) || typeof collision!=="boolean" ||
          !(clearance===null || Number.isFinite(clearance))) throw Error(names[rows[i].drive]+" 返回的状态无效");
      const prev = frames[index-1]?.[i] ?? scene.start, r = rows[i], da = yaw-prev.yaw;
      r.distance_m += Math.hypot(x-prev.x,y-prev.y);
      r.rotation_deg += Math.abs(Math.atan2(Math.sin(da),Math.cos(da)))*degrees;
      r.elapsed_s = t;
      if (r.drive==="diff" && cmd.vy!==0) r.ignored_vy_s += dt;
      if (clearance!==null) r.min_clearance_m = Math.min(r.min_clearance_m ?? Infinity,clearance);
      if (collision) {
        r.collision = true;
        r.first_collision_s ??= t;
      }
      return {x,y,yaw,t,collision,clearance,steer:wheels?.map(w=>w.steer)};
    });
    states = next;
    frames.push(frame);
    progress(index);
  }
  return {title:input.title,caveat,method,input,rows,frames};
}

const columns = {drive:"底盘",distance_m:"路程 (m)",elapsed_s:"仿真耗时 (s)",rotation_deg:"累计旋转 (°)",
  min_clearance_m:"最小净距 (m)",collision:"发生碰撞",first_collision_s:"首次碰撞 (s)",ignored_vy_s:"忽略横移 (s)"};
function cells(row) {
  return Object.keys(columns).map(k=>k==="drive"?names[row.drive]:k==="collision"?(row[k]?"是":"否"):fixed(row[k]));
}
function description({input:{vehicles,scene,commands},title}) {
  const {length,width,height}=vehicles[0], {x,y,yaw}=scene.start;
  return title+" · "+commands.length+" 步 · 长宽高 "+[length,width,height].map(fixed).join(" × ")+
    " m · 起点 ("+fixed(x)+", "+fixed(y)+") m / "+fixed(yaw*degrees)+"° · "+scene.obstacles.length+" 个障碍物";
}
export function serialize(run, type) {
  if (type==="json") return JSON.stringify(run,null,2);
  if (type==="csv") return "\ufeff"+[Object.keys(columns),...run.rows.map(r=>Object.keys(columns).map(k=>r[k]))]
    .map(row=>row.join(",")).join("\r\n")+"\r\n";
  return ["四型底盘同场对比",description(run),caveat,method,"",...run.rows.map(r=>
    cells(r).map((v,i)=>Object.values(columns)[i]+" "+v).join("  ")),
    "", "各车型轮位 (x m, y m, 滚动角 rad)",...run.input.vehicles.map(p=>names[p.drive]+" "+
      p.wheels.map(w=>"("+[w.x,w.y,w.angle].map(fixed).join(", ")+")").join(" "))].join("\n");
}

function viewport(run) {
  let left=Infinity, right=-Infinity, low=Infinity, high=-Infinity;
  function include({x,y},r) {
    left=Math.min(left,x-r); right=Math.max(right,x+r);
    low=Math.min(low,y-r); high=Math.max(high,y+r);
  }
  const {length,width}=run.input.vehicles[0];
  for (const ob of run.input.scene.obstacles) {
    const c=Math.abs(Math.cos(ob.yaw)),s=Math.abs(Math.sin(ob.yaw));
    const dx=(ob.length*c+ob.width*s)/2, dy=(ob.length*s+ob.width*c)/2;
    include({x:ob.x-dx,y:ob.y-dy},0);
    include({x:ob.x+dx,y:ob.y+dy},0);
  }
  for (const frame of run.frames) for (const p of frame) include(p,Math.hypot(length,width)*.6);
  return {x:(left+right)/2,y:(low+high)/2,w:right-left,h:high-low};
}

function paint(canvas,run,view,i,index) {
  const {clientWidth:w,clientHeight:h}=canvas;
  if (!w || !h) return;
  const scale=Math.min(w/view.w,h/view.h)*.93, dpr=window.devicePixelRatio||1;
  canvas.width=Math.round(w*dpr); canvas.height=Math.round(h*dpr);
  const g=canvas.getContext("2d"), pose=run.frames[index][i], vehicle=run.input.vehicles[i];
  g.scale(dpr,dpr);
  g.translate(w/2,h/2);
  g.scale(scale,-scale);
  g.translate(-view.x,-view.y);
  const box=({x,y,yaw},l,b,color)=>{
    g.save(); g.translate(x,y); g.rotate(yaw);
    g.fillStyle=color; g.fillRect(-l/2,-b/2,l,b); g.restore();
  };
  for (const o of run.input.scene.obstacles) box(o,o.length,o.width,"#95a5b6");
  box(run.input.scene.start,vehicle.length,vehicle.width,"#0c837632");
  g.beginPath();
  for (let j=0;j<=index;j++) {
    const p=run.frames[j][i];
    g.lineTo(p.x,p.y);
  }
  g.lineWidth=3/scale; g.strokeStyle="#00ad9e"; g.stroke();
  box(pose,vehicle.length,vehicle.width,pose.collision?"#d94a23":"#087e73");
  g.translate(pose.x,pose.y); g.rotate(pose.yaw);
  for(const w of vehicle.casters||[])box({x:w.x-.024,y:w.y,yaw:0},.096,.03,"#ae722f");
  for (const [j,wheel] of vehicle.wheels.entries()) {
    box({...wheel,yaw:wheel.angle+(pose.steer?.[j]??0)},vehicle.wheel_radius*2,vehicle.wheel_width,"#132e46");
  }
  g.scale(vehicle.length,vehicle.width);
  g.fillStyle="white"; g.beginPath(); g.moveTo(.31,0); g.lineTo(-.1,.19); g.lineTo(-.1,-.19); g.fill();
}

function download(run,type) {
  const mime={csv:"text/csv",json:"application/json",txt:"text/plain"}[type];
  const link=document.createElement("a");
  link.href=URL.createObjectURL(new Blob([serialize(run,type)],{type:mime+";charset=utf-8"}));
  link.download="四型对比-"+run.title+"."+type;
  link.click();
  setTimeout(()=>URL.revokeObjectURL(link.href),30000);
}

export function mount(root,ctx) {
  const ui=root.shadowRoot || root.attachShadow({mode:"open"});
  ui.innerHTML=`
    <style>
      :host{color:#163451;font:14px/1.55 system-ui,sans-serif;--green:#08786e}
      *{box-sizing:border-box}section{background:#f3f6f9;padding:12px;border-radius:14px}
      header,.bar{display:flex;align-items:center;gap:8px;flex-wrap:wrap}
      header{justify-content:space-between}h3,p{margin:0}h3{font-size:17px}
      p,small{color:#506479;font-size:13px}p,.bar{margin:9px 0}
      button,select{border:1px solid #cbd8e2;border-radius:7px;background:white;
        padding:7px 10px;color:inherit;font:inherit;cursor:pointer}
      button:hover:enabled{border-color:var(--green);color:var(--green);background:#ecfffb}
      button:disabled,select:disabled{opacity:.5;cursor:default}
      #start{background:var(--green);color:white}
      .grid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:8px}
      article,.report{background:white;border:1px solid #dbe4ea;border-radius:10px;padding:10px}
      canvas{display:block;width:100%;height:clamp(130px,20vh,230px);margin-top:6px;
        background:#f4f8fb;border-radius:6px}
      .warn{color:#b03714}input{flex:1;min-width:60px;accent-color:var(--green)}
      output{font-variant-numeric:tabular-nums}.scroll{overflow:auto}
      table{border-collapse:collapse;white-space:nowrap;width:100%;font-size:13px;text-align:right}
      th,td{padding:7px;border-bottom:1px solid #e7edf2}th:first-child,td:first-child{text-align:left}
      th{color:#526881;font-weight:500}td{font-variant-numeric:tabular-nums}
    </style>
    <section>
      <header><h3>四型同场对比</h3><small id="history"></small></header>
      <div class="bar">
        <button id="save">保存驾驶录制</button>
        <select aria-label="测试指令" id="source">
          <option value="mixed">前进 · 横移 · 旋转 · 前进</option>
          <option value="straight">直行制动</option><option value="lateral">纯横移</option>
          <option value="saved" disabled>已录驾驶</option>
        </select>
        <button id="start">运行并回放</button><button id="cancel" disabled>取消计算</button>
      </div>
      <p>驾驶自动记录指令。保存时锁定当前场景、起点与参数，刷新页面后清除。预设使用运行时配置。四车共用车身尺寸与轮径、轮宽，当前车型沿用已设轮位，其余按各自已选模式校验，未编辑车型智能联动。差速为基准时，其余车型沿用默认横移限速。</p>
      <p id="status" role="status">选择测试后运行，四幅图共用时间轴与比例尺。</p>
      <div class="grid">${drives.map(d=>`<article><header><strong>${names[d]}</strong><small>待运行</small></header><canvas aria-label="${names[d]}轨迹"></canvas></article>`).join("")}</div>
      <div class="bar">
        <button id="play" disabled>播放</button>
        <input id="seek" disabled aria-label="同步回放步数" type="range" min="0" max="0" value="0">
        <output>0.000 s</output>
        <select id="speed" aria-label="播放倍速"><option value=".5">0.5×</option><option value="1" selected>1×</option><option value="2">2×</option><option value="4">4×</option></select>
      </div>
      <p id="command"></p>
      <div class="report">
        <header><strong>全程报告</strong><div class="bar">
          <button data-type="csv" disabled>CSV</button><button data-type="json" disabled>JSON</button>
          <button data-type="txt" disabled>下载报告</button>
        </div></header>
        <p id="summary"></p>
        <div class="scroll"><table><thead><tr>${Object.values(columns).map(c=>"<th>"+c+"</th>").join("")}</tr></thead><tbody></tbody></table></div>
        <p>${method}</p><small class="warn">${caveat}</small>
      </div>
    </section>`;
  const $=s=>ui.querySelector(s), all=s=>Array.from(ui.querySelectorAll(s));
  const source=$("#source"), save=$("#save"), start=$("#start"), cancel=$("#cancel");
  const seek=$("#seek"), play=$("#play"), status=$("#status"), panels=all("article");
  let saved, run, view, raf, busy=false, generation=0, previewParams, previewScene;
  let checked,revision=0;
  function preview({scene}) {
    if(!checked)return;
    const input={vehicles:drives.map(d=>checked[d]),scene};
    const initial={input,frames:[drives.map(()=>scene.start)]};
    const bounds=viewport(initial);
    panels.forEach((panel,i)=>paint(panel.querySelector("canvas"),initial,bounds,i,0));
  }
  async function refresh({params,scene}) {
    const id=++revision;
    previewParams=params;
    previewScene=scene;
    generation++;
    run=null; checked=null; busy=false; pause();
    start.disabled=save.disabled=cancel.disabled=play.disabled=seek.disabled=true;
    source.disabled=false;
    for(const button of all("[data-type]"))button.disabled=true;
    $("tbody").innerHTML=$("#summary").textContent=$("#command").textContent="";
    $("output").textContent="0.000 s";seek.value=0;
    for(const panel of panels){
      const canvas=panel.querySelector("canvas");
      canvas.width=canvas.width;
      panel.querySelector("small").textContent="待运行";
    }
    message("正在校验四车轮位…");
    try {
      const candidates={...ctx.presets,...ctx.cars};
      const entries=await Promise.all(drives.map(async d=>{
        try{return [d,await ctx.validate(variant(params,d,candidates))]}
        catch(e){throw Error(names[d]+" · "+e.message)}
      }));
      if(id!==revision)return;
      checked=Object.fromEntries(entries);
      start.disabled=false;
      save.disabled=!ctx.get().history.length;
      preview({scene});
      message("四车校验通过 · 当前配置已更新");
    } catch(e){if(id===revision)message("对比不可用 · "+e.message,true)}
  }
  function update({history,params,scene,pending}) {
    $("#history").textContent="当前驾驶记录 · "+history.length+" 步";
    save.disabled=busy || !history.length || !checked;
    if(pending){
      generation++; revision++; pause(); previewParams=null;
      return;
    }
    if(params!==previewParams || scene!==previewScene)refresh({params,scene});
  }
  const unsubscribe=ctx.subscribe(update);
  update(ctx.get());
  function message(s,error=false) {
    status.textContent=s;
    status.classList.toggle("warn",error);
  }
  save.onclick=()=>{
    const current=ctx.get();
    try {
      saved=snapshot(current,current.history,"驾驶录制",checked);
      const option=$("option[value=saved]");
      option.disabled=false;
      option.textContent="驾驶录制 · "+saved.commands.length+" 步";
      source.value="saved";
      message("已保存。点击运行并回放，从录制起点重新计算。");
    } catch(e) {message(e.message,true)}
  };
  function show(n) {
    if (!run) return;
    seek.value=n;
    $("output").textContent=fixed(run.frames[n][0].t)+" s";
    const cmd=run.input.commands[n-1]?.cmd;
    $("#command").textContent=!cmd?"起点 · 静止":cmd.stop?"急停":
      "原始指令 · 纵向 "+fixed(cmd.vx)+" m/s · 横向 "+fixed(cmd.vy)+" m/s · 偏航 "+fixed(cmd.wz)+" rad/s"+
      (cmd.vy!==0?" · 差速忽略横移":"");
    panels.forEach((panel,i)=>{
      const p=run.frames[n][i], label=panel.querySelector("small");
      label.textContent=(p.collision?"碰撞 · ":"净距 ")+fixed(p.clearance)+(p.clearance==null?"":" m");
      label.classList.toggle("warn",p.collision);
      paint(panel.querySelector("canvas"),run,view,i,n);
    });
  }
  function pause() {
    cancelAnimationFrame(raf); raf=null;
    play.textContent=run && seek.value===seek.max?"重播":"播放";
  }
  function resume() {
    if (seek.value===seek.max) show(0);
    let last=performance.now(), t=run.frames[+seek.value][0].t;
    function tick(now) {
      t+=Math.max(0,now-last)*Number($("#speed").value)/1000;
      last=now;
      let n=+seek.value;
      while (n+1<run.frames.length && run.frames[n+1][0].t<=t) n++;
      if (n!==+seek.value) show(n);
      if (n===run.frames.length-1) pause();
      else raf=requestAnimationFrame(tick);
    }
    play.textContent="暂停"; raf=requestAnimationFrame(tick);
  }
  play.onclick=()=>raf?pause():resume();
  seek.oninput=()=>{pause();show(+seek.value)};
  function lock(value) {
    busy=start.disabled=source.disabled=value;
    cancel.disabled=!value;
    play.disabled=seek.disabled=value || !run;
    for (const button of all("[data-type]")) button.disabled=value || !run;
    update(ctx.get());
  }
  cancel.onclick=()=>{
    generation++;
    lock(false);
    message(run?"计算已取消，保留上次结果。":"计算已取消。");
  };
  start.onclick=async()=>{
    const id=++generation;
    pause(); lock(true);
    try {
      const input=source.value==="saved"?saved:snapshot(ctx.get(),preset(source.value),source.selectedOptions[0].textContent,checked);
      message("正在检查起点…");
      const result=await simulate(input,p=>ctx.step(p),n=>{
        if (n%10===0) message("同步计算 "+n+" / "+input.commands.length+" 步…");
      },()=>id!==generation);
      if (!result) return;
      run=result;
      view=viewport(run);
      seek.max=run.frames.length-1;
      $("#summary").textContent=description(run);
      $("tbody").innerHTML=run.rows.map(r=>'<tr class="'+(r.collision?'warn':'')+'">'+
        cells(r).map(v=>"<td>"+v+"</td>").join("")+"</tr>").join("");
      message("同一时刻 · 浅绿为起点，灰色为障碍，箭头指向车头。报告展示完整回放结果。");
      show(0); resume();
    } catch(e) {
      if (id===generation) message(e.message+(run?"。保留上次结果。":""),true);
    } finally {if (id===generation) lock(false)}
  };
  for (const button of all("[data-type]")) button.onclick=()=>download(run,button.dataset.type);
  const observer=new ResizeObserver(()=>run?show(+seek.value):preview(ctx.get()));
  observer.observe(panels[0].querySelector("canvas"));
  return ()=>{generation++;pause();observer.disconnect();unsubscribe()};
}
