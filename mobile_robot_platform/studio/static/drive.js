import {makeScene, sceneNames, drawScene} from './drive/scene.js';
export {makeScene, sceneNames, drawScene};
// makeScene(key, aisleMetres=1.2) returns a new editable scene.
// drawScene(canvas, {params, scene, state, trail:[{x,y}], selected}) fits world coordinates.
import {controls,panel} from './drive/panel.js';

const degrees=180/Math.PI;
const zero={vx:0,vy:0,wz:0};
const statusText={steering:'正在转舵',limited:'加减速 / 限速',braking:'换向制动',lateral_blocked:'差速底盘无法横移'};
const fixed=n=>n==null?'—':n.toFixed(2);

export function mount(root,ctx) {
  root.innerHTML=panel;
  const $=s=>root.querySelector(s), all=s=>[...root.querySelectorAll(s)];
  const canvas=$('canvas'), details=$('details'), kind=$('[data-kind]'), aisle=$('.aisle');
  const target=$('[data-target]'), play=$('[data-play]'), keys=new Set();
  const controller=new AbortController();
  const on=(el,type,fn)=>el.addEventListener(type,fn,{signal:controller.signal});
  const initial=ctx.get();
  if (!initial.state && !initial.scene.obstacles.length &&
      !Object.values(initial.scene.start).some(Boolean)) ctx.set({scene:makeScene()});
  else kind.value='custom';
  if (document.querySelector('.telemetry')) $('.drv').classList.add('has-readings');
  let snap=ctx.get(), trail=[], projection, epoch=0, timer, playing=false, stopping=false, message='';
  function draw() {
    projection=drawScene(canvas,{...snap,trail,selected:details.open?+target.value:-1});
  }
  function render() {
    const {params:p,state:s}=snap;
    const hit=s?.collision;
    const label=hit?`碰撞 · 障碍 ${s.nearest+1} · 请复位`:
      message || (playing?statusText[s?.status]||'驾驶中':s?.t?'已暂停':'待命');
    const badge=$('.badge');
    if (badge.textContent!==label) badge.textContent=label;
    badge.classList.toggle('warn',!!(hit||message||label===statusText.lateral_blocked));
    play.textContent=playing?'Ⅱ 暂停':'▶ 播放';
    play.disabled=!!hit;
    $('.clock').textContent=fixed(s?.t||0)+' s';
    $('.hint').textContent='按住按键或屏幕按钮驾驶，松开减速。'+
      (p.drive==='diff'?'差速底盘不支持 A / D 横移。':'可同时平移和转向。');
    for(const el of all('[data-key]')) el.classList.toggle('on',keys.has(el.dataset.key));
    const pose=s||snap.scene.start;
    $('.metrics').innerHTML=[
      ['净距 mm',s?.clearance==null?'—':Math.round(s.clearance*1000)],
      ['X / m',fixed(pose.x)],['Y / m',fixed(pose.y)],['航向 °',fixed(pose.yaw*degrees)],
      ['合速 m/s',fixed(Math.hypot(s?.vx||0,s?.vy||0))]
    ].map(([name,value])=>`<div><small>${name}</small><b>${value}</b></div>`).join('');
    $('.wheels').innerHTML='<small>轮速 rad/s · 舵角 °</small>'+p.wheels.map((_,i)=>{
      const w=s?.wheels[i];
      return `<span>${i+1}　${fixed(w?.speed||0)} · ${Math.round((w?.steer||0)*degrees)}°</span>`;
    }).join('');
    draw();
  }
  function cancel() {
    epoch++; clearTimeout(timer); keys.clear(); playing=false; stopping=false; message='';
  }
  async function advance(dt,stop=false) {
    const id=epoch, before=snap, {params,scene,state,history}=before;
    const axis=(a,b)=>Number(keys.has(a))-Number(keys.has(b));
    const cmd=stop?{...zero,stop:true}:{
      vx:axis('w','s')*params.max_vx, vy:axis('a','d')*(params.max_vy||.5),
      wz:axis('q','e')*params.max_wz
    };
    const start=performance.now();
    try {
      const next=await ctx.step({params,scene,state,cmd,dt});
      if (id!==epoch || before!==snap) return;
      stopping=false;
      if (next.collision) cancel();
      if (dt && (!state || state.x!==next.x || state.y!==next.y)) trail.push({x:next.x,y:next.y});
      ctx.set({state:next,history:dt?[...history,{cmd,dt}]:history});
      if (playing && id===epoch)
        timer=setTimeout(()=>advance(.05),Math.max(0,50-(performance.now()-start)));
    } catch(error) {
      if (id!==epoch) return;
      cancel(); message=error.message; render();
    }
  }
  function start() {
    if (snap.pending || playing || stopping || snap.state?.collision) return;
    epoch++; playing=true; message=''; render(); advance(.05);
  }
  function halt() {
    if (stopping) return;
    const moving=playing||snap.state?.wheels.some(w=>w.speed);
    if (!moving) return;
    cancel(); render();
    stopping=true; advance(.05,true);
  }
  function reset(scene=snap.scene) {
    ctx.set({scene,state:null,history:[]});
  }
  function editor(index) {
    const {obstacles,start}=snap.scene;
    target.innerHTML='<option value="-1">起点</option>'+obstacles.map((_,i)=>
      `<option value="${i}">障碍 ${i+1}</option>`).join('');
    const obj=obstacles[index]||start;
    target.value=obj===start?'-1':String(index);
    $('[data-delete]').disabled=obj===start;
    $('[data-add]').disabled=obstacles.length>=128;
    aisle.disabled=kind.value==='custom';
    for(const input of all('[data-field]')) {
      const k=input.dataset.field;
      input.parentElement.hidden=!(k in obj);
      if(k in obj) input.value=Number((obj[k]*(k==='yaw'?degrees:1)).toFixed(6));
    }
    draw();
  }
  function custom(fn,index) {
    const scene=structuredClone(snap.scene);
    fn(scene); kind.value='custom'; reset(scene); editor(index);
  }
  function preset() {
    if (!aisle.checkValidity()||!aisle.value) aisle.value=1.2;
    reset(makeScene(kind.value,+aisle.value)); editor(-1);
  }
  on(kind,'change',preset); on(aisle,'change',preset);
  on(details,'toggle',draw);
  on(target,'change',()=>editor(+target.value));
  on($('[data-add]'),'click',()=>{
    details.open=true;
    custom(s=>s.obstacles.push({x:s.start.x+1.2,y:s.start.y,length:.4,width:.6,yaw:0}),
      snap.scene.obstacles.length);
  });
  on($('[data-delete]'),'click',()=>custom(s=>s.obstacles.splice(+target.value,1),-1));
  for(const input of all('[data-field]')) on(input,'change',()=>{
    if (!input.reportValidity()) return;
    const k=input.dataset.field, i=+target.value;
    custom(s=>{(s.obstacles[i]||s.start)[k]=+input.value/(k==='yaw'?degrees:1)},i);
  });
  on(canvas,'click',e=>{
    const pt=projection?.world(e.offsetX,e.offsetY);
    if (!pt) return;
    const index=snap.scene.obstacles.findIndex(o=>{
      const x=pt.x-o.x,y=pt.y-o.y,c=Math.cos(o.yaw),s=Math.sin(o.yaw);
      return Math.abs(c*x+s*y)<=o.length/2 && Math.abs(c*y-s*x)<=o.width/2;
    });
    if (index>=0) { details.open=true; editor(index); }
  });
  on(play,'click',()=>{if (playing) {cancel();render()} else start()});
  on($('[data-stop]'),'click',halt);
  on($('[data-reset]'),'click',()=>reset());
  function press(key) {
    if(stopping||snap.state?.collision) return;
    keys.add(key); start(); render();
  }
  for(const el of all('[data-key]')) {
    on(el,'pointerdown',e=>{
      if(e.button!==0) return;
      el.setPointerCapture(e.pointerId); press(el.dataset.key);
    });
    on(el,'lostpointercapture',()=>keys.delete(el.dataset.key));
  }
  const editing=e=>e.composedPath().some(el=>el.isContentEditable||el.matches?.('input,select,textarea'));
  on(window,'keydown',e=>{
    if(e.metaKey||e.ctrlKey||e.altKey||editing(e)||e.isComposing) return;
    const k=e.key.toLowerCase();
    if(!(k in controls)&&k!==' '&&k!=='r') return;
    e.preventDefault();
    if(e.repeat) return;
    if(k===' ') halt(); else if(k==='r') reset(); else press(k);
  });
  on(window,'keyup',e=>keys.delete(e.key.toLowerCase()));
  on(window,'blur',halt);
  on(document,'visibilitychange',()=>{if(document.hidden) halt()});
  on(document,'focusin',e=>{if(editing(e)&&playing) halt()});
  function initialize() {
    cancel(); trail=[]; editor(-1); render(); advance(0);
  }
  const unsubscribe=ctx.subscribe(next=>{
    const changed=next.params!==snap.params||next.scene!==snap.scene||!next.state;
    snap=next;
    if(next.pending) {cancel();render()} else if(changed) initialize(); else render();
  });
  const observer=new ResizeObserver(draw); observer.observe(canvas);
  if(snap.state) {editor(-1);render()} else initialize();
  return ()=>{cancel();observer.disconnect();controller.abort();unsubscribe()};
}
