async function request(path, payload) {
  const response = await fetch('/api/' + path, payload === undefined ? {} : {
    method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(payload)
  });
  if (!response.ok) throw new Error((await response.json()).error || '本地服务请求失败');
  return path === 'usd' ? response.blob() : response.json();
}

export function createContext(presets) {
  const listeners = new Set();
  let snapshot = {params: presets.diff, scene: {start: {x:0, y:0, yaw:0}, obstacles:[]},
                  state: null, history: []};
  return {
    presets,
    get: () => snapshot,
    set(patch) {
      snapshot = {...snapshot, ...patch};
      for (const fn of listeners) {
        try { fn(snapshot); } catch (error) { console.error(error); }
      }
    },
    subscribe(fn) { listeners.add(fn); return () => listeners.delete(fn); },
    step: payload => request('step', payload)
  };
}

const el = id => document.getElementById(id);
const names = {diff:'左右差速', mecanum:'麦克纳姆', omni4:'四轮全向', dual_steer:'双舵轮'};
const positions = {diff:['左','右'], mecanum:['左前','右前','左后','右后'],
                   omni4:['左前','右前','左后','右后'], dual_steer:['舵轮 1','舵轮 2']};
const degrees = 180 / Math.PI;
const rounded = value => Number(value.toFixed(6));

function message(target, text, warning = false) {
  const node = el(target);
  node.hidden = !text;
  node.textContent = text;
  node.classList.toggle('warning', warning);
}

function download(blob, name) {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 30000);
}

function presetIcon(p) {
  const wheels = p.wheels.map(({x,y,angle}) =>
    `<rect transform="translate(${15+x*36} ${11-y*36}) rotate(${-angle*degrees})" x="-4" y="-1.8" width="8" height="3.6" rx="1" fill="currentColor"/>`);
  return `<svg width="30" height="22" viewBox="0 0 30 22" aria-hidden="true">
    <rect x="2" y="2" width="26" height="18" rx="4" fill="currentColor" opacity=".13"/>
    <path d="M13 8l5 3-5 3z" fill="currentColor"/>${wheels.join('')}</svg>`;
}

function editor(ctx) {
  const form = el('editor');
  const cars = {}, manual = {};
  ctx.cars = cars;
  ctx.validate = p => request('validate',p);
  let version = 0, timer;
  function summary(p) {
    const base=ctx.presets[p.drive], mm=n=>rounded(n*1000);
    const dims=v=>[v.length,v.width,v.height].map(mm).join(' × ');
    const point=w=>[w.x,w.y].map(mm).join(', ');
    const row=(label,a,b)=>`<tr><td>${label}</td><td>${a}</td><td>→</td><td>${b}</td></tr>`;
    const label=p.drive==='dual_steer'?['左前','右后']:positions[p.drive];
    const caster=p.drive==='diff'?positions.omni4:['右前','左后'];
    el('changes').innerHTML='<b>基准 → 当前 · mm</b><div>'+dims(base)+' → '+dims(p)+'</div><table>'+
      (p.track?row('轮距',mm(base.track),mm(p.track)):'')+
      (p.wheelbase?row('轴距',mm(base.wheelbase),mm(p.wheelbase)):'')+
      row('轮径 × 宽','160 × 50',mm(p.wheel_radius*2)+' × '+mm(p.wheel_width))+
      p.wheels.map((w,i)=>row(label[i],point(base.wheels[i]),point(w))).join('')+
      p.casters.map((w,i)=>row(caster[i]+'脚轮',point(base.casters[i]),point(w))).join('')+
      '</table>轮向 '+p.wheels.map(w=>rounded(w.angle*degrees)+'°').join(' / ')+
      '<br>支撑 '+(p.wheels.length+p.casters.length)+' 点 · 名义接地，包住车心'+
      (p.flatDeck?'<br>改装采用平底安装板，省去下凸筋和滑块':'');
  }
  function pending(flag) {
    el('usd').disabled = el('save').disabled = flag;
    el('revert').hidden=!flag;
    for(const b of document.querySelectorAll('#presets button,#modes button')) b.disabled=flag;
    document.querySelector('.workspace').inert=flag;
    if(ctx.get().pending!==flag) ctx.set({pending:flag});
  }
  function apply(p) {
    version++;
    clearTimeout(timer);
    cars[p.drive]=p;
    if(p.mode==='custom') manual[p.drive]=p;
    summary(p);
    pending(false);
    message('feedback', {auto:'按基准边距重排 · 轮径和轮宽独立',fixed:'锁定切入时的驱动轮及脚轮坐标',custom:'按车型记忆人工轮位 · 差速轮向固定为 0°'}[p.mode]);
    ctx.set({params:p, state:null, history:[]});
  }
  function render(p) {
    message('notice', '');
    for (const b of el('modes').children) b.setAttribute('aria-pressed',b.dataset.mode===p.mode);
    for (const button of el('presets').children)
      button.setAttribute('aria-pressed', button.dataset.drive === p.drive);
    const field = (key, label, unit='mm', factor=1000, step=1) => {
      const [index, axis] = key.split('.');
      const value = axis ? (index.startsWith('c')?p.casters[index.slice(1)]:p.wheels[index])[axis] : p[key];
      return `<label class="field">${label}<div><input type="number" required name="${key}"
        step="${step}" data-factor="${factor}" value="${rounded(value*factor)}"><small>${unit}</small></div></label>`;
    };
    const group = (name, fields, extra='') =>
      `<section class="group"><h3>${name}</h3><div class="fields ${extra}">${fields}</div></section>`;
    const layout = p.drive === 'dual_steer' ?
      p.wheels.map((_,i)=>field(i+'.x', '舵轮 '+(i+1)+' · X')+field(i+'.y', '舵轮 '+(i+1)+' · Y')).join('') :
      field('track', '轮距')+(p.wheelbase == null ? '' : field('wheelbase', '轴距'));
    const angles=p.drive==='diff'?'':p.wheels.map((_,i)=>field(i+'.angle',positions[p.drive][i]+'轮向','°',degrees)).join('');
    const swivel=p.casters.map((_,i)=>{
      const label=(p.drive==='diff'?positions.omni4:['右前','左后'])[i]+'脚轮';
      return field('c'+i+'.x',label+' X')+field('c'+i+'.y',label+' Y');
    }).join('');
    form.innerHTML = group('整车包络', field('length','长')+field('width','宽')+field('height','高'),'triple')+
      group('轮组几何', field('wheel_radius','轮径','mm',2000)+field('wheel_width','轮宽'))+
      (p.mode==='custom'?group('人工轮位 · X 向前，Y 向左',layout+angles+swivel):'')+
      '<section id="changes"></section><details><summary>校验范围与限制</summary>检查轮组及支架外廓、回转包围盒、名义支撑和运动学。脚轮坐标为回转中心。保守包围盒可能误拒，未验内部配合、载荷或防倾覆。驾驶与 USD 使用整车盒。正交轮须两两成组垂直，麦轮手性固定，滚子角随轮径宽比变化。保存仅含当前车型及其人工备份。</details>'+
      group('运动上限', field('max_vx','纵向速度','m/s',1,.05)+
        (p.drive === 'diff' ? '' : field('max_vy','横向速度','m/s',1,.05))+
        field('max_wz','偏航角速度','°/s',degrees)+field('max_wheel_speed','驱动轮转速','rad/s',1,.5));
    apply(p);
  }
  for (const [key,label] of Object.entries(names)) {
    const button = document.createElement('button');
    button.dataset.drive = key;
    button.innerHTML = presetIcon(ctx.presets[key])+label;
    button.onclick = () => render(cars[key] || ctx.presets[key]);
    el('presets').append(button);
  }
  el('revert').onclick=()=>render(ctx.get().params);
  el('reset').onclick = () => {
    const key=ctx.get().params.drive;
    delete manual[key];
    render(ctx.presets[key]);
  };
  for(const b of el('modes').children) b.onclick=async()=>{
    const now=ctx.get().params, mode=b.dataset.mode;
    if(now.mode===mode)return;
    const p={...now,mode}, prior=manual[p.drive];
    if(mode==='custom' && prior) {
      for(const k of ['track','wheelbase','wheels','casters','wheel_radius','wheel_width'])p[k]=prior[k];
    }
    const token=++version;
    pending(true);
    try {
      const checked=await ctx.validate(p);
      if(token===version)render(checked);
    } catch(e) {
      if(token!==version)return;
      pending(false);
      message('feedback','无法切换，原参数已保留。'+e.message+(prior?'。可先恢复外廓 '+[prior.length,prior.width].map(n=>rounded(n*1000)).join(' × '):''),true);
    }
  };
  form.onsubmit = event => event.preventDefault();
  form.oninput = () => {
    const token = ++version;
    clearTimeout(timer);
    pending(true);
    message('notice', '');
    message('feedback', '正在校验…');
    timer = setTimeout(async () => {
      try {
        const p = structuredClone(ctx.get().params);
        for (const input of form.elements) {
          if(input.value===input.defaultValue && !input.dataset.edited)continue;
          input.dataset.edited='1';
          const value = input.valueAsNumber / Number(input.dataset.factor);
          if (!Number.isFinite(value)) throw Error('请完整填写数值');
          const [key,axis] = input.name.split('.');
          if (axis) (key.startsWith('c')?p.casters[key.slice(1)]:p.wheels[key])[axis] = value;
          else p[key] = value;
        }
        if (p.mode==='custom' && p.drive !== 'dual_steer') {
          for (const w of p.wheels) {
            w.x = Math.sign(w.x)*p.wheelbase/2;
            w.y = Math.sign(w.y)*p.track/2;
          }
        }
        const checked = await request('validate', p);
        if (token === version) apply(checked);
      } catch (error) {
        if (token === version) message('feedback', error.message+'。视图保留上次有效参数。', true);
      }
    }, 140);
  };
  el('save').onclick = () => {
    const p = ctx.get().params;
    download(new Blob([JSON.stringify({...p,manualBackup:manual[p.drive]},null,2)],{type:'application/json'}), p.drive+'.json');
  };
  el('load').onclick = () => el('file').click();
  el('file').onchange = async event => {
    const file = event.target.files[0];
    if (!file) return;
    event.target.value = '';
    const token = version;
    try {
      if (file.size > 131072) throw Error('配置文件超过 128 KiB');
      const {manualBackup,...raw}=JSON.parse(await file.text());
      const p=await request('load',raw);
      const backup=manualBackup?await request('load',manualBackup):null;
      if(backup && (backup.mode!=='custom'||backup.drive!==p.drive))throw Error('人工备份与车型不匹配');
      if(token===version){
        if(backup)manual[p.drive]=backup;
        else delete manual[p.drive];
        render(p);
        message('notice',raw.mode?'已载入 '+names[p.drive]:'旧配置已按固定轮位导入，保留原脚轮中心。');
      }
    } catch (error) { message('notice','载入失败 · '+error.message,true); }
  };
  el('usd').onclick = async () => {
    const p = ctx.get().params;
    try {
      message('notice','正在生成 USD…');
      download(await request('usd',p),p.drive+'.usda');
      message('notice','');
    } catch (error) { message('notice',error.message,true); }
  };
  render(ctx.presets.diff);
}

function telemetry({params:p,scene,state:s,history}) {
  const pose = s || scene.start;
  el('spec').textContent = names[p.drive]+' · '+[p.length,p.width,p.height].map(v=>rounded(v*1000)).join(' × ')+' mm';
  const near = s?.clearance != null && s.clearance < .05;
  message('mode',s?.collision?'碰撞':near?'净距偏小':s?.t?'已采样':'待命',near || s?.collision);
  el('clearance').textContent = s?.clearance == null ? '—' : (s.clearance*1000).toFixed(1);
  el('gapHint').textContent = !s?'等待采样':s.collision?'已接触障碍物':near?'净距低于 50 mm':s.clearance == null?'无净距数据':'车体至障碍物';
  el('clearance').parentElement.classList.toggle('warning', Boolean(near || s?.collision));
  const section = (title,rows)=>`<section class="group"><h3>${title}</h3>${rows.map(([label,value,digits=3])=>
    `<div class="metric"><span>${label}</span><b>${value.toFixed(digits)}</b></div>`).join('')}</section>`;
  el('readings').innerHTML = section('平面位姿', [['X · m',pose.x],['Y · m',pose.y],['航向 · °',pose.yaw*degrees,1]])+
    section('实际运动',[['纵向 · m/s',s?.vx||0],['横向 · m/s',s?.vy||0],['偏航 · °/s',(s?.wz||0)*degrees,1],
      ['时间 · s',s?.t||0,2],['记录 · 步',history.length,0]]);
  el('wheelData').innerHTML = positions[p.drive].map((name,i)=>{
    const w = s?.wheels[i], speed = w?.speed || 0;
    const steer = p.drive==='dual_steer' ? ' · '+((w?.steer||0)*degrees).toFixed(1)+'°' : '';
    return `<div class="wheelTitle"><span>${name}</span><b>${speed.toFixed(2)} rad/s${steer}</b></div>
      <div class="wheelTrack"><i style="width:${Math.min(100,Math.abs(speed)*100/p.max_wheel_speed)}%"></i></div>`;
  }).join('');
}

async function start() {
  const ctx = createContext(await request('new'));
  ctx.subscribe(telemetry);
  editor(ctx);
  const mounted = new Set();
  async function show(id) {
    if (mounted.has(id)) return;
    mounted.add(id);
    try {
      const module = await import('./'+id+'.js');
      await module.mount(el(id),ctx);
    } catch (error) {
      mounted.delete(id);
      message(id,'模块加载失败 · '+error.message,true);
      console.error(error);
    }
  }
  for (const button of document.querySelectorAll('[data-view]')) {
    button.onclick = () => {
      for (const tab of button.parentElement.children) {
        tab.setAttribute('aria-pressed',tab===button);
        el(tab.dataset.view).hidden = tab!==button;
      }
      show(button.dataset.view);
    };
  }
  await Promise.all([show('drive'), show('model3d')]);
}

if (typeof document !== 'undefined') start().catch(error=>message('notice','启动失败 · '+error.message,true));
