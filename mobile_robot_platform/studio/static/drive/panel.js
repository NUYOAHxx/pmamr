import {sceneNames} from './scene.js';

export const controls = {q:'左转',w:'前进',e:'右转',a:'左移',s:'倒退',d:'右移'};

export const panel = `
<style>
.drv [hidden]{display:none!important}
@media(min-width:1151px){.drv.has-readings :is(.metrics,.wheels){display:none}}
.drv{color:#19354e;font:13px/1.45 system-ui;font-variant-numeric:tabular-nums;display:grid;gap:12px;container-type:inline-size;min-width:0}
.drv *{box-sizing:border-box}
.drv .drv-row{display:flex;flex-wrap:wrap;gap:7px;align-items:center}
.drv strong{font-size:16px;margin-right:auto}
.drv :is(button,select,input){border-radius:7px;border:1px solid #d4e1e8;background:white;color:inherit;padding:6px 9px;font:inherit;min-width:0;height:33px}
.drv button{cursor:pointer;touch-action:none;user-select:none}
.drv button:hover,.drv button.on{color:#006f69;border-color:#0e9689;background:#e4f8f4}
.drv button.drv-primary{background:#007e76;color:white;border-color:#007e76}
.drv button.stop{color:#c84722;background:#fff5ef;border-color:#f6c6b4}
.drv .drv-map{position:relative;border:1px solid #dbe6ed;border-radius:11px;overflow:hidden}
.drv canvas{display:block;width:100%;height:clamp(254px,46cqw,410px);cursor:crosshair}
.drv .badge{position:absolute;top:10px;left:10px;padding:4px 9px;background:#e1f6ef;color:#006c64;border-radius:6px;font-weight:600}
.drv .badge.warn{color:#b73611;background:#ffebe1}
.drv .clock{position:absolute;right:12px;top:13px;color:#567187}
.drv .metrics,.drv .drv-keys,.drv .wheels{display:grid;gap:6px;grid-template-columns:repeat(5,1fr)}
.drv .metrics div{background:#f3f7fa;padding:8px 10px;border-radius:8px}
.drv small,.drv summary,.drv label{color:#536c80;font-size:12px}
.drv b{display:block;font-size:16px;white-space:nowrap}
.drv .drv-keys{grid-template-columns:repeat(3,1fr);flex:1}
.drv .drv-keys button{height:36px;white-space:nowrap}
.drv kbd{font:600 13px system-ui;margin-right:6px}
.drv .wheels{grid-template-columns:repeat(2,1fr);flex:1;min-width:180px}
.drv .wheels small{grid-column:1/-1}
.drv .wheels span{white-space:nowrap}
.drv details{border-top:1px solid #e0e9ee;padding-top:9px}
.drv summary{cursor:pointer}
.drv .drv-editor{display:grid;gap:8px;margin-top:9px}
.drv .drv-editor label{display:grid;gap:4px;flex:1;min-width:70px}
.drv .drv-editor input{width:100%}
.drv .drv-editor select{flex:1}
.drv .aisle{width:73px}
@container(max-width:540px){.drv .metrics{grid-template-columns:repeat(3,1fr)}.drv .wheels{flex-basis:100%}}
</style>
<div class="drv">
  <div class="drv-row"><strong>二维驾驶</strong>
    <button class="drv-primary" data-play>▶ 播放</button><button class="stop" data-stop>停止 · 空格</button><button data-reset>复位 · R</button>
  </div>
  <div class="drv-row">
    <select aria-label="场景" data-kind>${Object.entries(sceneNames).map(([k,v])=>`<option value="${k}">${v}</option>`).join('')}</select>
    <label>通道宽 <input class="aisle" type="number" min=".1" max="20" step=".1" value="1.2"> m</label>
    <button data-add>＋ 矩形障碍</button>
  </div>
  <div class="drv-map">
    <canvas aria-label="场景俯视图，点击障碍物可编辑" tabindex="0"></canvas>
    <span class="badge" role="status"></span><span class="clock"></span>
  </div>
  <div class="metrics"></div>
  <div class="drv-row">
    <div class="drv-keys">${Object.entries(controls).map(([k,v])=>`<button data-key="${k}"><kbd>${k.toUpperCase()}</kbd>${v}</button>`).join('')}</div>
    <div class="wheels"></div>
  </div>
  <small class="hint"></small>
  <details><summary>编辑起点与障碍物 · 中心坐标（m），逆时针为正（°）</summary>
    <div class="drv-editor"><div class="drv-row"><select aria-label="编辑对象" data-target></select><button data-delete>删除障碍</button></div>
    <div class="drv-row">${Object.entries({x:'X',y:'Y',yaw:'角度',length:'长',width:'宽'}).map(([k,v])=>`<label>${v}<input type="number" step="any" required data-field="${k}" min="${['length','width'].includes(k) ? .001:-1000}" max="1000"></label>`).join('')}</div>
    <small>修改场景会复位车辆并清空本次驾驶记录。</small></div>
  </details>
</div>`;
