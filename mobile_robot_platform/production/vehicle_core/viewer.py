"""Standalone WebGL review sheet; no browser dependencies or network."""
import json
from .geometry import surface


def write_viewer(path,designs):
    meshes = {}
    for design in designs:
        for p in design['parts']:
            key = str((p['size'],p['cylinder'],p['corner'],p['sphere'],p['wall'],p['pattern']))
            if key not in meshes:
                vertices,faces = surface(tuple(p['size']),p['cylinder'],p['corner'],p['sphere'],p['wall'],tuple(p['pattern']),32)
                meshes[key] = (vertices,faces)
            p['key'] = key
    path.write_text(PAGE.replace('/*DATA*/',json.dumps([designs,meshes],separators=(',',':'))),encoding='utf-8')


PAGE = r'''<!DOCTYPE html><html lang="zh"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>MRP · 车辆设计评审</title><style>
*{box-sizing:border-box}body{margin:0;background:#edf1f4;color:#182b37;font:14px system-ui,sans-serif}
header,footer,nav{display:flex;align-items:center;gap:10px;flex-wrap:wrap}header,footer{padding:16px 3vw;background:#fafcfd}
header b{letter-spacing:3px;margin-right:2vw}button{font:inherit;border:1px solid #c6d2d9;border-radius:7px;background:white;color:inherit;padding:9px 14px;cursor:pointer}
button:hover,button.on{background:#153843;color:white}main{height:calc(100dvh - 154px);min-height:440px;position:relative;background:radial-gradient(ellipse at 50% 50%,#fff,#e2e9ee)}
canvas{width:100%;height:100%;display:block;position:absolute;touch-action:none;cursor:grab}canvas:active{cursor:grabbing}
section{position:absolute;left:3vw;top:6%;pointer-events:none}h1{font-size:clamp(21px,2.6vw,42px);margin:6px 0 12px}
small{font:12px monospace;letter-spacing:1px;color:#397281}section div{line-height:1.9;font-variant-numeric:tabular-nums}
aside{position:absolute;right:3vw;bottom:4%;font-size:12px;color:#456}footer span{margin-left:auto;color:#456;font-size:12px}
input{accent-color:#137c83}label{display:flex;align-items:center;gap:5px}
@media(max-width:800px){section{top:1%}main{height:65dvh}header,footer{padding:8px}button{padding:5px 7px}aside{bottom:1%}}
</style><header><b>MRP / 01</b><nav id="models"></nav></header>
<main><canvas></canvas><section><small>DESIGN REVIEW &nbsp; / &nbsp; mm</small><h1></h1><div id="info"></div></section>
<aside>拖动旋转 · 滚轮缩放 · 双击复位</aside></main>
<footer><button id="reset">轴测</button><button id="front">正视</button><button id="side">侧视</button><button id="bottom">底视</button><button id="wheel">驱动轮特写</button><button id="nextWheel">下一轮</button><button id="caster">随动轮特写</button>
<label id="yawLabel">脚轮回转<input type="range" id="yaw" min="-180" max="180" value="0"><output id="degrees">0°</output></label><label>分解<input type="range" id="spread" min="0" max="100" value="0"></label><label><input id="open" type="checkbox">去外壳</label><label><input id="drive" type="checkbox">仅看底盘</label>
<span>概念装配 · 不作加工依据</span></footer>
<script>
const [designs,meshes]=/*DATA*/;
const $=id=>document.getElementById(id),canvas=document.querySelector('canvas'),gl=canvas.getContext('webgl',{antialias:true});
if(!gl){$('info').textContent='需要启用 WebGL，请改用 GLB 查看器。';throw Error('WebGL unavailable')}
const prog=gl.createProgram();
function shader(type,code){let s=gl.createShader(type);gl.shaderSource(s,code);gl.compileShader(s);
 if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(s));gl.attachShader(prog,s)}
shader(gl.VERTEX_SHADER,`attribute vec3 p,n,c,explode;uniform vec3 right,up,eye,center;uniform vec2 scale;uniform float spread;
varying vec3 color;void main(){
 vec3 pt=p-center+explode*spread;
 gl_Position=vec4(scale*vec2(dot(pt,right),dot(pt,up)),-dot(pt,eye)/10000.,1.);
 vec3 light=normalize(vec3(.6,-.75,1.3));
 float diffuse=.60+.32*max(dot(n,light),0.)+.26*max(n.z,0.)+.12*max(n.y,0.);
 float gloss=pow(max(0.,dot(n,normalize(light+eye))),22.);
 color=c*diffuse+vec3(.18*gloss+.02);}`);
shader(gl.FRAGMENT_SHADER,`precision mediump float;varying vec3 color;void main(){gl_FragColor=vec4(color,1.);}`);
gl.linkProgram(prog);if(!gl.getProgramParameter(prog,gl.LINK_STATUS))throw Error(gl.getProgramInfoLog(prog));
gl.useProgram(prog);gl.enable(gl.DEPTH_TEST);gl.enable(gl.CULL_FACE);
let buffer=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,buffer);
['p','n','c','explode'].forEach((name,i)=>{let a=gl.getAttribLocation(prog,name);gl.enableVertexAttribArray(a);gl.vertexAttribPointer(a,3,gl.FLOAT,false,48,i*12)});
const u=name=>gl.getUniformLocation(prog,name),sub=(a,b)=>a.map((v,i)=>v-b[i]),cross=([a,b,c],[x,y,z])=>[b*z-c*y,c*x-a*z,a*y-b*x];
function rotate(v,q){const t=cross(q,v),r=cross(q,t);return v.map((x,i)=>x+2*(q[3]*t[i]+r[i]))}
let index=0,wheelIndex=0,az,el,zoom,count,center,extent,closeup=false;
function build(){
 const model=designs[index],parts=model.parts,deck=parts.find(p=>p.name==='Grip0'),frame=parts.find(p=>p.name==='Chassis');
 const [x,y,z]=frame.position,H=deck.position[2]+deck.size[2]/2,[a,b,c,d]=model.envelope,baseOnly=$('drive').checked;
 const data=[],vertices=[];
 const casters=parts.filter(p=>p.name.startsWith('Caster')&&p.name.endsWith('/Tread'));
 const tires=parts.filter(p=>p.name.endsWith('/Tire'));
 const tire=tires[wheelIndex%tires.length];
 $('nextWheel').style.display=closeup==='wheel'?'inline-block':'none';
 const prefix=closeup==='wheel'?tire.name.split('/')[0]+'/':casters.length?casters[0].name.split('/')[0]+'/':'';
 const swivel=+$('yaw').value*Math.PI/180,cs=Math.cos(swivel),sn=Math.sin(swivel);
 $('degrees').textContent=$('yaw').value+'°';
 for(const part of parts){
  const name=part.name, wheel=name.includes('/'),support=/^(Motor|Gearbox|Drive(?!r)|Spring|Axle|Crossmember)/.test(name);
  const internal=/^(Battery|Terminal|Controller|Fin[0-9]|Driver)/.test(name);
  if(closeup&&!name.startsWith(prefix))continue;
  if($('open').checked&&!internal&&!wheel&&!support&&!/^(Chassis|Isolator|LowerGuard|Belt)$/.test(name))continue;
  if(baseOnly&&!wheel&&!support&&name!=='Chassis')continue;
  const [raw,faces]=meshes[part.key],delta=sub(part.position,[x,y,z]);
  const v=raw.map(p=>rotate(p,part.rotation).map((value,i)=>value+part.position[i]));
  if(swivel && name.startsWith('Caster') && !/\/(Plate|Bolt|RaceOuter)/.test(name)){
   const axis=parts.find(p=>p.name===name.split('/')[0]+'/Plate').position;
   for(const pt of v){
    const dx=pt[0]-axis[0],dy=pt[1]-axis[1];
    pt[0]=axis[0]+cs*dx-sn*dy;pt[1]=axis[1]+sn*dx+cs*dy;
   }
  }
  let ex=[0,0,0];
  if(wheel||support)ex=[delta[0]*.26,delta[1]*.45,-110];
  else if(internal)ex=[0,0,0];
  else if(name==='Payload')ex=[0,0,500];
  else if(/^(Deck|Grip|LeftTrack|RightTrack)/.test(name))ex=[0,0,340];
  else if(name==='Front'||name==='Gasket')ex=[0,0,215];
  else if(part.position[2]>z+H*.14)ex=[delta[0]*.25,delta[1]*.52,75];
  if(closeup)ex=[0,0,0];
  v.forEach(p=>vertices.push(p));
  for(let f of faces){let N=cross(sub(v[f[1]],v[f[0]]),sub(v[f[2]],v[f[0]])),len=Math.hypot(...N);N=N.map(x=>x/len);
   for(let j=1;j<f.length-1;j++)for(let i of [f[0],f[j],f[j+1]])data.push(...v[i],...N,...part.color,...ex)}
 }
 let maxZ=vertices.reduce((m,p)=>Math.max(m,p[2]),0);
 center=[(a+c)/2,(b+d)/2,maxZ/2];extent=Math.hypot(c-a,d-b,maxZ);
 $('caster').disabled=!casters.length;
 $('yawLabel').style.display=($('caster').disabled||closeup==='wheel')?'none':'flex';
 if(closeup==='wheel'){
   center=[tire.position[0],tire.position[1],maxZ/2];extent=Math.max(maxZ,tire.position[2]*2)*1.42;
 }else if(closeup){
   const plate=parts.find(p=>p.name===prefix+'Plate'),tread=casters[0];
   center=[plate.position[0],plate.position[1],maxZ/2];extent=maxZ*1.55;
 }
 count=data.length/12;gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(data),gl.STATIC_DRAW);
 document.querySelector('h1').textContent=names[model.model];
 $('info').innerHTML='车体 &nbsp; '+[...frame.size.slice(0,2),H].map(x=>Math.round(x*10)/10).join(' × ')+
 '<br>包络 &nbsp; '+[c-a,d-b].map(x=>Math.round(x*100)/100).join(' × ')+
 '<br>轮径 &nbsp; Ø'+parts.find(p=>p.name.endsWith('/Tire')).position[2]*2+' &nbsp; · &nbsp; '+parts.length+' 个部件<br>随动轮 &nbsp; '+casters.length+' 只';
 if(closeup==='wheel'){
   const count=parts.filter(p=>p.name.startsWith(prefix+'Roller')).length;
   $('info').textContent=prefix.slice(0,-1)+' · Ø'+tire.position[2]*2+' mm'+(count?' · '+count+' 只滚子':'');
 }else if(closeup){
   const wheel=casters[0],plate=parts.find(p=>p.name===prefix+'Plate');
   $('info').textContent='随动轮 Ø'+wheel.size[0]+' mm  ·  偏距 '+Math.round((plate.position[0]-wheel.position[0])*100)/100+' mm';
 }
 draw()
}
function draw(){
 let w=canvas.width,h=canvas.height,t=Math.cos(az),s=Math.sin(az),a=Math.cos(el),b=Math.sin(el),r=closeup?0:$('spread').value/100;
 gl.viewport(0,0,w,h);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
 gl.uniform3f(u('right'),-s,t,0);gl.uniform3f(u('up'),-b*t,-b*s,a);gl.uniform3f(u('eye'),a*t,a*s,b);
 gl.uniform3f(u('center'),center[0],center[1],center[2]+r*95);
 let k=Math.min(w,h)*1.67*zoom/extent/(1+r*.45);gl.uniform2f(u('scale'),k/w,k/h);
 gl.uniform1f(u('spread'),r);gl.drawArrays(gl.TRIANGLES,0,count)
}
function angle(a,e){az=a;el=e;zoom=1;draw()}
$('yaw').oninput=build;
function reset(){ closeup=false;$('yaw').value=0;$('spread').value=0;build();angle(-.96,.46) }
$('nextWheel').onclick=()=>{wheelIndex++;build()};
$('wheel').onclick=()=>{closeup=closeup==='wheel'?false:'wheel';$('drive').checked=$('open').checked=false;$('spread').value=0;build();angle(.46,.19)};
$('caster').onclick=()=>{closeup=closeup==='caster'?false:'caster';$('drive').checked=$('open').checked=false;$('spread').value=0;build();angle(-1.03,.20)};
const names={differential:'差速车',mecanum:'麦克纳姆',orthogonal_omni:'正交全向',dual_steer:'双舵轮'};
designs.forEach((d,i)=>{let btn=document.createElement('button');btn.textContent=names[d.model];$('models').append(btn);
btn.onclick=()=>{index=i;wheelIndex=0;closeup=false;document.querySelectorAll('nav button').forEach(b=>b.classList.toggle('on',b===btn));build()};if(!i)btn.className='on'});
$('drive').onchange=()=>{closeup=false;$('open').checked=false;build()};$('open').onchange=()=>{closeup=false;$('drive').checked=false;build()};$('spread').oninput=draw;$('reset').onclick=canvas.ondblclick=reset;
$('front').onclick=()=>angle(0,0);$('side').onclick=()=>angle(-Math.PI/2,0);$('bottom').onclick=()=>angle(-Math.PI/2,-Math.PI/2);
canvas.onpointerdown=e=>canvas.setPointerCapture(e.pointerId);
canvas.onpointermove=e=>{if(canvas.hasPointerCapture(e.pointerId)){az-=e.movementX*.009;el=Math.min(1.57,Math.max(-1.57,el+e.movementY*.009));draw()}};
canvas.onwheel=e=>{e.preventDefault();zoom=Math.min(4,Math.max(.35,zoom*Math.exp(-e.deltaY*.001)));draw()};
function resize(){let ratio=Math.min(2,window.devicePixelRatio||1);canvas.width=canvas.clientWidth*ratio;canvas.height=canvas.clientHeight*ratio;if(count)draw()}
window.onresize=resize;az=-.96;el=.46;zoom=1;resize();build();
</script></html>'''
