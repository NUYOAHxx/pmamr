import {chassis} from './model3d/mesh.js'
import {renderer} from './model3d/render.js'

const {sin,cos,PI}=Math
const names={diff:'左右差速',mecanum:'麦克纳姆 · 斜滚子',omni4:'四角正交全向',dual_steer:'双舵轮 · 独立转向'}
const mm=v=>Math.round(v*1000)
const clamp=(v,min,max)=>Math.min(max,Math.max(min,v))

export function mount(root,ctx){
  root.innerHTML=`
    <style>
    .mrp3d{font:13px/1.6 "PingFang SC",sans-serif;color:#193951;background:white;min-width:0}
    .mrp3d .tools,.mrp3d .legend,.mrp3d .rates{display:flex;align-items:center;gap:6px;flex-wrap:wrap;padding:9px 10px}
    .mrp3d button{cursor:pointer;background:white;color:#24435a;border:1px solid #ccdbe3;border-radius:6px;font:inherit;padding:4px 10px;min-width:32px}
    .mrp3d button:hover,.mrp3d button[aria-pressed=true]{background:#e0f6f2;color:#006c65;border-color:#5fbcb2}
    .mrp3d .tools b{margin-right:auto;font-size:14px}
    .mrp3d canvas{width:100%;height:clamp(320px,46vh,580px);display:block;cursor:grab;touch-action:none;background:linear-gradient(#f8fafc,#ecf2f6)}
    .mrp3d canvas:active{cursor:grabbing}
    .mrp3d .legend{justify-content:space-between;color:#486379;font-size:12px}
    .mrp3d .rates{font-variant-numeric:tabular-nums;border-top:1px solid #e2ebef;gap:5px 18px}
    .mrp3d .rates b{color:#00776e}
    .mrp3d .alert{color:#bf4220}
    </style>
    <section class="mrp3d">
      <div class="tools"><b></b>
        <button type="button" data-act="iso">轴测</button>
        <button type="button" data-act="top">俯视</button>
        <button type="button" data-act="side">侧视</button>
        <button type="button" data-act="out" aria-label="缩小">−</button>
        <button type="button" data-act="in" aria-label="放大">＋</button>
        <button type="button" data-act="fit">适应</button>
        <button type="button" data-act="open">透视轮系</button>
        <button type="button" data-act="box">碰撞包围盒</button>
        <button type="button" data-act="pins">安装点</button>
      </div>
      <canvas tabindex="0" aria-label="底盘三维模型，方向键旋转，加减键缩放"></canvas>
      <div class="legend"><strong></strong><span>拖动旋转 · 滚轮缩放 · 箭头为驱动轮正向，橙色回转座为被动脚轮</span></div>
      <div class="rates"></div>
    </section>`
  const find=s=>root.querySelector('.mrp3d '+s)
  const canvas=find('canvas'),g=canvas.getContext('2d'), render=renderer()
  const toggles={open:false,box:false,pins:true}
  let az=.65,el=.49,zoom=1,drag,frame,phase=[],last=0,snapshot
  const request=()=>{if(!frame)frame=requestAnimationFrame(draw)}
  function update(next){
    snapshot=next
    const {params:p,state}=next,t=state?.t??0
    phase=p.wheels.map((_,i)=>t<=0||t<last?0:((phase[i]||0)+(t-last)*(state?.wheels?.[i]?.speed||0))%(2*PI))
    last=t
    request()
  }
  function action(key,factor){
    if(key in toggles)toggles[key]=!toggles[key]
    else if(key==='zoom')zoom=clamp(zoom*factor,.4,4)
    else if(key==='in'||key==='out')zoom=clamp(zoom*(key==='in'?1.2:1/1.2),.4,4)
    else{
      zoom=1
      if(key==='iso'){az=.65;el=.49}
      if(key==='top'){az=0;el=PI/2}
      if(key==='side'){az=0;el=0}
    }
    request()
  }
  root.querySelectorAll('.mrp3d button').forEach(btn=>btn.onclick=()=>action(btn.dataset.act))
  canvas.onpointerdown=e=>{
    canvas.setPointerCapture(e.pointerId)
    drag={id:e.pointerId,x:e.clientX,y:e.clientY,az,el}
  }
  canvas.onlostpointercapture=()=>drag=null
  canvas.onpointermove=e=>{
    if(drag?.id!==e.pointerId)return
    az=drag.az-(e.clientX-drag.x)*.01
    el=clamp(drag.el+(e.clientY-drag.y)*.01,-PI/2,PI/2)
    request()
  }
  canvas.addEventListener('wheel',e=>{
    e.preventDefault()
    action('zoom',Math.exp(-.0015*e.deltaY*(e.deltaMode?16:1)))
  },{passive:false})
  canvas.onkeydown=e=>{
    if(e.key==='+'||e.key==='=')action('in')
    else if(e.key==='-')action('out')
    else if(e.key==='ArrowLeft'||e.key==='ArrowRight')az+=e.key==='ArrowLeft'?.12:-.12
    else if(e.key==='ArrowUp'||e.key==='ArrowDown')el=clamp(el+(e.key==='ArrowUp'?.12:-.12),-PI/2,PI/2)
    else return
    e.preventDefault()
    request()
  }
  function draw(){
    frame=0
    const w=canvas.clientWidth,h=canvas.clientHeight
    if(!w||!h)return
    const ratio=Math.min(2,Math.max(1.5,window.devicePixelRatio),Math.sqrt(2200000/(w*h)))
    const width=Math.round(w*ratio),height=Math.round(h*ratio)
    if(canvas.width!==width||canvas.height!==height){canvas.width=width;canvas.height=height}
    g.setTransform(ratio,0,0,ratio,0,0)
    g.clearRect(0,0,w,h)
    const {params:p,state}=snapshot
    const {length:L,width:W,height:H,wheel_radius:r,drive}=p
    const wheels=p.wheels.map((v,i)=>{
      const {speed=0,steer=0}=state?.wheels?.[i]??{}
      return {...v,yaw:v.angle+(drive==='dual_steer'?steer:0),speed,steer}
    })
    for(const key of Object.keys(toggles))find('[data-act='+key+']').setAttribute('aria-pressed',String(toggles[key]))
    find('b').textContent=names[drive]
    const size=find('strong')
    size.textContent=`长 × 宽 × 高  ${mm(L)} × ${mm(W)} × ${mm(H)} mm`+(state?.collision?'  · 碰撞':'')
    size.className=state?.collision?'alert':''
    find('.rates').replaceChildren(...wheels.map(({speed,yaw,steer},i)=>{
      const span=document.createElement('span'),b=document.createElement('b')
      b.textContent='W'+(i+1)+'  '
      const angle=drive==='dual_steer'?steer:yaw
      span.append(b,`${speed.toFixed(2)} rad/s  · ${drive==='dual_steer'?'舵角':'轮向'} ${(angle*180/PI).toFixed(1)}°`)
      return span
    }))
    const ca=cos(az),sa=sin(az),ce=cos(el),se=sin(el)
    const sx=Math.abs(ca)*L+Math.abs(sa)*W
    const full=!toggles.open||toggles.box
    const visibleHeight=full?H:Math.min(H,3.32*r)
    const sy=Math.abs(se)*(Math.abs(sa)*L+Math.abs(ca)*W)+ce*visibleHeight
    const scale=zoom*Math.min(Math.max(40,w-110)/sx,(h-98)/sy)
    function project([x,y,z]){
      const d=sa*x-ca*y
      return [w/2+scale*(ca*x+sa*y),h/2+scale*(se*d-ce*(z-visibleHeight/2)),ce*d+se*z]
    }
    function line([x,y],[u,v],color,lw=1){
      g.strokeStyle=color;g.lineWidth=lw
      g.beginPath();g.moveTo(x,y);g.lineTo(u,v);g.stroke()
    }
    function label([x,y],str,color='#28475e',bg='#ffffffed'){
      g.font='600 12px "PingFang SC", sans-serif'
      const m=g.measureText(str).width/2+5
      x=clamp(x,m,w-m);y=clamp(y,10,h-10)
      g.fillStyle=bg;g.fillRect(x-m,y-10,2*m,20)
      g.fillStyle=color;g.textAlign='center';g.textBaseline='middle';g.fillText(str,x,y)
    }
    function arrow(a,b,color){
      const t=Math.atan2(b[1]-a[1],b[0]-a[0])
      line(a,b,'#fff',5);line(a,b,color,2.5)
      for(const d of [-.52,.52])line(b,[b[0]-8*cos(t+d),b[1]-8*sin(t+d)],color,2.5)
    }
    const grid=Math.pow(10,Math.floor(Math.log10(Math.max(L,W))))
    const step=grid*Math.max(1,Math.ceil(22/(grid*scale)))
    if(Math.abs(se)>.04){
      const n=Math.ceil(Math.hypot(w,h)/(scale*step))
      for(let i=-n;i<=n;i++){
        const a=i*step,b=n*step
        line(project([a,-b,0]),project([a,b,0]),'#cfdee780')
        line(project([-b,a,0]),project([b,a,0]),'#cfdee780')
      }
    }
    if(se>=0){
      g.save()
      g.translate(...project([0,0,0]).slice(0,2))
      g.transform(ca,se*sa,sa,-se*ca,0,0)
      g.scale(L*scale*.76,W*scale*.78)
      const shadow=g.createRadialGradient(0,0,0,0,0,1)
      shadow.addColorStop(0,'#0a28494d');shadow.addColorStop(1,'#0a284900')
      g.fillStyle=shadow;g.fillRect(-1,-1,2,2);g.restore()
    }
    render(g,chassis(p,wheels,phase,!toggles.open),project,ratio)
    const X=L/2,Y=W/2
    if(toggles.box){
      g.setLineDash([5,3])
      for(const x of [-X,X])for(const y of [-Y,Y]){
        const a=project([x,y,0]),b=project([x,y,H])
        line(a,b,'#d95324',1.6)
        for(const z of [0,H]){
          if(x>0)line(project([x,y,z]),project([-x,y,z]),'#d95324')
          if(y>0)line(project([x,y,z]),project([x,-y,z]),'#d95324')
        }
      }
      g.setLineDash([])
    }
    function dimension(a,b,name){
      const [x,y]=project(a),[u,v]=project(b),len=Math.hypot(x-u,y-v)
      if(len<62)return
      const sign=((y-v)*(x-w/2)+(u-x)*(y-h/2))>0?1:-1
      const dx=sign*(y-v)/len,dy=sign*(u-x)/len
      const color='#59798c'
      for(const [i,j] of [[x,y],[u,v]])line([i+dx*4,j+dy*4],[i+dx*23,j+dy*23],color)
      line([x+dx*19,y+dy*19],[u+dx*19,v+dy*19],color)
      label([(x+u)/2+dx*19,(y+v)/2+dy*19],name)
    }
    const x=sa>=0?X:-X,y=ca>=0?-Y:Y,z=se>=0?0:H
    dimension([-X,y,z],[X,y,z],'长 '+mm(L))
    dimension([x,-Y,z],[x,Y,z],'宽 '+mm(W))
    if(full)dimension([-x,y,0],[-x,y,H],'高 '+mm(H))
    if(toggles.pins)wheels.forEach(({x,y,yaw},i)=>{
      const a=project([x,y,r]),d=clamp(r*scale,24,54)/scale
      const b=project([x+d*cos(yaw),y+d*sin(yaw),r])
      if(Math.hypot(b[0]-a[0],b[1]-a[1])>12)arrow(a,b,'#008678')
      g.beginPath();g.arc(a[0],a[1],4,0,PI*2);g.fillStyle='#f08132';g.fill()
      g.strokeStyle='white';g.lineWidth=1.5;g.stroke()
      const side=a[0]<w/2?-1:1
      const above=b[1]<a[1]-10?1:-1
      label([a[0]+side*13,a[1]+above*clamp(r*scale+8,21,46)],'W'+(i+1),'#fff','#16374ae6')
    })
    const origin=[28,48]
    for(const [dx,dy,text,color] of [[ca,sa*se,'前 X','#007970'],[sa,-ca*se,'左 Y','#3e617b']]){
      if(Math.hypot(dx,dy)<.35)continue
      arrow(origin,[28+34*dx,48+34*dy],color)
      label([28+54*dx,48+54*dy],text,color)
    }
  }
  const observer=new ResizeObserver(request)
  observer.observe(canvas)
  update(ctx.get())
  const off=ctx.subscribe(update)
  return ()=>{off?.();observer.disconnect();cancelAnimationFrame(frame);root.replaceChildren()}
}
