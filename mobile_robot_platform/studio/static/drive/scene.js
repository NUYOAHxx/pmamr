export const sceneNames = {
  straight:'直通道', elbow:'L 弯', tee:'T 路口', turn:'掉头区', park:'侧停位', custom:'自定义'
};

export function makeScene(key='straight', aisle=1.2) {
  const obstacles = [], start = {x:0,y:0,yaw:0};
  const h = aisle/2, t = .22, edge = h+t/2;
  const wall = (x,y,length,width) => obstacles.push({x,y,length,width,yaw:0});
  switch(key) {
    case 'straight':
      for (const sign of [-1,1]) wall(1.6,sign*edge,5.4,t);
      break;
    case 'elbow':
      wall(.55,-edge,3.3+2*h,t);
      wall(.55-h,edge,3.3,t);
      wall(2.2+edge,1.3, t,2.6+2*h);
      wall(2.2-edge,1.3+h,t,2.6);
      break;
    case 'tee':
      start.yaw = Math.PI/2;
      wall(0,1.45+edge,4.8+2*h,t);
      for (const sign of [-1,1]) {
        wall(sign*edge,.25-h,t,2.4);
        wall(sign*(h+1.2),1.45-edge,2.4,t);
      }
      break;
    case 'turn':
      for (const sign of [-1,1]) {
        wall(0,sign*edge,2.2,t);
        wall(1.1,sign*(h+.35),t,.7);
        wall(2.1,sign*(edge+.7),2.2,t);
      }
      wall(3.1,0,t,aisle+1.4);
      break;
    case 'park':
      wall(1.4,edge,5,t);
      wall(1.4,-edge-.8,5,t);
      wall(.05,-h-.4,2.3,.8);
      wall(3.2,-h-.4,1.4,.8);
      break;
    case 'custom': break;
    default: throw Error('未知场景');
  }
  return {start,obstacles};
}

function nice(value) {
  const unit = 10**Math.floor(Math.log10(value));
  return [1,2,5,10].find(n => unit*n >= value)*unit;
}

export function drawScene(canvas, {params:p,scene,state,trail=[],selected=-1}) {
  const W = canvas.clientWidth, H = canvas.clientHeight;
  if (!W || !H) return;
  const ratio = Math.min(3,window.devicePixelRatio || 1);
  if (canvas.width!==Math.round(W*ratio)) canvas.width=Math.round(W*ratio);
  if (canvas.height!==Math.round(H*ratio)) canvas.height=Math.round(H*ratio);
  const g = canvas.getContext('2d'), pose = state || scene.start;
  const {start,obstacles} = scene, r = Math.hypot(p.width,p.length)/2;
  let left=start.x-1.3, right=start.x+2.3, bottom=start.y-1, top=start.y+1;
  function include({x,y},a,b) {
    left=Math.min(left,x-a); right=Math.max(right,x+a);
    bottom=Math.min(bottom,y-b); top=Math.max(top,y+b);
  }
  include(start,r,r); include(pose,r,r);
  obstacles.forEach(o => {
    const c=Math.abs(Math.cos(o.yaw)), s=Math.abs(Math.sin(o.yaw));
    include(o,(c*o.length+s*o.width)/2,(s*o.length+c*o.width)/2);
  });
  for (const pt of trail) include(pt,0,0);
  const k=Math.max(.001,Math.min((W-42)/(right-left),(H-70)/(top-bottom)));
  const ox=W/2-k*(left+right)/2, oy=H/2+k*(bottom+top)/2;
  const X=x=>ox+x*k, Y=y=>oy-y*k;
  g.setTransform(ratio,0,0,ratio,0,0);
  g.fillStyle='#f5f9fb'; g.fillRect(0,0,W,H);
  function line(x,y,a,b,color,width=1) {
    g.strokeStyle=color; g.lineWidth=width;
    g.beginPath(); g.moveTo(x,y); g.lineTo(a,b); g.stroke();
  }
  const step=nice(22/k)*k;
  for(let i=Math.ceil(-ox/step); i<(W-ox)/step; i++)
    line(ox+i*step,0,ox+i*step,H,i%5?'#e7eff3':'#d3e2ea');
  for(let i=Math.ceil(-oy/step); i<(H-oy)/step; i++)
    line(0,oy+i*step,W,oy+i*step,i%5?'#e7eff3':'#d3e2ea');
  function local(o) {
    g.save(); g.translate(X(o.x),Y(o.y)); g.rotate(-o.yaw);
  }
  obstacles.forEach((o,i)=>{
    local(o);
    const hit=state?.collision && state.nearest===i, a=o.length*k, b=o.width*k;
    g.beginPath(); g.rect(-a/2,-b/2,a,b);
    g.fillStyle=hit?'#ffd7c8':'#d2dee7'; g.fill();
    g.strokeStyle=hit?'#db4623':i===selected?'#008e88':'#8ca4b6';
    g.lineWidth=hit||i===selected?2:1; g.stroke(); g.clip();
    for(let u=-(a+b)/2;u<(a+b)/2;u+=9)
      line(u-b/2,b/2,u+b/2,-b/2,hit?'#e87d5c':'#b1c4d1');
    g.restore();
    g.fillStyle='#294962'; g.textAlign='center'; g.font='600 11px system-ui';
    g.fillText(String(i+1),X(o.x),Y(o.y)+4);
  });
  const a=p.length*k, b=p.width*k;
  local(start); g.setLineDash([4,4]); g.strokeStyle='#64aba6';
  g.strokeRect(-a/2,-b/2,a,b); g.restore();
  g.beginPath(); g.moveTo(X(start.x),Y(start.y));
  for(const pt of trail) g.lineTo(X(pt.x),Y(pt.y));
  g.lineTo(X(pose.x),Y(pose.y)); g.lineWidth=3; g.strokeStyle='#0ba99b'; g.stroke();
  local(pose);
  const accent=state?.collision?'#db4623':'#007d77';
  g.shadowColor='#13354b38'; g.shadowBlur=8; g.shadowOffsetY=3;
  g.fillStyle=state?.collision?'#ffe1d8':'#baf1e9'; g.strokeStyle=accent; g.lineWidth=2;
  g.beginPath(); g.roundRect(-a/2,-b/2,a,b,Math.min(7,a/6,b/6)); g.fill();
  g.shadowColor='transparent'; g.stroke();
  line(a*.42,-b*.25,a*.42,b*.25,accent,3);
  for(const w of p.casters||[]){
    g.fillStyle='#ae722f';
    g.fillRect((w.x-.072)*k,(-w.y-.015)*k,.096*k,.03*k);
  }
  p.wheels.forEach((w,i)=>{
    g.save(); g.translate(w.x*k,-w.y*k);
    g.rotate(-w.angle-(state?.wheels?.[i]?.steer||0));
    const length=p.wheel_radius*k, width=Math.max(2,p.wheel_width*k);
    g.fillStyle='#173449'; g.fillRect(-length,-width/2,2*length,width);
    line(0,-width/2,0,width/2,'#97bdc7'); g.restore();
  });
  g.fillStyle=accent; g.beginPath(); g.moveTo(.24*a,0); g.lineTo(-.12*a,-.21*b);
  g.lineTo(-.05*a,0); g.lineTo(-.12*a,.21*b); g.closePath(); g.fill(); g.restore();
  const scale=nice(32/k), ink='#4c677c';
  line(16,H-16,16+scale*k,H-16,ink,1.5);
  for(const u of [16,16+scale*k]) line(u,H-21,u,H-15,ink,1.5);
  g.fillStyle=ink; g.font='12px system-ui'; g.textAlign='left';
  g.fillText(Number(scale.toPrecision(4))+' m',16,H-25);
  g.textAlign='right'; g.fillText('↑ Y     X →',W-14,H-15);
  return {world:(x,y)=>({x:(x-ox)/k,y:(oy-y)/k})};
}
