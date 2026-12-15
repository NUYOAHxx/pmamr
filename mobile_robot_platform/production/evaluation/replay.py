"""Local, self-contained map and motion review. Never controls the vehicle."""
import base64
import json
from struct import pack
from zlib import compress, crc32

from vehicle_core.course import read_json, write_json


def save_map(root, grid, settings=None):
    # Encode existing occupancy values directly, including unknown cells. No Pillow dependency.
    def chunk(tag, data):
        return pack('>I',len(data))+tag+data+pack('>I',crc32(tag+data))
    w,h = grid.width,grid.height
    colors = bytearray([160]*256)
    colors[1],colors[101] = 248,55
    rows = b''.join(b'\0'+grid.data[y*w:(y+1)*w].translate(colors) for y in reversed(range(h)))
    png = (b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',pack('>IIBBBBB',w,h,8,0,0,0,0))+
           chunk(b'IDAT',compress(rows))+chunk(b'IEND',b''))
    from vehicle_core.traffic import parked_vehicles
    parked = []
    for name,(model,base) in parked_vehicles(settings or {}).items():
        pose,hx,hy = model.envelope_pose(base)
        parked.append([name,pose.x,pose.y,pose.yaw,hx,hy])
    write_json(root/'review-map.json',dict(x=grid.origin[0],y=grid.origin[1],parked=parked,
               width=w*grid.resolution,height=h*grid.resolution,png=base64.b64encode(png).decode()))


def viewer(root, rows, tracks):
    samples = {t['run']:t['frames'] for group in tracks.values() for t in group if t.get('frames')}
    runs = []
    for row in rows:
        if row['status']=='invalid' or not (row['run'] in samples or
                all(row.get(k) is not None for k in ('envelope','goal_map','gate_map','center_offset','turn_rad'))):
            continue
        item = {k:row.get(k) for k in ('run','target','variant','status','gate_map','goal_map',
                'envelope','center_offset','turn_rad','static_margin_m','reason','failed_phase')}
        item['frames'] = samples.get(row['run'],[])
        runs.append(item)
    if not runs:
        return ''
    path = root/'review-map.json'
    data = json.dumps([read_json(path) if path.exists() else None,runs],allow_nan=False).replace('<','\\u003c')
    return '''<section style="max-width:1000px"><h2>工位进出回放</h2>
    <label>筛选工位、尺寸或编号 <input id="searchRun" type="search"></label>
    <select id="runPick"  style="max-width:100%"></select>
    <label><input type="checkbox" id="wide">全图</label>
    <button type="button" id="play">播放 / 暂停</button>
    <input id="tick" type="range" min="0" value="0" style="width:95%">
    <p id="caption"></p>
    <canvas id="view" width="1200" height="600" style="width:100%;background:#edf2f5"></canvas>
    <p>蓝色为导航，绿色为切入，紫色为退回，红色为转向，橙色为倒出。虚线表示静态安全包络，紫色矩形表示停放车辆。滑块按采样帧移动，播放速度与仿真时间无关。</p>
    </section><script>(()=>{const [map,runs]='''+data+''';
    const el=id=>document.getElementById(id), pick=el('runPick'),tick=el('tick'),view=el('view'),
      ctx=view.getContext('2d'),img=new Image(),wide=el('wide');
    let frames=[],r,timer;
    const color={nav:'#2670bf',insert:'#00866b',exit:'#7d49b4',turn:'#cd3044',depart:'#e48312'};
    function filter(){
      stop();pick.length=0;
      const query=el('searchRun').value.toLowerCase().trim().split(/ +/);
      runs.forEach((q,i)=>{
        const text=[q.run,q.target,q.variant,q.status].join('   ');
        if(query.every(word=>text.toLowerCase().includes(word)))pick.add(new Option(text,i));
      });
      tick.disabled=el('play').disabled=!pick.length;
      if(pick.length)select();
      else{frames=[];ctx.setTransform(1,0,0,1,0,0);ctx.clearRect(0,0,1200,600);el('caption').textContent='没有匹配项'}
    }
    function planned(){
      const [x,y,a]=r.gate_map,[u,v]=r.center_offset,b=r.turn_rad,[l,,h]=r.envelope;
      const baseX=x-u*Math.cos(a)+v*Math.sin(a),baseY=y-u*Math.sin(a)-v*Math.cos(a);
      const turn=(t,d)=>[baseX+(u-d)*Math.cos(t)-v*Math.sin(t),baseY+(u-d)*Math.sin(t)+v*Math.cos(t),t];
      let f=[];
      for(let k=0;k<=40;k++)f.push([...r.gate_map.map((n,i)=>n+(r.goal_map[i]-n)*k/40),'insert']);
      f.push(...f.slice().reverse().map(p=>[...p.slice(0,3),'exit']));
      for(let k=0;k<=45;k++)f.push([...turn(a+b*k/45,0),'turn']);
      for(let k=1;k<=60;k++)f.push([...turn(a+b,(h-l)*k/60),'depart']);
      return f;
    }
    function draw(){
      if(!frames.length)return;
      const index=+tick.value,[x,y,a,phase,sec]=frames[index];
      const full=wide.checked&&map,focus=full?[map.x+map.width/2,map.y+map.height/2]:[x,y];
      const scale=full?Math.min(1180/map.width,580/map.height):175;
      ctx.setTransform(1,0,0,1,0,0);ctx.clearRect(0,0,1200,600);
      ctx.translate(600,300);ctx.scale(scale,-scale);ctx.translate(-focus[0],-focus[1]);
      if(map&&img.naturalWidth){
        ctx.save();ctx.translate(map.x,map.y+map.height);ctx.scale(1,-1);
        ctx.imageSmoothingEnabled=false;ctx.drawImage(img,0,0,map.width,map.height);ctx.restore();
      }
      for(const [name,px,py,angle,hx,hy] of map?.parked||[]){
        ctx.save();ctx.translate(px,py);ctx.rotate(angle);ctx.fillStyle='#78589f';
        ctx.fillRect(-hx,-hy,hx*2,hy*2);ctx.restore();
      }
      for(let i=1;i<frames.length;i++){
        ctx.strokeStyle=color[frames[i][3]]||'#58737c';ctx.lineWidth=4/scale;
        ctx.globalAlpha=i>index ? .32 : 1;ctx.beginPath();ctx.moveTo(...frames[i-1].slice(0,2));
        ctx.lineTo(...frames[i].slice(0,2));ctx.stroke();
      }
      ctx.globalAlpha=1;ctx.translate(x,y);ctx.rotate(a);
      const [u,v]=r.center_offset||[0,0];ctx.translate(-u,-v);
      if(r.envelope){
        const [l,b,h,t]=r.envelope,m=r.static_margin_m;
        ctx.fillStyle='#1b516abc';ctx.fillRect(l,b,h-l,t-b);
        ctx.strokeStyle='#bc3b15';ctx.lineWidth=2/scale;ctx.setLineDash([.05,.03]);
        ctx.strokeRect(l-m,b-m,h-l+2*m,t-b+2*m);ctx.setLineDash([]);
      }
      ctx.fillStyle=r.envelope?'white':'#207399';ctx.beginPath();ctx.moveTo(.13,0);
      ctx.lineTo(-.08,.07);ctx.lineTo(-.08,-.07);ctx.fill();
      el('caption').textContent=[r.frames.length?'GT 采样 '+sec.toFixed(2)+' s':'预停方案示意 · 未使用实测轨迹',
        phase,'X '+x.toFixed(3),'Y '+y.toFixed(3),'朝向 '+(a*180/Math.PI).toFixed(1)+'°',r.failed_phase,r.reason].filter(Boolean).join('  ·  ');
    }
    function stop(){clearInterval(timer);timer=null}
    function select(){stop();r=runs[+pick.value];frames=r.frames.length?r.frames:planned();
      tick.max=frames.length-1;tick.value=0;draw()}
    pick.onchange=select;tick.oninput=wide.onchange=draw;
    el('play').onclick=()=>{if(timer)return stop();if(+tick.value===frames.length-1)tick.value=0;
      timer=setInterval(()=>{tick.value=+tick.value+1;draw();if(+tick.value>=frames.length-1)stop()},40)};
    el('searchRun').oninput=filter;filter();if(map){img.onload=draw;img.src='data:image/png;base64,'+map.png}
    })()</script>'''
