// Indexed templates served directly from sim.chassis. Metres, floor at z=0.
import parts from './parts.js'
const {cos,sin,hypot}=Math
const samples=new WeakMap()
function components(group) {
  if(!samples.has(group)){
    samples.set(group,Object.values(group).map(([points,indices,colors])=>{
      const normals=indices.map(([a,b,c])=>{
        const [x,y,z]=points[b].map((v,i)=>v-points[a][i])
        const [u,v,w]=points[c].map((v,i)=>v-points[a][i])
        return [y*w-z*v,z*u-x*w,x*v-y*u]
      })
      return {points,indices,colors,normals}
    }))
  }
  return samples.get(group)
}

export function chassis(p,wheels,phase,shell){
  const faces=[]
  const {length:L,width:W,height:H,wheel_radius:r,wheel_width:b,drive}=p
  const k=r/80,h=Math.max(0,H-.265)/385,m=(.230-r)/150
  function place(key,x,y,z,sx,sy,sz,yaw=0,roll=0){
    const c=cos(yaw),s=sin(yaw),a=cos(roll),d=sin(roll)
    const lx=.32*c-.46*s,ly=-.32*s-.46*c
    for(const {points,indices,colors,normals} of components(parts[key])){
      const pts=points.map(([u,v,w])=>{
        const t=a*u*sx+d*w*sz
        return [x+c*t-s*v*sy,y+s*t+c*v*sy,z+a*w*sz-d*u*sx]
      })
      indices.forEach((f,i)=>{
        const n=normals[i],u=n[0]/sx,v=n[1]/sy,w=n[2]/sz
        const nz=a*w-d*u
        const light=.83+.29*(lx*(a*u+d*w)+ly*v+.67*nz+.43*Math.abs(nz))/hypot(u,v,w)
        const shade=t=>Math.min(255,Math.round((colors[i]>>t&255)*light))
        faces.push({points:f.map(j=>pts[j]),rgb:[shade(16),shade(8),shade(0)]})
      })
    }
  }
  place(p.flatDeck?'deck':'frame',0,0,0,L/810,W/510,.001)
  if(shell&&h>0)place('shell',0,0,265*(.001-h),L/810,W/510,h)
  const supports=p.casters??[-1,1].flatMap(i=>[-1,1]
    .filter(j=>drive==='diff'||(drive==='dual_steer'&&i!==j))
    .map(j=>({x:i*L*(drive==='diff'?275:250)/810,y:j*W*140/510})))
  for(const {x,y} of supports)place('caster',x,y,0,.001,.001,.001)
  wheels.forEach(({x,y,yaw},i)=>{
    const [wheel,mount]={
      diff:['plain',y>0?'springL':'springR'],
      dual_steer:['plain','steer'],
      omni4:['omni','inward'],
      mecanum:[x*y>0?'negative':'positive',y>0?'outward':'inward']
    }[drive]
    place(wheel,x,y,r,k,b/50,k,yaw,phase[i]||0)
    place(mount,x,y,r,.001,b/50,m,yaw)
    if(drive==='dual_steer')place('fixed',x,y,r,.001,b/50,m,wheels[i].angle)
  })
  return faces
}
