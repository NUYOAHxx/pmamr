// Orthographic CPU rasterizer. Keep a per-pixel depth buffer for intersecting parts,
// including on offline machines where browser GPU acceleration is disabled.
export function renderer() {
  const layer=document.createElement('canvas'), context=layer.getContext('2d')
  let pixels, depth
  return (g,faces,project,ratio)=>{
    const {width:w,height:h}=g.canvas
    if(layer.width!==w||layer.height!==h||!pixels){
      layer.width=w
      layer.height=h
      pixels=context.createImageData(w,h)
      depth=new Float32Array(w*h)
    }
    pixels.data.fill(0)
    depth.fill(-Infinity)
    function triangle([x,y,z],[u,v,d],[a,b,c],rgb){
      const ux=u-x,uy=v-y,ax=a-x,ay=b-y
      const det=ux*ay-uy*ax
      if(det>=-1e-6)return
      const left=Math.max(0,Math.ceil(Math.min(x,u,a))),right=Math.min(w-1,Math.floor(Math.max(x,u,a)))
      const top=Math.max(0,Math.ceil(Math.min(y,v,b))),bottom=Math.min(h-1,Math.floor(Math.max(y,v,b)))
      for(let j=top;j<=bottom;j++){
        for(let i=left;i<=right;i++){
          const s=((i-x)*ay-(j-y)*ax)/det, t=((j-y)*ux-(i-x)*uy)/det
          if(s< -1e-7||t< -1e-7||s+t>1.0000001)continue
          const distance=z+s*(d-z)+t*(c-z), k=j*w+i
          if(distance<=depth[k])continue
          depth[k]=distance
          pixels.data[k*4]=rgb[0]
          pixels.data[k*4+1]=rgb[1]
          pixels.data[k*4+2]=rgb[2]
          pixels.data[k*4+3]=255
        }
      }
    }
    for(const {points,rgb} of faces){
      const p=points.map(v=>{const [x,y,z]=project(v);return [x*ratio,y*ratio,z]})
      for(let i=2;i<p.length;i++)triangle(p[0],p[i-1],p[i],rgb)
    }
    context.putImageData(pixels,0,0)
    g.drawImage(layer,0,0,w/ratio,h/ratio)
  }
}
