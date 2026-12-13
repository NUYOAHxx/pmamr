const toggle=document.querySelector('button')
let open=false
toggle.onclick=()=>{
  open=!open
  document.querySelectorAll('article:not(:last-child) img').forEach(img=>{
    img.src=img.src.replace(/(_open)?\.png$/,open?'_open.png':'.png')
  })
  toggle.textContent=open?'查看完整车身':'查看自建车轮系'
}
