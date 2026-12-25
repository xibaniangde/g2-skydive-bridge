/* Offline command preview, no requests and no simulator or policy. */
'use strict'
function createPreview() {
  const center = [370, 80, 750]
  const hole = [370, -40, 875]
  const xyz = [370, 80, 860]
  let block = center.slice(), gap = 0.785, held = false, placed = false
  let serial = 0, last = ''
  const dist = (p,q)=>Math.hypot(p[0]-q[0],p[1]-q[1])
  const near = (p,q)=>dist(p,q)<12 && Math.abs(p[2]-q[2])<18
  function hint() {
    if (placed) return '演示完成 · 可点击「重置本场」再试'
    if (held && xyz[2] < 894) return 'move 0 0 '+Math.min(150,900-xyz[2])
    if (held && dist(xyz,hole)<12) return 'open'
    if (held) {
      const d=[hole[0]-xyz[0],hole[1]-xyz[1],0]
      return 'move '+d.map(x=>Math.round(10*x/Math.max(1,Math.hypot(...d)/145))/10).join(' ')
    }
    if (gap===0) return 'open'
    if (near(xyz,block)) return 'close'
    const d=xyz.map((x,k)=>block[k]-x)
    return 'move '+d.map(x=>Math.round(10*x/Math.max(1,Math.hypot(...d)/145))/10).join(' ')
  }
  function execute(line) {
    if(placed) throw Error('请重置本场')
    const [op,...parts]=line.trim().toLowerCase().split(/[,\s]+/)
    const v=parts.map(Number)
    if(v.some(n=>!Number.isFinite(n))) throw Error('请输入有限数值')
    if((op==='move'||op==='goto')&&v.length===3) {
      const delta=v.map((n,i)=>op==='move'?n:n-xyz[i])
      if(Math.hypot(...delta)>150.00001) throw Error('每次平移不超过 150 mm')
      const p=xyz.map((n,i)=>n+delta[i])
      if(p[2]<735||p[2]>1000||Math.abs(p[1])>180||Math.abs(p[0]-370)>105) throw Error('超出演示区域，请减小移动量')
      xyz.splice(0,3,...p)
      if(held)block=xyz.slice()
    } else if(op==='close'&&!v.length) {
      if(gap>0 && near(xyz,block))held=true
      gap=0
    } else if(op==='open'&&!v.length) {
      if(held) {
        placed=dist(xyz,hole)<12 && xyz[2]>=hole[2]
        block=placed?[hole[0],hole[1],790]:[xyz[0],xyz[1],750]
      }
      held=false;gap=0.785
    } else if((op==='wait'&&v.length===1&&Number.isInteger(v[0])&&v[0]>=1&&v[0]<=60)||(op==='down'&&!v.length)) {
      // A schematic has no physics to advance.
    } else throw Error('离线演示支持 move、goto、down、open、close 和 wait')
    serial++;last=line
  }
  function draw(view) {
    const top=view===0, side=view===1
    const xx=p=>240-(side?p[0]-370:p[1])*1.25
    const yy=p=>top?150-(p[0]-370)*1.08:275-(p[2]-730)*.91
    const x=xx(xyz),y=yy(xyz),bx=xx(block),by=yy(block),ox=xx(hole),oy=yy(hole)
    const g=gap?30:16
    const sx=top?ox-64:ox-53,sy=top?oy-59:oy
    const box='<rect x="'+sx+'" y="'+sy+'" width="'+(top?128:106)+'" height="'+(top?118:130)+'" fill="#773842" stroke="#ffa9a2" rx="10"/><ellipse cx="'+ox+'" cy="'+oy+'" rx="23" ry="'+(top?23:7)+'" fill="#111a25" stroke="#ffd0be" stroke-width="2"/>'
    const cylinder='<g transform="translate('+bx+' '+by+')">'+(top?'':'<rect x="-15" y="-16" width="30" height="32" rx="5" fill="#deb01d"/>')+'<ellipse cx="0" cy="'+(top?0:-16)+'" rx="15" ry="'+(top?15:5)+'" fill="#ffe261" stroke="#fff0a0"/></g>'
    const finger='<g stroke="#64f0d7" stroke-width="6" stroke-linecap="round" fill="none" transform="translate('+x+' '+y+')"><path d="M-'+g+' 15 v-41 H'+g+' v41 M0 -26 V-55"/></g>'
    const label=top?'俯视 · 示意图':side?'侧视 · 示意图':'正视 · 示意图'
    const svg='<svg xmlns="http://www.w3.org/2000/svg" width="480" height="300" viewBox="0 0 480 300"><defs><pattern id="g" width="24" height="24" patternUnits="userSpaceOnUse"><path d="M24 0H0V24" fill="none" stroke="#34495e"/></pattern></defs><rect width="480" height="300" fill="#162737"/><rect width="480" height="300" fill="url(#g)"/>'+box+cylinder+finger+'<text x="18" y="27" fill="#d3e2eb" font-size="15" font-family="sans-serif">'+label+'</text><text x="460" y="27" text-anchor="end" fill="#68f0cd" font-size="15" font-family="sans-serif">'+(placed?'已放入':held?'已夹持':gap?'张开':'未夹到')+'</text></svg>'
    return 'data:image/svg+xml;charset=utf-8,'+encodeURIComponent(svg)
  }
  function state() {
    return {phase:'ready',mode:'desktop',plan:[0],ordinal:1,instance:0,arm:'left',seq:serial+1,
      commands:serial,steps:'—',last,can_retry:true,pose:{xyz_mm:xyz.slice(),tilt_deg:0,axis_z:[0,0,-1]},
      calibration:{available:false},gap_rad:gap,images:{top_head:draw(0),hand_left:draw(1),hand_right:draw(2)}}
  }
  return {state,execute,hint}
}

function openLocalPreview(){
  let demo=createPreview()
  document.body.classList.add('preview')
  const suggest=document.createElement('button')
  suggest.type='button'
  suggest.textContent='执行建议动作'
  suggest.onclick=()=>submit(demo.hint())
  $('pixel').after(suggest)
  document.title='G2 操作台 · 离线示意'
  document.querySelectorAll('figcaption b').forEach((e,i)=>{e.textContent=['俯视示意','侧视示意','正视示意'][i]})
  document.querySelectorAll('figcaption small').forEach(e=>e.hidden=true)
  $('copy').hidden=true
  $('retry').title='重置本地演示'
  $('head').onclick=null
  $('help').hidden=true
  $('help').style.display='none'
  document.querySelector('details').hidden=true
  function redraw(){
    show(demo.state())
    $('mode').textContent='离线练习 · 无物理仿真'
    $('counter').textContent='本地指令 '+current.commands
    $('note').textContent='按提示逐条输入。仅练习网页操作，不连接机器人或外部服务。'
    $('pixel').textContent='建议下一条　'+demo.hint()
    $('retry').disabled=false
    $('waiting').textContent='图形为示意图，不计成绩'
    $('phase').textContent='离线'
    $('cmd').value=''
    suggest.disabled=demo.hint().startsWith('演示完成')
    $('cmd').focus({preventScroll:true})
  }
  function submit(cmd){
    try {demo.execute(cmd);redraw()} catch(e){add(e.message,true)}
  }
  $('send').onsubmit=e=>{e.preventDefault();submit($('cmd').value)}
  document.querySelectorAll('[data-c]').forEach(b=>b.onclick=()=>submit(b.dataset.c))
  $('retry').onclick=()=>{demo=createPreview();last=-1;redraw()}
  redraw()
}

if(typeof module!=='undefined'&&module.exports)module.exports=createPreview
else if(location.protocol==='file:')openLocalPreview()
