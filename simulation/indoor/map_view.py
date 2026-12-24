"""Offline PCD layer for the existing historical run player. No live data sources."""


def document(panel, setup, speed, car, readout, player, keys, navigate):
    return (LAYOUT + panel + HELP + CLOUD + MOUNT + setup + speed + SCENE
            + car + END_SCENE + readout + "}\n" + player + keys + EVENTS
            + navigate + END)


LAYOUT = """
<style>
main{max-width:1760px;padding:14px 22px 18px}
header{padding:0 0 12px;gap:12px}
header #title{font-size:17px}#run{margin-left:auto;max-width:100%}
#result{font-size:14px}
#viewports{display:grid;grid-template-columns:38% 1fr;gap:10px;margin:12px 0}
#viewports.big{grid-template-columns:1fr}#viewports.big #local{display:none}
figure{position:relative;overflow:hidden;border:1px solid #294052;background:#07131e;margin:0;border-radius:9px}
figure canvas,.long #scene{height:clamp(384px,calc(100vh - 325px),950px);width:100%}
#atlas{cursor:crosshair}#viewports.big #atlas{height:clamp(450px,75vh,1100px)}
#fit{top:auto;bottom:10px;right:10px}
figcaption,.hint,.corner{position:absolute;background:#091622e6;color:#cddfeb;font-size:13px;
 border:1px solid #2d4658;border-radius:6px;padding:5px 9px;pointer-events:none}
figcaption{left:12px;top:12px}figcaption em{font-style:normal;color:#7ee3df;padding-right:9px}
.hint{left:12px;bottom:10px}.corner{top:12px;right:12px;pointer-events:auto}
button,select{padding:7px 10px}
#play{color:#07131e;background:#6de2cd;font-weight:bold;min-width:64px}
#rate{width:64px}#time{font-size:14px}nav{gap:9px;padding:10px 0}
#note{margin:8px 0;font-size:12px;color:#849cb3}
#loading{position:fixed;inset:0;display:grid;place-content:center;text-align:center;z-index:5;
 color:#9ce7da;background:#07131ef7;line-height:2}
#loading[hidden]{display:none}
#history>div,footer{gap:12px}
#help{color:#a2b6c9;font-size:13px}
#speed{height:50px}
@media(max-width:850px){
 main{padding:8px}#viewports{grid-template-columns:1fr}figure #atlas{height:330px}
 header #run{margin-left:0}#bar{min-width:130px}
 .long #scene{height:390px}#time{font-size:12px}
}
</style>
<div id="loading" role="status">正在载入地图点云和行驶记录…</div>
<header><b>AutoRacer</b><strong id="title"></strong><small>CarMaker 15.1 · 原图点云</small>
<select id="run" aria-label="选择行程"></select><span id="result"></span></header>
<div id="viewports">
<figure><canvas id="atlas" aria-label="全图点云与当前车位"></canvas>
<figcaption><em>01</em> 全图 · <span id="count"></span></figcaption>
<button class="corner" id="expand">放大全图</button><button class="corner" id="fit" hidden>适应窗口</button>
<span class="hint" id="tip">点红色标记看绕行，点路线跳转</span></figure>
<figure id="local"><canvas id="scene" aria-label="三维地图点云与车辆"></canvas>
<figcaption><em>02</em> 三维地图 · <span id="focus"></span></figcaption>
<button class="corner" id="follow">固定视野</button>
<span class="hint" id="caption">左键旋转 · 右键平移 · 滚轮缩放</span></figure>
</div>
"""

HELP = """
<p id="help">红色为仿真预置位置，始终显示。金色虚线是原路线，绿色是该帧规划，紫色是实际行驶轨迹。
两图都显示原地图点云。滚轮缩放，拖动全图可平移。车模在平面上运行，展示时按路线附近地面高度贴合地图。点色随高度变化。</p>
<p id="note"></p></main><script>
"""

CLOUD = r"""
const D=MAP_DATA;
const $=id=>document.getElementById(id), info=D.info, route=info.route;
const loading=$("loading"), overview=$("atlas"), c=$("scene"), g=c.getContext("2d");
let cloud, current, serial=0;
async function inflate(encoded){
 // Decode on chunk boundaries. A byte-by-byte conversion of a full map is costly.
 const bytes=new Uint8Array(encoded.length/4*3);
 let offset=0;
 for(let j=0;j<encoded.length;j+=262144){
  const chunk=atob(encoded.slice(j,j+262144));
  for(let k=0;k<chunk.length;k++)bytes[offset++]=chunk.charCodeAt(k)
 }
 const stream=new Blob([bytes.subarray(0,offset)]).stream().pipeThrough(new DecompressionStream("deflate"));
 return await new Response(stream).arrayBuffer()
}
function height(s){
 let lo=0,hi=route.length-1;
 while(hi-lo>1){const m=(lo+hi)>>1;if(route[m][2]<s)lo=m;else hi=m}
 const a=route[lo],b=route[hi],u=Math.max(0,Math.min(1,(s-a[2])/(b[2]-a[2])));
 return a[3]+(b[3]-a[3])*u
}
function camera(canvas,at,angle,tilt,scale){
 const w=canvas.width,h=canvas.height,A=Math.cos(angle),B=Math.sin(angle),C=Math.sin(tilt),S=Math.cos(tilt);
 const project=(x,y,z)=>{
  const dx=x-at[0],dy=y-at[1];
  return [w/2+scale*(A*dx+B*dy),h/2-scale*((A*dy-B*dx)*C+(z-at[2])*S)]
 };
 return {w,h,at,A,B,C,S,scale,project}
}
// Orthographic splats with depth testing. The atlas is cached, the closer view
// only projects blocks whose measured bounding boxes overlap its viewport.
const stops=[[-2,33,59,84],[-.13,36,68,95],[.10,71,110,137],[.35,85,155,182],
 [1.7,112,198,205],[4.2,95,188,156],[8,159,196,133],[15,233,183,107],[26,255,216,161]];
const palette=new Uint32Array(1401);
for(let i=0;i<palette.length;i++){
 const z=i*.02-2;
 let j=1;while(j<stops.length-1&&stops[j][0]<z)j++;
 const a=stops[j-1],b=stops[j],u=(z-a[0])/(b[0]-a[0]);
 const value=n=>Math.round(a[n]+u*(b[n]-a[n]));
 palette[i]=(255<<24)|(value(3)<<16)|(value(2)<<8)|value(1)
}
function surface(ctx,v,wide,preview=false){
 const {w,h,at,A,B,C,S,scale,project}=v;
 const img=ctx.createImageData(w,h),pixels=new Uint32Array(img.data.buffer);
 const depth=new Float32Array(w*h);depth.fill(-Infinity);pixels.fill(0xff1e1307);
 const ox=info.base[0]-at[0],oy=info.base[1]-at[1],oz=info.base[2]-at[2];
 const size=wide?1:Math.max(1,Math.min(5,Math.round(scale*.047))),left=size>>1;
 const side=4*(Math.abs(A)+Math.abs(B));
 for(const [first,end,x,y,lo,hi,ground] of info.blocks){
  const [mx,my]=project(x,y,(hi+lo)*.5);
  if(mx< -side*scale-size||mx>w+side*scale+size||Math.abs(my-h*.5)>h*.5+scale*(side*C+(hi-lo)*.5*S)+size)continue;
  const dz=at[2]-ground+2;
  for(let k=3*first;k<3*end;k+=preview?24:3){
   const X=cloud[k]*.01+ox,Y=cloud[k+1]*.01+oy,Z=cloud[k+2]*.01+oz;
   const d=A*Y-B*X,px=Math.floor(w*.5+scale*(A*X+B*Y))-left,py=Math.floor(h*.5-scale*(C*d+Z*S))-left;
   if(px<0||py<0||px>w-size||py>h-size)continue;
   const near=Z*C-d*S,atPixel=py*w+px,col=palette[Math.min(1400,Math.max(0,Math.round((Z+dz)*50)))];
   for(let sy=0;sy<size;sy++)for(let sx=0;sx<size;sx++){
    const p=atPixel+sy*w+sx;if(near<=depth[p])continue;
    depth[p]=near;pixels[p]=col
   }
  }
 }
 ctx.putImageData(img,0,0);
 ctx.fillStyle=wide?"#0813211f":"#0813213d";
 ctx.fillRect(0,0,w,h)
}
function line(ctx,points,color,width,dash=[]){
 if(points.length<2)return;
 ctx.beginPath();ctx.moveTo(...points[0]);for(let j=1;j<points.length;j++)ctx.lineTo(...points[j]);
 ctx.strokeStyle="#03101fbb";ctx.lineWidth=width+2;ctx.stroke();
 ctx.setLineDash(dash);ctx.strokeStyle=color;ctx.lineWidth=width;ctx.stroke();ctx.setLineDash([])
}
function dot(ctx,x,y,r,color,outline="#081520"){
 ctx.beginPath();ctx.arc(x,y,r,0,Math.PI*2);
 ctx.fillStyle=color;ctx.fill();ctx.strokeStyle=outline;ctx.lineWidth=1.4;ctx.stroke()
}
function ruler(ctx,v){
 const d=[.5,1,2,5,10,20,50,100,200].find(n=>n*v.scale>48)||200;
 const right=v.w-16,y=v.h-18;
 ctx.fillStyle="#061420cc";ctx.fillRect(right-d*v.scale-9,y-22,d*v.scale+18,34);
 ctx.fillStyle="#daebf8";ctx.font="12px system-ui";ctx.textAlign="right";ctx.fillText(d+" m",right,y-5);
 ctx.fillRect(right-d*v.scale,y,d*v.scale,1.5);
 for(const x of [right-d*v.scale,right])ctx.fillRect(x,y-2,1.5,6);
 ctx.textAlign="left"
}
"""

MOUNT = r"""
function mount(M){
 const F=M.frames,N=F.length;
 let i=0,run=false,start=0,base=0,drag,follow=true,angle=-1.43,tilt=.94,zoom=1,center=null;
 let atlas=null,positions=[],track=[],marks=[],atlasZoom=1,atlasDrag,settle,skipClick=false;
 let anchor=info.base.map((v,j)=>(v+info.high[j])/2);
 const layer=document.createElement("canvas"),ctx=overview.getContext("2d");
 $("objects").length=1;$("objects").hidden=true;$("bar").value=0;$("readout").textContent="";
 $("follow").textContent="固定视野";
 const actors=M.actors.map(([x,y,yaw,l,w,h,type],k)=>({x,y,yaw,l,w,h,type,z:height(M.objects[k].s_m)}));
 for(const f of F)f.z=height(f.s);
"""

SCENE = r"""
 function buildAtlas(preview=false){
  clearTimeout(settle);
  const w=layer.width=overview.width=overview.clientWidth,h=layer.height=overview.height=overview.clientHeight;
  const low=info.base,high=info.high;
  atlas=camera(layer,anchor,0,Math.PI/2,
               atlasZoom*Math.min((w-12)/(high[0]-low[0]),(h-24)/(high[1]-low[1])));
  const bg=layer.getContext("2d"),project=atlas.project;
  surface(bg,atlas,true,preview);
  positions=route.map(p=>project(p[0],p[1],p[3]));
  marks=actors.map(o=>project(o.x,o.y,o.z));
  track=F.map(f=>project(f.x,f.y,f.z));
  line(bg,positions,"#ffcd63",1.8,[5,4]);
  $("fit").hidden=atlasZoom===1;
  if(atlasZoom===1)ruler(bg,atlas);
  if(preview)settle=setTimeout(()=>{buildAtlas();drawAtlas(F[i])},130)
 }
 function drawAtlas(f){
  ctx.drawImage(layer,0,0);
  const points=[];
  for(let j=0;j<i;j+=12)points.push(track[j]);
  points.push(track[i]);line(ctx,points,"#bca5ff",2.1);
  for(let j=0;j<marks.length;j++){
   const [x,y]=marks[j],o=M.objects[j];
   dot(ctx,x,y,4.3,"#ff515d",Math.abs(o.s_m-f.s)<9?"white":"#4b1928")
  }
  const [x,y]=track[i],a=-f.yaw;
  dot(ctx,x,y,12,"#24efe141","#a2fff4");
  ctx.save();ctx.translate(x,y);ctx.rotate(a);
  ctx.beginPath();ctx.moveTo(10,0);ctx.lineTo(-7,-6);ctx.lineTo(-4,0);ctx.lineTo(-7,6);ctx.closePath();
  ctx.fillStyle="#ecfffe";ctx.fill();ctx.strokeStyle="#072431";ctx.lineWidth=1.5;ctx.stroke();ctx.restore()
 }
 function drawActor(o,v,k){
  const {project:p,scale}=v,ca=Math.cos(o.yaw),sa=Math.sin(o.yaw);
  const point=(a,b,z)=>p(o.x+a*ca-b*sa,o.y+a*sa+b*ca,o.z+z);
  const [x,y]=point(0,0,o.h);
  if(x< -50||y< -50||x>v.w+50||y>v.h+50)return;
  function face(vertices,color){
   g.beginPath();for(const v of vertices)g.lineTo(...v);g.closePath();
   g.fillStyle=color;g.fill();g.lineWidth=1;g.strokeStyle="#7a1c32";g.stroke()
  }
  if(scale<16){dot(g,x,y,4.5,"#ff4857");return}
  if(o.type==="cone"){
   for(let t=0;t<2*Math.PI;t+=Math.PI/8){
    const rim=r=>point(.5*o.l*Math.cos(r),.5*o.w*Math.sin(r),0);
    face([rim(t),rim(t+Math.PI/8),[x,y]],"#ff4959")
   }
  }else{
   const corners=[[-1,-1],[1,-1],[1,1],[-1,1]];
   const ring=z=>corners.map(([a,b])=>point(a*o.l/2,b*o.w/2,z));
   const low=ring(0),high=ring(o.h);
   for(let j=0;j<4;j++){const m=(j+1)%4;face([low[j],low[m],high[m],high[j]],"#ce263e")}
   face(high,"#ff515c")
  }
  const topY=Math.min(y-8,point(0,0,0)[1]-12);
  g.fillStyle="#401923ee";g.fillRect(x-17,topY-21,34,19);
  g.textAlign="center";g.fillStyle="#ffbdc3";g.font="bold 12px system-ui";g.fillText("#"+(k+1),x,topY-7);g.textAlign="left"
 }
 function detail(f){
  const ca=Math.cos(f.yaw),sa=Math.sin(f.yaw);
  if(follow||!center)center=[f.x+ca*1.4,f.y+sa*1.4,f.z];
  const v=camera(c,center,angle,tilt,zoom*Math.min(c.width/18,c.height/13)),proj=v.project;
  surface(g,v,false);
  line(g,route.map(p=>proj(p[0],p[1],p[3])),"#ffce54",2.8,[10,7]);
  const past=[];
  for(let j=0;j<i;j+=3)past.push(proj(F[j].x,F[j].y,F[j].z));
  past.push(proj(f.x,f.y,f.z));
  line(g,past,"#bba0ff",3);
  if(f.plan!=="UNAVAILABLE"){
   let s=f.s,last=[f.x,f.y];
   const plan=f.path.map(([x,y])=>{
    s+=Math.hypot(x-last[0],y-last[1]);last=[x,y];
    return proj(x,y,height(s)+.04)
   });
   line(g,plan,"#50ffbf",4)
  }
  actors.forEach((o,j)=>drawActor(o,v,j));
  const pt=(x,y,z)=>[f.x+ca*x-sa*y,f.y+sa*x+ca*y,f.z+z];
  if(v.scale<18){dot(g,...proj(f.x,f.y,f.z),6,"#60ffef","#fff")}
  else{
"""

END_SCENE = r"""
  }
  ruler(g,v);
  $("focus").textContent=(follow?"随车平移":"固定视野")+" · "+(c.width/v.scale).toFixed(1)+" m";
 }
 function show(k){i=Math.max(0,Math.min(k,N-1));draw()}
 function draw(){
  if(!atlas)return;
  const f=F[i];drawAtlas(f);
  if(c.clientWidth)detail(f);
"""

EVENTS = r"""
 function setFollow(value){follow=value;$("follow").textContent=follow?"固定视野":"回到车辆"}
 $("reset").onclick=()=>{angle=-1.43;tilt=.94;zoom=1;setFollow(true);draw()};
 $("top").onclick=()=>{angle=0;tilt=Math.PI/2;setFollow(true);draw()};
 $("follow").onclick=()=>{setFollow(!follow);draw()};
 $("expand").onclick=()=>{
  const big=$("viewports").classList.toggle("big");
  $("expand").textContent=big?"返回双图":"放大全图"
 };
 function pick(e){
  const x=e.offsetX,y=e.offsetY;
  const j=marks.findIndex(p=>Math.hypot(p[0]-x,p[1]-y)<8);
  if(j>=0)return {k:+$("objects").options[j+1].value,id:j+1};
  let nearest=14,index=-1;
  positions.forEach(([a,b],n)=>{const d=Math.hypot(a-x,b-y);if(d<nearest){nearest=d;index=n}});
  if(index<0)return null;
  const s=route[index][2];
  return {k:F.findIndex(f=>f.s>=s)}
 }
 const tip=$("tip"),guide=tip.textContent="点红色标记看绕行，点路线跳转";
 function fitAtlas(){
  atlasZoom=1;anchor=info.base.map((v,j)=>(v+info.high[j])/2);
  buildAtlas();drawAtlas(F[i])
 }
 $("fit").onclick=fitAtlas;
 overview.onwheel=e=>{
  e.preventDefault();
  const next=Math.max(1,Math.min(20,atlasZoom*Math.exp(-e.deltaY*.0018)));
  if(next===1){fitAtlas();return}
  const delta=(1-atlasZoom/next)/atlas.scale;
  anchor=[anchor[0]+(e.offsetX-atlas.w/2)*delta,anchor[1]-(e.offsetY-atlas.h/2)*delta,anchor[2]];
  atlasZoom=next;buildAtlas(true);drawAtlas(F[i])
 };
 overview.onpointerdown=e=>{
  skipClick=false;
  if(atlasZoom>1){overview.setPointerCapture(e.pointerId);atlasDrag=[e.offsetX,e.offsetY,...anchor]}
 };
 overview.onlostpointercapture=()=>atlasDrag=null;
 overview.onpointermove=e=>{
  if(atlasDrag){
   const dx=e.offsetX-atlasDrag[0],dy=e.offsetY-atlasDrag[1];
   if(Math.hypot(dx,dy)>3)skipClick=true;
   anchor=[atlasDrag[2]-dx/atlas.scale,atlasDrag[3]+dy/atlas.scale,atlasDrag[4]];
   buildAtlas(true);drawAtlas(F[i]);return
  }
  const p=pick(e);
  tip.textContent=p?(p.id?"障碍 #"+p.id+" · ":"")+(p.k<0?"未到达":F[p.k].s.toFixed(1)+" m · 点击跳转"):guide
 };
 overview.onpointerleave=()=>tip.textContent=guide;
 overview.onclick=e=>{
  if(skipClick)return;
  const p=pick(e);if(!p||p.k<0)return;
  if($("viewports").classList.contains("big"))$("expand").click();
  pause();setFollow(true);show(p.k)
 };
 c.oncontextmenu=e=>e.preventDefault();
 c.onpointerdown=e=>{
  c.setPointerCapture(e.pointerId);
  const pan=e.button===2||e.shiftKey;
  if(pan)setFollow(false);
  drag={x:e.clientX,y:e.clientY,pan,angle,tilt,center:center.slice()}
 };
 c.onpointermove=e=>{
  if(!drag)return;
  const x=e.clientX-drag.x,y=e.clientY-drag.y;
  if(drag.pan){
   const scale=zoom*Math.min(c.width/18,c.height/13),u=-x/scale,d=y/(scale*Math.sin(tilt));
   center=[drag.center[0]+u*Math.cos(angle)-d*Math.sin(angle),
           drag.center[1]+u*Math.sin(angle)+d*Math.cos(angle),drag.center[2]]
  }else{
   angle=drag.angle-x*.006;tilt=Math.max(.18,Math.min(Math.PI/2,drag.tilt+y*.006))
  }
  draw()
 };
 c.onlostpointercapture=()=>drag=null;
 c.onwheel=e=>{e.preventDefault();zoom=Math.max(.12,Math.min(5,zoom*Math.exp(-e.deltaY*.0015)));draw()};
 const resize=new ResizeObserver(()=>{
  if(overview.width!==overview.clientWidth||overview.height!==overview.clientHeight)buildAtlas();
  c.width=c.clientWidth;c.height=c.clientHeight;draw()
 });
 resize.observe(overview);resize.observe(c);
 buildAtlas();c.width=c.clientWidth;c.height=c.clientHeight;
"""

END = r"""
 return {dispose(){pause();clearTimeout(settle);resize.disconnect();chartObserver?.disconnect()},
         show,frame:()=>i,frameCount:N}
}
function failed(e){
 console.error(e);loading.hidden=false;
 loading.textContent="地图载入失败，请确认文件完整，并用支持解压缩的新版 Chrome 或 Edge 打开。"
}
async function select(index){
 const id=++serial;
 current?.dispose();current=null;
 loading.hidden=false;
 try{
  const data=await inflate(D.runs[index].data);
  if(id!==serial)return;
  const M=JSON.parse(new TextDecoder().decode(data));
  current=mount(M);loading.hidden=true
 }catch(e){if(id===serial)failed(e)}
}
async function start(){
 document.title="AutoRacer · "+info.map+" · 地图回放";
 $("count").textContent=(info.count/1e4).toFixed(1)+" 万点";
 D.runs.forEach((r,k)=>$("run").add(new Option("行程 "+String(k+1).padStart(2,"0")+"  ·  "+r.seed+"  ·  "+(r.ok?"完成":"中止"),k)));
 $("run").onchange=e=>select(+e.target.value);
 cloud=new Uint16Array(await inflate(D.cloud));D.cloud=null;
 if(cloud.length!==3*info.count)throw Error("invalid map size");
 await select(0)
}
start().catch(failed);
</script></html>
"""
