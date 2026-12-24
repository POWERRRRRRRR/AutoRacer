"""Offline viewers for the measured CarMaker trace and C32 display copy."""

import base64
import csv
import html
import json
import math
import zipfile
import zlib
from pathlib import Path

from autoracer.common import file_hash

from .field_course import COUNT, PREVIEW, VARIANTS, directory
from .scenes import MAPS, SCENES

ROOT = Path(__file__).resolve().parents[2]
FRAMES_PER_PART = 160
INLINE_LIMIT = 32 * 1024 * 1024
NAMES = dict(
    zip(
        SCENES,
        (
            "五人堵路",
            "单锥桶",
            "路中站立",
            "横穿后留在路侧",
            "四人提前让路",
            "错位双锥桶",
            "路侧行人",
            "延迟横穿",
            "错位双箱 · 右左",
            "错位双箱 · 左右",
            "左侧双箱",
            "右侧双箱",
            "宽口夹道",
            "右侧单箱",
            "横穿离开",
            "中央箱移除",
            "横穿后停留",
            "迎面接近",
            "窄口夹道",
            "横向封路",
            "中央单箱",
            "左侧单箱",
            "前后遮挡",
            "左侧单箱复测",
            "连续三箱",
            "第二箱延迟出现",
            "近距离横穿",
            "空路对照",
            "停车等待让路",
            "路侧迎面行走",
        ),
        strict=True,
    )
)
LABEL = {
    "v2_1": "Indoor v2_1",
    "v2": "Indoor v2",
    "wangu": "Wangu",
    "site2": "学校 Site2",
}
OUTCOME = {
    "finished": "系统确认终点停车",
    "reached": "到达目标里程",
    "fault": "故障中止",
    "planned_stop": "计划停车",
    "held": "连续停留超过 5 秒",
    "not_ready": "未就绪",
    "no_departure": "未起步",
    "command_range": "指令越界",
    "timing": "时序异常",
    "unexpected_progress": "未满足动作要求",
    "timeout": "超时",
    "contact": "发生接触",
    "incomplete": "中断",
}


def trial_detail(report):
    variant = report["variant"]
    description = {
        "field": "历史速度与控制参数接入避障",
        "field-local": "仅修正起步判断",
        "field-preview": "局部视距限速试验",
        "field-hold": "视距限速和仿真停车位置保持，车模假设未经实测",
        "field-width": "Wangu 每侧 1 米假设试验，未实测道路边界",
    }[variant]
    if variant in PREVIEW:
        description += " · 局部目标约 1.16 m/s"
    return description + f" · 控制器平滑窗口 {report['window']} · 种子 {report['seed']}"


def verified_layout(folder, report):
    path = folder / "layout.json"
    if path.is_symlink() or file_hash(path) != report["layout_sha256"]:
        raise ValueError("changed obstacle layout")
    items = json.loads(path.read_bytes())
    expected = COUNT[report["map"]] if report["scene"] == "random" else 0
    if len(items) != expected or [item["id"] for item in items] != list(range(1, expected + 1)):
        raise ValueError("missing or reordered obstacle")
    if report["outcome"] not in ("no_departure", "not_ready"):
        for item, stats in zip(items, report["objects"], strict=True):
            if (item["id"], item["s_m"]) != (stats["id"], stats["s_m"]):
                raise ValueError("inconsistent obstacle result")
    return items


def write_objects(path, reports):
    """Only geometry and observed results. Never promote an unreached object to a success."""
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.writer(f)
        scores = ("first_seen_s", "seen", "gap_m", "bypass_seen", "passed", "pass_s",
                  "rejoined", "rejoin_s", "offset_at_object_m", "offset_at_pass_m")
        writer.writerow(["trial", "map", "variant", "seed", "id", "s_m", "offset_m", "x_m", "y_m",
                         "yaw_rad", "length_m", "width_m", "height_m", "kind", *scores])
        for report in reports:
            folder = ROOT / report["evidence"]
            stats = {item["id"]: item for item in report.get("objects", [])}
            for item in verified_layout(folder, report):
                result = stats.get(item["id"], {})
                writer.writerow([folder.name, report["map"], report["variant"], report["seed"],
                                 item["id"], item["s_m"], item["offset_m"], *item["actor"],
                                 *(result.get(key) for key in scores)])


STYLE = """
*{box-sizing:border-box}body{margin:0;color:#e1edf8;background:#08131f;font:15px system-ui,sans-serif}
main{max-width:1280px;margin:auto;padding:18px}header,footer,nav{display:flex;gap:14px;align-items:center;flex-wrap:wrap}
header{padding:2px 0 15px;border-bottom:1px solid #2b4358}b,a{color:#60eed3}header b{font:italic 700 22px Arial}
button,select,a{background:#122438;border:1px solid #314760;padding:8px 13px;color:#e1edf8;border-radius:7px;cursor:pointer;text-decoration:none}
button:hover,a:hover,select:hover{border-color:#60eed3}small,p{color:#9bb5cf}small{font-size:13px}
button:disabled{opacity:.45;cursor:default}p{margin:10px 0}#stats{font-variant-numeric:tabular-nums}
canvas{width:100%;height:clamp(340px,64vh,850px);display:block;touch-action:none;cursor:grab}
.long #scene{height:clamp(320px,53vh,780px)}
#history{border-top:1px solid #2b4358;padding:6px 0 4px}
#history>div{display:flex;flex-wrap:wrap;align-items:center;gap:15px;font-size:13px;color:#bdd3e6}
#readout{margin-left:auto;color:#65edd5;font-variant-numeric:tabular-nums}
#speed{height:65px;cursor:crosshair;touch-action:pan-y}
nav{border-top:1px solid #2b4358;padding:14px 0}input{accent-color:#60eed3;flex:1;min-width:130px}
footer{padding-top:8px;font-variant-numeric:tabular-nums}table{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums}
td,th{border-bottom:1px solid #21364a;text-align:left;padding:9px 5px;min-width:130px}td a{display:block}
th{position:sticky;top:0;background:#11243a}.ok{color:#60eed3}.bad{color:#ff9784}
h2{margin-bottom:6px}span{font-variant-numeric:tabular-nums}
.grid{overflow:auto;max-height:72vh}.grid a:hover{background:#183249}.grid td a{min-height:72px}
.grid td:first-child{min-width:175px}.grid td:not(:first-child){min-width:252px}
tbody[data-filter=pass] tr:not(:first-child):not(.pass),tbody[data-filter=move] tr:not(:first-child):not(.move),
tbody[data-filter=fault] tr:not(:first-child):not(.fault){display:none}
"""
HEAD = (
    '<!doctype html><html lang="zh"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>AutoRacer · CarMaker</title><style>'
    + STYLE
    + "</style><main>"
)
PANEL = """<nav><button id="play">播放</button><button id="home">从头</button><button id="end">末帧</button>
<input aria-label="进度" type="range" id="bar" min="0" value="0"><span id="time"></span>
<select aria-label="倍速" id="rate"><option>0.5</option><option selected>1</option><option>2</option><option>4</option><option>8</option></select>×
<select aria-label="障碍位置" id="objects" hidden><option value="">跳到障碍前</option></select>
<button id="top">俯视</button><button id="reset">复位</button>
<button id="maneuver">首次绕行</button><button id="jump">首次异常</button></nav>
<section id="history" hidden>
<div>全程车速 · m/s <span id="markers" style="color:#ffc952">│ 预置障碍位置</span>
<span>点击曲线定位</span><span id="readout"></span></div>
<canvas id="speed" aria-label="按时间查看实测车速"></canvas></section>
<footer><b id="state"></b><span id="stats"></span><span style="color:#ff535c">● 障碍物</span>
<span style="color:#ffc952">┄ 原始路线</span><span style="color:#55eeb8">━ 当前规划</span>
<span style="color:#ad9cff">━ 行驶轨迹</span></footer>
"""

SETUP = """$("title").textContent=M.title;$("result").textContent=M.status;$("result").className=M.ok?"ok":"bad";
$("note").textContent=M.note;$("bar").max=N-1;$("jump").disabled=M.fail<0;
const bypass=F.findIndex(f=>f.plan==="BYPASS");
$("maneuver").disabled=bypass<0;
for(const o of M.objects){
 const k=F.findIndex(f=>f.s>=o.s_m-8);
 const result=o.rejoined?(o.seen>=2&&o.gap_m>.10?"已通过并回线":"观测或间距未达标"):o.passed?"未按时回线":k<0?"未到达":"未通过";
 const opt=new Option("#"+o.id+" · "+o.s_m.toFixed(1)+" m · "+result,k);
 opt.disabled=k<0;$("objects").add(opt);$("objects").hidden=false
}
$("objects").onchange=e=>{if(e.target.value!==""){pause();show(+e.target.value)}};
"""

SPEED = """// The recorded speed curve is static. Cache it on resize and only
// repaint the cursor when playing, including at 8x speed.
const trace=$("speed"),plot=document.createElement("canvas");
function timeX(k){return 38+(trace.width-44)*k/(N-1)}
function speedCursor(){
 if(!plot.width||$("history").hidden)return;
 const ctx=trace.getContext("2d");
 ctx.drawImage(plot,0,0);
 ctx.fillStyle="#f7fbff";ctx.fillRect(timeX(i)-1,1,2,trace.height-3)
}
let chartObserver;
if(M.historical&&N>1){
 document.body.classList.add("long");$("history").hidden=false;$("markers").hidden=!M.objects.length;
 chartObserver=new ResizeObserver(()=>{
  trace.width=plot.width=trace.clientWidth;trace.height=plot.height=trace.clientHeight;
  if(trace.width<50||trace.height<20)return;
  const ctx=plot.getContext("2d"),h=trace.height,top=Math.ceil(F.reduce((n,f)=>Math.max(n,f.v),.1)*5)/5;
  const y=v=>h-8-Math.max(0,v)*(h-15)/top;
  ctx.fillStyle="#08131f";ctx.fillRect(0,0,plot.width,h);
  ctx.font="12px system-ui";
  for(const v of [top,top/2,0]){
   ctx.fillStyle="#264052";ctx.fillRect(38,y(v),trace.width-44,1);
   ctx.fillStyle="#91aabd";ctx.fillText(v.toFixed(1),3,y(v)+4)
  }
  ctx.fillStyle="#ffc952";
  for(const o of M.objects){
   const k=F.findIndex(f=>f.s>=o.s_m);
   if(k>=0)ctx.fillRect(timeX(k),h-16,2,13)
  }
  ctx.strokeStyle="#5cdcca";ctx.lineWidth=1.7;ctx.beginPath();
  F.forEach((f,k)=>ctx.lineTo(timeX(k),y(f.v)));ctx.stroke();
  if(M.fail>=0){ctx.fillStyle="#ff795b";ctx.fillRect(timeX(M.fail),0,2,h)}
  speedCursor()
 });chartObserver.observe(trace);
 const sampleAt=e=>Math.max(0,Math.min(N-1,Math.round((e.offsetX-38)*(N-1)/Math.max(1,trace.width-44))));
 trace.onpointermove=e=>{
  const f=F[sampleAt(e)];
  $("readout").textContent=f.t.toFixed(2)+" s　"+f.s.toFixed(2)+" m　"+f.v.toFixed(2)+" m/s"
 };
 trace.onpointerleave=()=>{$("readout").textContent=""};
 trace.onclick=e=>{pause();show(sampleAt(e))}
}
"""

CAR = """ function poly(v,color){g.fillStyle=color;g.beginPath();v.forEach(p=>g.lineTo(...proj(...p)));g.closePath();g.fill()}
 function body(x,y,l,w,z,h,color){
   const corners=[[x,y],[x,y+w],[x+l,y+w],[x+l,y]],bottom=corners.map(p=>pt(...p,z)),upper=corners.map(p=>pt(...p,z+h));
   for(let k=0;k<4;k++){const n=(k+1)%4;poly([bottom[k],bottom[n],upper[n],upper[k]],"#344d66")}
   poly(upper,color)
 }
 for(let x of [-.08,.52])for(let y of [-.30,.20])body(x,y,.16,.10,0,.15,"#142638");
 body(-.13,-.23,.88,.46,.08,.12,"#f3f7fc");body(.035,-.20,.5,.40,.2,.065,"#24506a");
 body(.13,-.16,.30,.32,.265,.05,"#ddf6ff");body(.54,-.07,.16,.14,.2,.01,"#0fc2a8");
 body(.22,-.06,.12,.12,.315,.04,"#102539");
"""

READOUT = """ $("time").textContent=f.t.toFixed(2)+" / "+F[N-1].t.toFixed(2)+" s";
 $("state").textContent=f.mode+" · "+f.plan;
 $("state").className=(f.mode==="ACTIVE"&&f.plan!=="UNAVAILABLE"||f.arrived&&["STOPPING","FINISHED"].includes(f.mode))?"ok":"bad";
 const lateral=Number.isFinite(f.offset)?"   ·   "+(Math.abs(f.offset)<.005?"在线上":(f.offset>0?"偏左 ":"偏右 ")+Math.abs(f.offset).toFixed(2)+" m"):"";
 $("stats").textContent="车速 "+f.v.toFixed(3)+" m/s   ·   门控指令 "+f.cmd.toFixed(2)+" m/s   ·   里程 "+f.s.toFixed(2)+" m"+lateral+"   ·   "+f.reason;
 let nearby=0;
 for(let j=0;j<M.objects.length;j++){
   const d=f.s-M.objects[j].s_m;
   if(d>=-8&&d<=9)nearby=j+1
 }
 if($("objects").selectedIndex!==nearby)$("objects").selectedIndex=nearby;
 $("bar").value=i;
 speedCursor();
"""

PLAYER = """let generation=0;
function pause(){run=false;generation++;$("play").textContent="播放"}
async function step(t,id){
 if(!run||id!==generation)return;
 const k=Math.min(N-1,base+Math.floor(Math.max(0,t-start)*.02*Number($("rate").value)));
 if(k!==i)await show(k);
 if(!run||id!==generation)return;
 if(k===N-1)pause();else requestAnimationFrame(t=>step(t,id))
}
function play(){if(run)return pause();base=i===N-1?0:i;start=performance.now();run=true;
 const id=++generation;$("play").textContent="暂停";requestAnimationFrame(t=>step(t,id))}
$("play").onclick=play;$("jump").onclick=()=>{pause();show(M.fail)};
$("maneuver").onclick=()=>{pause();show(bypass)};
$("bar").oninput=e=>{pause();show(+e.target.value)};$("home").onclick=()=>{pause();show(0)};
$("end").onclick=()=>{pause();show(N-1)};
$("rate").onchange=()=>{base=i;start=performance.now()};
"""

KEYS = """document.onkeydown=e=>{if(e.code==="Space"){e.preventDefault();play()}else if(["ArrowLeft","ArrowRight"].includes(e.code)){e.preventDefault();pause();show(i+(e.code==="ArrowRight"?1:-1))}};
"""

NAVIGATE = """function navigate(){
 const match=/^#object-([0-9]+)$/.exec(location.hash);
 const frame=/^#frame-([0-9]+)$/.exec(location.hash);
 const index=match?M.objects.findIndex(o=>o.id===+match[1])+1:0;
 const opt=$("objects").options[index];
 pause();
 if(frame&&+frame[1]<N){show(+frame[1]);return}
 if(index&&opt&&!opt.disabled){$("objects").selectedIndex=index;show(+opt.value)}
 else show(location.hash==="#failure"&&M.fail>=0?M.fail:0)
}
window.onhashchange=navigate;navigate();
"""

VIEW = """
<header><b>AutoRacer</b><strong id="title"></strong><small>CarMaker 15.1 · 模拟定位 · C32 仿真</small>
<span style="margin-left:auto" id="result"></span></header>
<canvas id="scene"></canvas>
""" + PANEL + """<p id="note"></p><small>拖动旋转，滚轮缩放，方向键逐帧查看。点云仅展示当帧回波，每 5 点取 1 点，感知使用全帧。
红色由当前感知栅格标记。绿色线显示最近收到的规划，是否执行以门控和车速为准。</small>
</main><script>
const M=DATA;
const $=k=>document.getElementById(k),c=$("scene"),g=c.getContext("2d"),F=M.frames,N=F.length;
""" + SETUP + """let i=0,rot=-.26,tilt=.78,zoom=1.05,run=false,start=0,base=0,drag,seq=0,xyz=new Int16Array();
""" + SPEED + """const cache=new Map();
const segments=new Map();
window.c32LoadPart=(n,values)=>{const entry=segments.get(n);if(entry)entry.values=values};
function segment(n){
 if(segments.has(n))return segments.get(n).ready;
 const entry={};
 segments.set(n,entry);
 entry.ready=new Promise((resolve,reject)=>{
  const script=document.createElement("script");
  script.src=M.parts+"/"+n+".js";
  script.onerror=()=>{script.remove();segments.delete(n);reject(Error("回放数据分段缺失"))};
  script.onload=()=>{
   script.remove();
   if(!entry.values){segments.delete(n);reject(Error("回放数据分段损坏"));return}
   resolve(entry.values);
   for(const [m,v] of segments)if(v.values&&Math.abs(n-m)>1)segments.delete(m);
  };
  document.head.append(script)
 });
 return entry.ready
}
async function load(k){
 if(cache.has(k))return cache.get(k);
 const part=Math.floor(k/M.block);
 const cloud=M.parts?(await segment(part))[k%M.block]:F[k].cloud;
 if(M.parts&&k%M.block===M.block-12&&k+12<N)segment(part+1).catch(()=>{});
 const raw=Uint8Array.from(atob(cloud),b=>b.charCodeAt(0));
 const stream=new Blob([raw]).stream().pipeThrough(new DecompressionStream("deflate"));
 const arr=new Int16Array(await new Response(stream).arrayBuffer());
 if(cache.size>15)cache.delete(cache.keys().next().value);
 cache.set(k,arr);return arr
}
function draw(){
 const W=c.width,H=c.height,f=F[i],a=f.yaw,A=a+rot,C=Math.cos(A),S=Math.sin(A),U=Math.cos(tilt),V=Math.sin(tilt);
 const scale=H*1.24*zoom,ox=f.x+Math.cos(a)*.85,oy=f.y+Math.sin(a)*.85;
 g.fillStyle="#081523";g.fillRect(0,0,W,H);
 function proj(x,y,z=0){
   const dx=x-ox,dy=y-oy,d=dx*C+dy*S,s=scale/Math.max(.2,8+d*U-z*V);
   return [W*.5+(dx*S-dy*C)*s,H*.51-(d*V+z*U)*s]
 }
 function line(p,color,width,dashed=false){
   if(p.length<2)return;
   g.strokeStyle=color;g.lineWidth=width;g.setLineDash(dashed?[11,8]:[]);g.beginPath();
   for(let k=0;k<p.length;k++){const q=proj(...p[k]);if(!k)g.moveTo(...q);else g.lineTo(...q)}
   g.stroke();g.setLineDash([])
 }
 const ca=Math.cos(a),sa=Math.sin(a),pt=(x,y,z)=>[f.x+ca*x-sa*y,f.y+sa*x+ca*y,z];
 const dot=Math.max(1.7,H/220);
 for(let j=0;j<xyz.length;j+=3){
   let z=xyz[j+2],hit=z>5000;
   const [u,v]=proj(...pt(.28+xyz[j]/1000,xyz[j+1]/1000,.3465+(hit?z-10000:z)/1000));
   const r=hit?dot*1.55:dot;
   g.fillStyle=hit?"#ff303e":"#68a4cd";g.fillRect(u,v,r,r)
 }
 line(M.route.filter(p=>p[2]>=f.s-4&&p[2]<=f.s+8).map(p=>p.slice(0,2)),"#ffc952",3,true);
 line(F.slice(Math.max(0,i-50),i+1).map(r=>[r.x,r.y]),"#ad9cff",3);
 if(f.plan!=="UNAVAILABLE")line(f.path,"#55eeb8",4);
""" + CAR + """ g.fillStyle="#a1c1dc";g.font="14px system-ui";g.fillText("360° × 32    /    #"+(i+1)+"    /    "+f.n+" 点",17,27);
""" + READOUT + """}
async function show(k){const id=++seq;k=Math.max(0,Math.min(k,N-1));
 try{const a=await load(k);if(id===seq){xyz=a;i=k;draw()}}
 catch(e){if(id===seq){pause();$("note").textContent="无法解码，请解压完整目录后用新版 Chrome 或 Edge 打开。"}}}
""" + PLAYER + """$("reset").onclick=()=>{rot=-.26;tilt=.78;zoom=1.05;draw()};$("top").onclick=()=>{rot=0;tilt=Math.PI/2;zoom=.82;draw()};
c.onpointerdown=e=>{c.setPointerCapture(e.pointerId);drag=[e.clientX,e.clientY,rot,tilt]};
c.onpointermove=e=>{if(drag){rot=drag[2]-(e.clientX-drag[0])*.006;tilt=Math.max(.35,Math.min(1.57,drag[3]+(e.clientY-drag[1])*.006));draw()}};
c.onlostpointercapture=()=>drag=null;c.onwheel=e=>{e.preventDefault();zoom=Math.max(.5,Math.min(3,zoom*Math.exp(-e.deltaY*.001)));draw()};
""" + KEYS + """new ResizeObserver(()=>{c.width=c.clientWidth;c.height=c.clientHeight;draw()}).observe(c);
""" + NAVIGATE + """</script></html>
"""


def describe(report):
    reason = report.get("first_error")
    if reason == "NO_VERIFIED_STOPPING_PATH":
        reason = "无法验证停车路径"
    elif reason == "NO_POSITIVE_FOLLOW":
        reference = report.get("reference_mps")
        proposed = report.get("proposed_mps")
        if reference and proposed and reference[0] > 0. and proposed[0] == 0.:
            reason = "主规划请求起步，避障输出为零"
        else:
            reason = "未获得可起步的跟车轨迹"
    elif reason == "EMERGENCY_COMMAND":
        reason = "触发急停指令"
    elif reason == "EXPIRED_DURING_PLAN":
        reason = "规划期间输入过期"
    elif reason == "PLANNING_DEADLINE":
        reason = "规划超时"
    if not reason and not report["passed"]:
        if report.get("first_contact_s"):
            reason = "碰撞或余量不足"
        elif report.get("overspeed_s"):
            reason = f"车速超过 {report.get('max_speed_mps', 0.5)} m/s"
        elif report.get("invalid_scans"):
            reason = "地面分割失效"
        elif report.get("outcome") == "finished" and report.get("objects"):
            reason = "逐障碍验收未全部通过"
        elif report.get("detections", 2) < 2 and report["scene"] != "clear":
            reason = "未确认障碍观测"
    detail = ""
    if report["outcome"] in ("fault", "timing", "held", "timeout", "contact", "command_range"):
        # A failed plan ends the simulation immediately. Display the measured
        # plant speed, never infer a completed stop from a zero-speed command.
        v = report.get("end_speed_mps")
        if type(v) in (float, int) and math.isfinite(v):
            detail = f" · 末帧仍在行驶 {abs(v):.3f} m/s" if abs(v) > .01 else " · 末帧车速接近零"
        if report["outcome"] == "held":
            detail += " · 尚不能据此判定封路"
    return (
        ("通过" if report["passed"] else "未通过")
        + " · "
        + OUTCOME.get(report["outcome"], "未完成")
        + (" · " + reason if reason else "")
        + detail
    )


def _display_data(folder, report, output):
    """Read the verified trial once. Map displays need no scan payload or sidecars."""
    route = MAPS[report["map"]]
    filename = f"courses/{route}/course.csv"
    historical = report["variant"] in VARIANTS
    if historical:
        filename = directory(report["map"]) + "/course/course.csv"
        layout = verified_layout(folder, report)
    if file_hash(folder / "inputs.json") != report["local_sha256"]:
        raise ValueError("unverified input manifest")
    manifest = json.loads((folder / "inputs.json").read_text())
    if file_hash(ROOT / filename) != manifest[filename]:
        raise ValueError("route changed after recording")
    trace = folder / "trace.jsonl"
    if report.get("trace_sha256") and file_hash(trace) != report["trace_sha256"]:
        raise ValueError("changed simulation frames")
    frames, parts, block = [], [], []
    parts_dir = None
    if output is not None and historical and trace.stat().st_size > INLINE_LIMIT:
        parts_dir = output.parent / (output.stem + ".cloud")
        if parts_dir.is_symlink():
            raise ValueError("invalid display folder")
        parts_dir.mkdir(exist_ok=True)

    def flush():
        if not block:
            return
        n = len(parts)
        part = parts_dir / f"{n}.js"
        if part.is_symlink():
            raise ValueError("invalid display part")
        part.write_text(f"c32LoadPart({n}," + json.dumps(block, separators=(",", ":")) + ");")
        parts.append(part)
        block.clear()

    failure = -1
    last = {}
    with trace.open() as stream:
        for k, row in enumerate(stream):
            sample, item = json.loads(row)
            if historical and k == 0 and item.get("layout") != layout:
                raise ValueError("recorded layout mismatch")
            if last or abs(sample[0] - k * 0.05) >= 0.002:
                raise ValueError("discontinuous simulation clock")
            last = item.get("result", {})
            if "scan" not in item:
                if k or last.get("outcome") not in ("not_ready", "no_departure"):
                    raise ValueError("missing scan during motion")
                continue
            scan = item["scan"]
            if output is None:
                scan.pop("cloud", None)
            elif parts_dir:
                block.append(scan.pop("cloud"))
                if len(block) == FRAMES_PER_PART:
                    flush()
            if failure < 0 and (
                (item["mode"] != "ACTIVE" and not (item.get("arrived") and item["mode"] in ("STOPPING", "FINISHED")))
                or item["plan"] == "UNAVAILABLE"
                or any(item["contacts"].values())
                or sample[7] > report.get("max_speed_mps", 0.5)
                or scan["floor"] != "OBSERVED"
                or report.get("fault_t") == sample[0]
                or report.get("held_at") == sample[0]
                or (last and not report["passed"])
            ):
                failure = len(frames)
            frames.append(
                dict(
                    x=item["at"][0],
                    y=item["at"][1],
                    yaw=item["yaw"],
                    s=item["s"],
                    offset=item.get("offset"),
                    v=sample[4],
                    cmd=item["command"][0],
                    t=sample[0],
                    cloud=scan.get("cloud"),
                    n=scan["returns"],
                    mode=item["mode"],
                    arrived=item.get("arrived", False),
                    plan=item["plan"],
                    path=item["path"],
                    reason=item["gate"] if item["mode"] != "ACTIVE" else item["reason"],
                )
            )
    flush()
    if not last or any(report.get(k) != v for k, v in last.items()):
        raise ValueError("missing or inconsistent final result")
    title = LABEL[report["map"]] + " · " + NAMES.get(report["scene"], "全程预置静态障碍")
    note = folder.name + " · " + report["variant"] + " · 仿真专用"
    if report.get("fault_t") is not None:
        note += f" · {report['fault_t']:.2f} s 首次故障 {report['first_error']}"
    if report.get("held_at") is not None:
        note += f" · {report['held_at']:.2f} s 停留超时"
    if historical:
        note += f" · 实跑路线 {report['target_m']:.2f} m · 限速 {report['max_speed_mps']} m/s"
        note += " · " + trial_detail(report)
        if report.get("parked") and report.get("terminal") == "STOP_CONFIRMED":
            note += f" · 驻车已确认，终点距离 {report['goal_error_m']:.2f} m"
    elif report["map"] == "wangu":
        note += " · 路线清单与当前地图的三项摘要不一致"
    if not frames:
        if output is None:
            raise ValueError("no recorded driving frames")
        detail = ""
        if historical and report.get("reference_mps") and report.get("proposed_mps"):
            detail = (
                f"<p>主规划首点 {report['reference_mps'][0]:.2f} m/s"
                f"　·　避障输出首点 {report['proposed_mps'][0]:.2f} m/s"
                f"　·　起步扫描 {report['startup_scan']['returns']:,} 点</p>"
            )
        output.write_text(
            HEAD
            + "<h2>"
            + html.escape(title)
            + "</h2><p>"
            + html.escape(describe(report))
            + "</p>本次未产生行驶帧。"
            + detail
            + "<p>"
            + html.escape(note)
            + "</p></main></html>"
        )
        return None, []
    with (ROOT / filename).open() as f:
        points = [
            [float(r[k]) for k in ("x", "y", "s")]
            for r in csv.DictReader(f)
            if float(r["s"]) <= report["target_m"] + 10
        ]
    data = dict(
        route=points, historical=historical, objects=report.get("objects", []),
        parts=parts_dir.name if parts_dir else None, block=FRAMES_PER_PART, frames=frames,
        title=title, note=note, fail=failure, status=describe(report), ok=report["passed"],
    )
    if output is None:
        data["actors"] = [row["actor"] for row in layout]
        data["seed"] = report["seed"]
    return data, parts


def _payload(data):
    return json.dumps(data, allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")


def write_replay(folder, report, output):
    data, parts = _display_data(folder, report, output)
    if data is not None:
        output.write_text(HEAD + VIEW.replace("DATA", _payload(data), 1))
    return parts


def gallery(group, reports):
    """Include only the generated entries and their corresponding display parts."""
    out = group / "replays"
    out.mkdir(exist_ok=True)
    table = {}
    parts = []
    for r in reports:
        folder = ROOT / r["evidence"]
        if (
            folder.resolve().parent != ROOT / "dist/indoor"
            or json.loads((folder / "report.json").read_text()) != r
        ):
            raise ValueError("unverified trial report")
        path = out / (folder.name + ".html")
        if (r["map"], r["scene"]) in table:
            raise ValueError("duplicate test")
        tmp = path.with_suffix(".tmp")
        parts.extend(write_replay(folder, r, tmp))
        tmp.replace(path)
        table[r["map"], r["scene"]] = (r, path.name)
    maps = [m for m in LABEL if any(k[0] == m for k in table)]
    historical = all(r["variant"] in VARIANTS for r in reports)
    if historical:
        if len({(r["variant"], r["window"], r["seed"]) for r in reports}) != 1:
            raise ValueError("inconsistent outdoor comparison")
        write_objects(out / "obstacles.csv", reports)
        description = (
            f"实跑路线全程试验 · {trial_detail(reports[0])} · 历史限速 4.3 m/s。"
            "空路保留地图中的立面。随机组起步前已放好静态障碍，未到达的摆位不计作绕过。"
        )
        evaluation = "只有全程通过、无故障、保持余量且系统在终点确认停车才通过。"
    else:
        description = "每张地图仅测局部路段。"
        evaluation = "故障停车和停留超时均算失败。已进入绕行不代表已完成。左侧单箱复测使用相同摆位。"
    sections = [
        HEAD,
        "<header><b>AutoRacer</b>CarMaker 15.1　/　C32 仿真　/　离线回放</header>",
        f"<h2>{len(table)} 次试验　·　{sum(r['passed'] for r, _ in table.values())} 次通过</h2>",
        f"<p>点击结果查看试验记录。{description}"
        "车辆动力学由 CarMaker 计算，定位取自仿真车身，雷达回波由地图和场景几何生成。无相机。</p>",
        f"<p>{evaluation}"
        + (
            "Wangu 路线清单与当前地图的三项摘要不一致，仅供诊断。"
            if "wangu" in maps and not historical
            else ""
        )
        + '</p><nav><select aria-label="筛选场景" onchange="document.querySelector(\'tbody\').dataset.filter=this.value">'
        '<option value="all">全部场景</option><option value="pass">有通过记录</option>'
        '<option value="move">曾进入绕行</option><option value="fault">发生故障</option></select>'
        '<a href="results.csv" download>下载逐次结果 CSV</a>'
        + ('<a href="obstacles.csv" download>下载摆位与逐障碍结果 CSV</a>' if historical else "")
        + '</nav>',
        '<div class="grid"><table><tbody><tr><th>场景</th>',
        *(
            f"<th>{LABEL[m]}　<small>通过 {sum(r['passed'] for (k, _), (r, _) in table.items() if k == m)}"
            f" / {sum(k == m for k, _ in table)}</small></th>"
            for m in maps
        ),
        "</tr>",
    ]
    for i, scene in enumerate(("clear", "random") if historical else SCENES, 1):
        if not any((m, scene) in table for m in maps):
            continue
        rows = [r for r, _ in table.values() if r["scene"] == scene]
        flags = " ".join(
            name
            for name, field in (
                ("pass", "passed"),
                ("move", "bypass_seen"),
                ("fault", "first_error"),
            )
            if any(r.get(field) for r in rows)
        )
        sections.append(f'<tr class="{flags}"><td>{i:02}　{NAMES.get(scene, "全程预置静态障碍")}</td>')
        for m in maps:
            if (m, scene) not in table:
                sections.append("<td>未测</td>")
                continue
            r, name = table[m, scene]
            status = "ok" if r["passed"] else "bad"
            t = r.get("sim_time_s", 0.0)
            s = r.get("end_s_m", r.get("start_s_m", 0)) - r.get("start_s_m", 0)
            move = (
                "绕行后回线"
                if r.get("rejoined")
                else "进入绕行"
                if r.get("bypass_seen")
                else ""
            )
            if historical and r["scene"] == "random":
                objects = r.get("objects", [])
                move = (f"通过 {sum(o['passed'] for o in objects)}/{COUNT[m]} 处"
                        f" · 按时回线 {sum(o['rejoined'] for o in objects)} 处")
            sections.append(
                f'<td><a class="{status}" href="{name}">{html.escape(describe(r))}'
                f"<br><small>{t:.2f} s　·　推进 {s:.2f} m　{move}</small></a></td>"
            )
        sections.append("</tr>")
    with (out / "results.csv").open("w", newline="", encoding="utf-8-sig") as f:
        keys = (
            "map",
            "scene",
            "passed",
            "outcome",
            "first_error",
            "fault_t",
            "held_at",
            "start_s_m",
            "end_s_m",
            "target_m",
            "sim_time_s",
            "peak_speed_mps",
            "end_speed_mps",
            "overspeed_s",
            "first_contact_s",
            "min_stop_gap_m",
            "bypass_seen",
            "rejoined",
            "detections",
            "invalid_scans",
            "max_step_s",
            "map_binding",
            "variant",
            "window",
            "local_sha256",
            "package_sha256",
            "seed",
            "episode",
            "layout_sha256",
            "fault_station_m",
            "goal_error_m",
            "arrived",
            "parked",
            "terminal",
            "emergency_clear",
            "max_emergency_gap_ms",
            "hypothetical_offset_m",
            "trace_sha256",
        )
        writer = csv.writer(f)
        writer.writerow(["回放文件", "场景", "结果", *keys])
        for r, name in table.values():
            writer.writerow(
                [name, NAMES.get(r["scene"], "全程预置静态障碍"), describe(r), *(r.get(k) for k in keys)]
            )
    (out / "index.html").write_text(
        "".join(sections) + "</tbody></table></div></main></html>"
    )
    return out / "index.html", parts


def export(result):
    """Export only the verified display copies. Raw traces and host data stay local."""
    folder = ROOT / result["evidence"]
    if folder.resolve().parent != ROOT / "dist/indoor":
        raise ValueError("invalid evidence directory")
    if "runs" not in result:
        path = folder / "replay.html"
        parts = write_replay(folder, result, path)
        files = {"replay": str(path.relative_to(ROOT))}
        if parts:
            files["pointcloud_parts"] = len(parts)
        if result["variant"] in VARIANTS and result["scene"] == "random":
            write_objects(folder / "obstacles.csv", [result])
            files["obstacles"] = str((folder / "obstacles.csv").relative_to(ROOT))
        return files
    with (folder / "runs.jsonl").open() as f:
        reports = [json.loads(line) for line in f]
    if (
        len(reports) != result["runs"]
        or sum(r["passed"] for r in reports) != result["successes"]
    ):
        raise ValueError("inconsistent batch summary")
    index, parts = gallery(folder, reports)
    archive = folder / "CarMaker-C32.zip"
    with zipfile.ZipFile(
        archive.with_suffix(".tmp"), "w", zipfile.ZIP_DEFLATED, compresslevel=2
    ) as z:
        for name in [
            "index.html",
            "results.csv",
            *(["obstacles.csv"] if all(r["variant"] in VARIANTS for r in reports) else []),
            *(Path(r["evidence"]).name + ".html" for r in reports),
            *(p.relative_to(index.parent).as_posix() for p in parts),
        ]:
            z.write(index.parent / name, name)
    archive.with_suffix(".tmp").replace(archive)
    return {
        "replay": str(index.relative_to(ROOT)),
        "portable": str(archive.relative_to(ROOT)),
    }


def _map_geometry(root, route):
    """Keep every measured point in map coordinates. Bucket by XY for local redraws."""
    import numpy as np
    from scipy.spatial import cKDTree
    from .lidar import read_points

    points = read_points(root, (np.full(2, -np.inf), np.full(2, np.inf)))
    manifest = json.loads((root / "release_manifest.json").read_bytes())["tiled_map"]
    if len(points) != manifest["point_count"] or len(manifest["tiles"]) != manifest["tile_count"]:
        raise ValueError("incomplete map cloud")
    # The simulator drives on a plane. Drape only its overlays over measured
    # ground, using the same local floor estimate as the simulated terrain.
    path = np.asarray(route)
    stations = path[::max(1, round(.75 / path[1, 2]))]
    tree = cKDTree(points[:, :2])
    ground = []
    for station in stations:
        idx = tree.query_ball_point(station[:2], .95)
        if len(idx) < 12:
            raise ValueError("missing PCD support for replay route")
        ground.append(np.percentile(points[idx, 2], 10))
    del tree
    z = np.interp(path[:, 2], stations[:, 2], ground)
    base = np.floor(points.min(axis=0)).astype(float)
    coords = np.rint((points.astype(float)-base)*100)
    if coords.max() > 65535:
        raise ValueError("map display exceeds centimetre coordinate range")
    cm = coords.astype("<u2")
    del coords
    # Pack 8 m tiles contiguously. Heights and tile bounds are display aids only.
    keys = (cm[:, 0] // 800)*128 + cm[:, 1] // 800
    order = np.argsort(keys, kind="stable")
    cells, first = np.unique(keys[order], return_index=True)
    cm = cm[order]
    xy = np.column_stack([cells // 128, cells % 128])*8 + 4 + base[:2]
    _, closest = cKDTree(stations[:, :2]).query(xy)
    blocks = []
    for a, b, center, ref in zip(first, [*first[1:], len(cm)], xy, closest, strict=True):
        heights = cm[a:b, 2]
        blocks.append([int(a), int(b), *center, base[2]+heights.min()*.01,
                       base[2]+heights.max()*.01, round(float(ground[ref]), 3)])
    info = dict(base=base.tolist(), high=points.max(axis=0).tolist(), count=len(cm),
                blocks=blocks, route=np.column_stack((path, z)).round(5).tolist())
    return info, cm.tobytes()


def _map_trials(reports):
    """Restrict a map player to matching recorded inputs and static layouts."""
    shared = None
    for report in reports:
        version = report["map"]
        if report["variant"] not in VARIANTS or report["variant"] == "field-width":
            raise ValueError("map view requires an original historical route")
        folder = ROOT / report["evidence"]
        if (folder.is_symlink() or folder.resolve().parent != ROOT / "dist/indoor"
                or json.loads((folder / "report.json").read_bytes()) != report
                or not report.get("trace_sha256")):
            raise ValueError("unverified map trial")
        inputs = folder / "inputs.json"
        if file_hash(inputs) != report["local_sha256"]:
            raise ValueError("unverified map inputs")
        manifest = json.loads(inputs.read_bytes())
        key = f"maps/{MAPS[version]}/release_manifest.json"
        release = ROOT / key
        if release.is_symlink() or manifest.get(key) != file_hash(release):
            raise ValueError("map changed after recording")
        signature = (version, manifest[key], manifest[directory(version)+"/course/course.csv"],
                     report["variant"], report["window"])
        if shared is not None and signature != shared:
            raise ValueError("different map, route or configuration")
        shared = signature
        data, _ = _display_data(folder, report, None)
        yield release.parent, data


def _packed(raw):
    return base64.b64encode(zlib.compress(raw, level=3)).decode("ascii")


def write_map_replay(reports, output):
    """One local HTML, one shared map, no active sensors, services or online assets."""
    from . import map_view
    if not reports:
        raise ValueError("no map trials")
    runs = []
    for root, data in _map_trials(reports):
        route = data.pop("route")
        if not runs:
            info, cloud = _map_geometry(root, route)
            info["map"] = root.name
        runs.append(dict(seed=data["seed"], ok=data["ok"], data=_packed(_payload(data).encode())))
    view = map_view.document(PANEL, SETUP, SPEED, CAR, READOUT, PLAYER, KEYS, NAVIGATE)
    blob = _payload(dict(info=info, runs=runs, cloud=_packed(cloud)))
    output.write_text(HEAD + view.replace("MAP_DATA", blob, 1))
