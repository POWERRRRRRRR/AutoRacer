"""Self-contained local diagnostic view. Contains only derived samples and aggregate results."""

import json

import numpy as np

from .pix_course import inputs

LABELS = {
    "original": "原路面",
    "joint": "双向重建路面",
    "ours": "本仓路线与速度",
    "thu_speed": "只换清华速度",
    "thu_geometry": "只换修正路线",
    "thu_adapted": "修正路线与清华速度",
    "nominal": "基准 450 kg",
    "travel": "悬架回弹行程 135 mm",
    "symmetric": "前后转向各 50%",
    "light": "420 kg",
    "payload": "550 kg",
    "high_cg": "重心高度 0.48 m",
    "low_grip": "附着系数比例 0.70",
    "soft": "轮胎侧偏刚度比例 0.75",
    "steer_lag": "转向时间常数 150 ms",
    "brake_lag": "制动时间常数 200 ms",
    "drive_lag": "驱动时间常数 200 ms",
    "fade": "制动增益 0.75",
    "front": "仅前轮转向",
    "combined": "组合扰动",
    "compliant": "偏软悬架与轮胎",
    "firm": "偏硬悬架与轮胎",
    "wet": "留出 A · 低附着",
    "loaded": "留出 B · 载重制动",
    "drift": "留出 C · 定位偏差",
    "predict": "预测控制",
    "learn": "预测＋迭代学习",
    "interp": "预测控制",
    "interp_learn": "预测＋迭代学习",
    "follow": "纯追踪",
    "map": "引导＋学习转向表",
    "thu": "纯追踪＋清华误差限速",
    "no_line": "预测＋原路线",
}


def render(out, summary, *, bias=None, fusion=None):
    plan = json.loads((out / "plan.json").read_bytes())
    if not summary["results"] or plan["mode"] not in (
        "compare",
        "sweep",
        "guard",
        "adaptive",
        "preview",
        "steering",
        "methods",
        "holdout",
        "rebuild",
        "robust",
    ):
        return
    a, _, _ = inputs()
    meters = np.arange(0, a[-1, 0], 4.0)
    xy = np.column_stack([np.interp(meters, a[:, 0], c) for c in a[:, 1:3].T])
    xy[:, 1] *= -1
    gates = plan["alignment"]["gates_s_m"]
    runs = []
    for r in summary["results"]:
        q = np.loadtxt(out.parent / r["run"] / "metrics.csv", delimiter=",", skiprows=1)
        station = np.maximum.accumulate(q[:, 1])
        # Preserve local minima between 4 m samples.
        margin = np.full(len(meters), np.inf)
        np.minimum.at(
            margin, np.clip(np.rint(station / 4).astype(int), 0, len(meters) - 1), q[:, 4]
        )
        margin[~np.isfinite(margin)] = -99.0
        graph = np.column_stack([np.interp(meters, station, q[:, 2]), margin])
        name = LABELS[r["profile"] if plan["mode"] == "compare" else r["variant"]]
        if plan["mode"] == "robust":
            label = "保护" if r["protected"] else "对照"
            if plan.get("variable"):
                label = "新线" if r["candidate"] else "原线"
            name = (
                label
                + " · "
                + [
                    "",
                    "常规",
                    "卫星中断",
                    "低附着与稀疏杂点",
                    "降频与延迟",
                    "定位跳变",
                    "组合扰动",
                    "两路中断",
                    "持续过期",
                ][r["mode"]]
            )
            if r["key"].startswith("repeat"):
                name += "（复跑）"
            if r["key"] == "replicate":
                name += "（第二组扰动）"
        if plan["mode"] in ("methods", "holdout", "rebuild"):
            name += " · " + LABELS[r["profile"]]
            if r["training"]:
                name += "（训练趟）"
        if plan["mode"] == "steering":
            name = {
                "long_thu": "长前视 · 清华速度",
                "base_thu": "原前视 · 清华速度",
                "long_ours": "长前视 · 本仓速度",
            }[r["profile"]]
        if plan["mode"] in ("adaptive", "preview"):
            name += " · 本仓速度" if r["profile"] == "load_ours" else " · 清华速度"
        runs.append(dict(label=r.get("label", name), metrics=r, graph=np.round(graph, 3).tolist()))
    doc = dict(
        xy=np.round(xy, 2).tolist(),
        gates=gates,
        runs=runs,
        mode=plan["mode"],
        variable=plan.get("variable", False),
        pairs=summary.get("pairs"),
        spatial=plan.get("comparison") == "spatial",
        same=summary.get("same_path"),
        bias=bias,
        fusion=fusion,
        passed=summary.get("candidate_passed"),
        registration=summary.get("registration"),
    )
    payload = json.dumps(doc, ensure_ascii=False, allow_nan=False, separators=(",", ":")).replace(
        "<", "\\u003c"
    )
    (out / "report.html").write_text(HTML.replace("__DATA__", payload))


HTML = """<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>AutoRacer · TM99 车身试验</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#0d161d;color:#e2ecf1;font:15px/1.55 system-ui,sans-serif}
main{max-width:1280px;margin:auto;padding:26px}h1{font-size:26px;margin:4px 0}header{color:#68dccd;letter-spacing:2px;font-weight:650}
p,small{color:#a4b6c4}section{background:#14232e;border:1px solid #293d49;border-radius:12px;padding:16px;margin-top:15px}
.grid{display:grid;grid-template-columns:1fr 1.8fr;gap:15px}svg{width:100%;display:block}#map{height:310px}
#chart{height:212px}button,select{background:#213745;color:#dfeef7;border:1px solid #486575;border-radius:6px;padding:7px 11px}
input{width:100%;accent-color:#58d5bd}table{width:100%;border-collapse:collapse;white-space:nowrap;text-align:right;font-variant-numeric:tabular-nums}
th,td{padding:9px 7px;border-bottom:1px solid #2d404d}th{font-weight:400;color:#a4b6c4}td:first-child,th:first-child{text-align:left}
tr[data-n]{cursor:pointer}tr[data-n]:hover,.active{background:#203c47;color:#70dfd2}b{color:#70dfd2}.risk{color:#ff967f}
@media(max-width:850px){main{padding:12px}.grid{grid-template-columns:1fr}#map{height:225px}}
</style><main><header>AUTORACER　 /　 PIX HOOKE　 /　 TM99 ↓</header>
<h1 id="title"></h1><p>CarMaker 15.1　 ·　 原始下坡道路　 ·　 规划上限 15 m/s　 ·　 独立试验控制器　 ·　 局部避障关闭</p>
<div class="grid"><section>全程位置　<span class="risk">● 轮胎低载荷</span><svg id="map" viewBox="-130 -100 1510 1970"></svg>
<small>白点对应选中里程。地图显示本仓道路参考线。</small></section>
<section><select id="pick"></select>　<button id="jump">下一处低载荷</button>
<svg id="chart" viewBox="0 0 780 240" preserveAspectRatio="none"></svg>
<input id="distance" aria-label="路线进度" type="range" min="0" value="0"><div id="readout"></div>
<small>灰线为首组，青线为所选组。速度每 4 米采样，余量显示 4 米区间最小值。</small></section></div>
<section style="overflow:auto"><table><thead><tr><th>点击切换组别</th><th>车轮接触面</th><th>终点停稳</th><th>全程含停稳 s</th><th>门间 s</th><th>峰速 m/s</th><th>余量 m</th><th>横偏 P95 m</th><th>航向峰值 °</th><th>稳态误差 m/s</th><th>低载荷累计 ms</th><th>最长 ms</th><th>接触点高差峰值¹ mm</th><th>筛查</th></tr></thead><tbody id="body"></tbody></table></section>
<p class="risk" id="issues"></p>
<section id="poses" hidden><b>独立定位试验 · 合成道路边界</b><p id="source"></p>
<div style="overflow:auto"><table><thead><tr><th>观测 / 配准方法</th><th>横向 P95 m</th><th>纵向 P95 m</th><th>平面 P95 m</th><th>航向 P95 °</th><th>平面峰值 m</th></tr></thead><tbody id="scores"></tbody></table></div>
<small>用车辆轨迹生成理想边界点，加入里程计误差、量测噪声、稀疏采样及离群点。各帧独立，未回馈控制。无真实雷达、遮挡、雨雾或 GNSS 录包。</small></section><p id="note"></p><p>¹ 每毫秒记录接触点高程变化，未超过 3 mm 或无该项日志时显示横线。全程含起步及停车等待，红点对应异常里程。任一轮垂向力 ≤1 N 即记录低载荷，按仿真步累计。指标还受路面离散、轮胎和悬架假设影响。区间秒数仅用于工程诊断，不能作为赛方成绩。未接入激光定位、正式控制器或实车。</p></main>
<script>
const data=__DATA__,get=id=>document.getElementById(id),runs=data.runs,xy=data.xy,N=xy.length,slider=get('distance'),pick=get('pick');
slider.max=N-1;
const fmt=(n,p=3)=>n==null?'—':n.toFixed(p);
get('title').textContent={compare:'路线与速度交叉对照',sweep:'车辆参数敏感性',guard:'提前制动与弯速复测',adaptive:'按横纵向需求限速',preview:'局部限速与高速前视复测',steering:'组合扰动 · 取消附加降速',methods:'天门山下坡 · 规划、控制与学习对照',holdout:'冻结策略 · 三组留出验证'}[data.mode];
get('note').textContent='计时区间 '+data.gates.map(v=>v.toFixed(1)).join(' — ')+' m。清华文件记录期望速度。原线存在匹配缺口和余量不足，路线对照使用修正版。所有速度均经过相同的曲率限速与加减速处理。';
if(data.mode==='robust'){
 const count=g=>g.filter(r=>r.passed).length+'/'+g.length;
 const rows=runs.map(r=>r.metrics), laps=rows.filter(r=>r.mode<=6);
 get('title').textContent='天门山下坡 · 定位退化与制动';
 get('title').nextElementSibling.textContent='CarMaker 15.1　·　保护版全程通过 '+count(laps.filter(r=>r.protected))+'　·　对照全程通过 '+count(laps.filter(r=>!r.protected))+'　·　中途停车通过 '+count(rows.filter(r=>r.mode>6));
 get('note').textContent='联合重建路面，局部避障关闭。用留出帧配准残差生成模拟观测，卫星、延迟和能见度退化均为注入。全程要求停稳且短于 970.838 秒。两路中断及持续过期要求制动保持，单独计分。';
 if(data.variable){
  get('title').textContent='天门山下坡 · 可变宽度道路上的原线与新线';
  get('title').nextElementSibling.textContent='CarMaker 15.1　·　新线通过 '+count(laps.filter(r=>r.candidate))+'　·　原线通过 '+count(laps.filter(r=>!r.candidate))+'　·　中途停车通过 '+count(rows.filter(r=>r.mode>6));
  get('note').textContent='两组使用同一定位保护、车模和路面，边距取原赛道与估算路界中较小值。原线保留 20 cm 门槛，新线加验 40 cm。含基准复跑和一次新线扰动复验。点云残差用于模拟定位，未启用实时车道线识别。';
 }
 if(data.pairs){
  get('title').textContent='天门山下坡 · TM99 v1.0 竞速对照';
  get('title').nextElementSibling.textContent='CarMaker 15.1　·　配对通过 '+count(data.pairs)+'　·　故障停车 '+count(rows.filter(r=>r.mode>6))+'　·　整组'+(data.passed?'通过':'未通过');
  get('note').textContent='在同一条可变宽度道路上使用相同的观测序列，逐组切换冻结版与候选。两组均要求 40 cm 路界余量。观测含时钟校正试验，使用配准残差合成。无在线避障。时间含停稳，非赛事计时。';
  const section=document.createElement('section');section.style.overflow='auto';
  const table=document.createElement('table');section.appendChild(table);
  table.innerHTML='<thead><tr><th>同条件工况</th><th>冻结版 s</th><th>候选 s</th><th>节省 s</th><th>冻结版横偏 P95 m</th><th>候选横偏 P95 m</th><th>配对判定</th></tr></thead>';
  for(const p of data.pairs){
   const a=rows.find(r=>r.key===p.name+'_control'), b=rows.find(r=>r.key===p.name+'_protected');
   const tr=table.insertRow(-1);
   for(const v of [p.title,fmt(a.full_s,2),fmt(b.full_s,2),fmt(p.seconds_saved,2),fmt(a.lateral_p95_m),fmt(b.lateral_p95_m),
     p.passed?'通过':Object.keys(p.checks).filter(k=>!p.checks[k]).join(' / ')])tr.insertCell().textContent=v;
   if(!p.passed)tr.lastChild.className='risk';
  }
  document.querySelector('.grid').before(section);
  if(data.spatial){
   get('title').textContent='天门山下坡 · 断星与路肩复核';
   get('note').textContent='两版均为本仓估计器。用 935 帧实测扫描经 Autoware NDT 配准后的残差合成位姿，断星按相同地图断面触发。无在线避障。时间含停稳，非赛事计时。';
   table.querySelectorAll('th').forEach(cell=>cell.textContent=cell.textContent.replace('冻结版','上版'));
   if(data.same){
     get('title').textContent='天门山下坡 · 定位方案对照';
     get('title').nextElementSibling.textContent='CarMaker 15.1　·　同线全程 '+count(data.same)+'　·　故障停车 '+count(rows.filter(r=>r.mode>6))+(data.bias?'　·　持续偏差'+(data.bias.passed?'通过':'未通过'):'');
     get('note').textContent='全程沿用冻结赛道。用 935 帧留出扫描的 NDT 配准残差合成观测，按里程模拟 9 段断星。表内用时含起步、停稳。无在线避障。前两行同时改变定位和路线，下表固定路线、车模与速度表。';
     function block(title,head,lines,note){
       const box=document.createElement('section');box.style.overflow='auto';
       const h=document.createElement('b');h.textContent=title;box.appendChild(h);
       const t=document.createElement('table');box.appendChild(t);
       for(const [i,values] of [head,...lines].entries()){
         const row=t.insertRow();
         for(const v of values){const cell=document.createElement(i?'td':'th');cell.textContent=v;row.appendChild(cell)}
       }
       const p=document.createElement('p');p.textContent=note;box.appendChild(p);document.querySelector('.grid').before(box)
     }
     const cm=x=>fmt(x*100,1);
     block('01　同线闭环 · C++ 估计器',['工况','用时 s','定位 P95 cm','定位峰值 cm','跟踪 P95 cm','跟踪峰值 cm','保守边距 cm'],
       data.same.map(v=>{const r=rows.find(x=>x.key===v.key);return [r.label,fmt(r.full_s,2),cm(r.pose_p95_m),cm(r.pose_peak_m),cm(r.lateral_p95_m),cm(r.lateral_max_m),cm(v.minimum_m)]}),
       '定位误差相对仿真车身，跟踪误差相对规划线。保守边距按留出的上下坡观测复算。实车轮胎与传感器延迟仍待标定。');
     const method=k=>k.startsWith('ekf_')?'Autoware EKF':k.startsWith('iac_')?'IAC 改编':k.startsWith('planar_')?'平面 EKF':({previous:'上版',corrected:'改进版',guarded:'改进版＋保护',hybrid:'平面 EKF＋保护',sensor_only:'改进版无转向输入',corrected_static:'改进版静态侧滑'})[k];
     if(data.fusion){
       const f=data.fusion;
       block('02　同输入回放 · 按开发路段选取各组代表',['估计器','开发通过','评估通过','最差横向 P95 cm','峰值 cm','最差航向 P95 °'],
         [...f.nominated,'previous','guarded','sensor_only','hybrid'].map(k=>{const r=f.evaluation[k];return [method(k),f.development[k].passed+'/15',r.passed+'/15',cm(r.worst_p95_m),cm(r.peak_m),fmt(r.worst_heading_p95_deg,2)]}),
         '实跑 ROS 2 融合节点和 C++ 离线估计器使用同一组输入。每个路段测五种工况。阈值为横向 P95 20 cm、峰值 40 cm、航向 P95 1.5°。各列最差值可能来自不同工况。')
     }
     if(data.bias){
       const tests=data.bias.checks,keys=Object.keys(tests[0].counts);
       block('断星 16 秒 · 激光匹配额外侧偏',['注入偏差',...keys.map(method)],
        tests.map(v=>[v.scenario.replace('bias_','起始 +').replace('late_','中途 ').replace('ramp_','渐变 +')+' cm',...keys.map(k=>{const q=v.counts[k];return q.passed+'/3'+(q.stopped?' · 停 '+q.stopped:'')})]),
        '每行三段，单元格给出达标数。停表示 C++ 估计器请求停车，仍按未完成计。Autoware 仅比较位置输出，未接停车监督。后四行使用另外三个路段，在第 6 秒开始注入，渐变历时 4 秒。')
       if(data.bias.audit)block('新增 12 个路段 · 固定参数复核',['估计器','达标','最差横向 P95 cm','停机请求','未过路段中心 m'],
         keys.map(k=>{const q=data.bias.audit[k];return [method(k),q.passed+'/'+q.total,cm(q.worst_p95_m),q.stopped??'未接入',q.failed_at_m.join('、')||'—']}),
         '每段 22 秒，卫星中断 16 秒，轮速与陀螺仪的系统误差放大到 4 倍。未叠加额外激光偏差。轨迹来自同一场仿真，不能外推成实际道路失效率。')
     }
   }
  }
 }
 get('title').nextElementSibling.insertAdjacentElement('afterend',get('note'));
}
if(data.mode==='rebuild'){
  get('title').textContent='天门山下坡 · 原路面与双向重建路面';
  const original=runs.filter(x=>x.metrics.profile==='original'), joint=runs.filter(x=>x.metrics.profile==='joint');
  const status=g=>g.filter(x=>x.metrics.native_goal).length+'/'+g.length;
  get('title').nextElementSibling.textContent='CarMaker 15.1　·　原路面通过 '+status(original)+'　·　重建路面通过 '+status(joint)+'　·　规划上限 15 m/s　·　局部避障关闭';
  get('note').textContent='同路线、速度表和预测控制，原生轮胎接触。最后一组基准为重复测试。定位偏差为合成扰动，未使用点云定位闭环。';
  get('title').nextElementSibling.insertAdjacentElement('afterend',get('note'));
}
if(['methods','holdout'].includes(data.mode)){
  get('note').textContent='门间 '+data.gates.map(v=>v.toFixed(1)).join(' — ')+' m　·　比较阈值 970.838 s。原生接触为验收依据。连续横断面保留道路顶点高程，改变轮胎接触面插值，仅作敏感性试验。学习只用标注的训练趟。留出 C 叠加合成位置和航向偏差。';
  get('title').insertAdjacentElement('afterend',get('note'));
}
const line=(pts,color,w)=>'<polyline points="'+pts.join(' ')+'" fill="none" stroke="'+color+'" stroke-width="'+w+'" stroke-linejoin="round"/>';
if(data.registration){
 const reg=data.registration;
 get('poses').hidden=false;
 get('source').textContent=reg.run+'　·　每秒 1 帧　·　每种条件 '+reg.results[0].count+' 帧　·　随机种子 '+reg.seed;
 for(const r of reg.results){
  let method={prior:'里程计初值',icp:'等权 ICP',prior_icp:'ICP＋先验',weighted:'稳健加权 ICP＋先验'}[r.method];
  let row=get('scores').insertRow();
  row.insertCell().textContent=(r.scene==='sparse'?'稀疏':'稠密')+' / '+method;
  for(const k of ['lateral_p95_m','along_p95_m','position_p95_m','yaw_p95_deg','position_max_m'])row.insertCell().textContent=fmt(r[k]);
 }
}
runs.forEach(({label,metrics:r},i)=>{
 pick.add(new Option(label,i));
 const row=get('body').insertRow();row.dataset.n=i;row.onclick=()=>{pick.value=i;draw()};
 for (let value of [label,r.surface==='section'?'连续横断面':'原生',r.finished?'是':'否',fmt(r.full_s),fmt(r.gate_interval_s),fmt(r.peak_speed_mps),fmt(r.min_margin_m),fmt(r.lateral_p95_m),fmt(r.peak_heading_deg,2),fmt(r.steady_error_mps),fmt(1000*r.unloaded_s,0),fmt(1000*r.longest_unloaded_s,0),r.contact_step_over_3mm_max_m?fmt(1000*r.contact_step_over_3mm_max_m,1):'—',r.passed?(r.surface==='section'?'仅诊断通过':'通过'):'未通过']) row.insertCell().textContent=value;
 if(!r.passed)row.lastChild.className='risk';
});
const X=i=>70+700*i/(N-1);
function draw(){
 const chosen=runs[+pick.value],r=chosen.metrics;
 const criteria={contact:'单轮低载荷',progress:'道路进度',heading:'航向峰值超过 8°',speed:'峰速超过 15.5 m/s',steady:'稳态速度误差',margin:'车身余量不足 0.20 m',stopped_at_end:'未在终点停稳',simulator:'仿真中止'};
 const failed=Object.entries(r.checks).filter(([k,ok])=>!ok).map(([k])=>criteria[k]||k);
 get('issues').textContent='末次里程 '+fmt(r.final_s_m,1)+' m　最小余量位置 '+fmt(r.min_margin_at_m,1)+' m　'+failed.join(' · ');
 if(data.mode==='robust'){
  const msg={injected:'未覆盖全部注入',continuous:'中途停车',time:'全程时间未通过',deadline:'响应超时',latched:'制动保持未通过',distance:'停车距离过长',physical_margin:'重建路边余量不足'};
  get('issues').textContent='末次里程 '+fmt(r.final_s_m,1)+' m　'+Object.entries(r.checks).filter(([k,ok])=>!ok).map(([k])=>msg[k]||criteria[k]||k).join(' · ');
  if(r.mode>=7)get('issues').textContent+='　制动请求延迟 '+fmt(r.brake_delay_s,2)+' 秒　停车距离 '+fmt(r.stop_distance_m,2)+' 米';
 }
 if(['rebuild','robust'].includes(data.mode) && r.physical_margin_m!=null){
  get('issues').textContent+='　重建路边最小余量 '+fmt(r.physical_margin_m)+' m　采样最小轮载 '+fmt(r.min_sampled_load_n,1)+' N';
  if(data.spatial)get('issues').textContent+='　定位横偏 P95 '+fmt(r.pose_p95_m)+' m　定位横偏峰值 '+fmt(r.pose_peak_m)+' m';
 }
 for(const row of get('body').rows)row.classList.toggle('active',row.dataset.n===pick.value);
 let markers=r.unload_stations_m.map(v=>xy[Math.min(N-1,Math.round(v/4))]).map(([x,y])=>'<circle cx="'+x+'" cy="'+y+'" r="18" fill="#ff755e"/>').join('');
 get('map').innerHTML=line(xy,'#6e92a5',6)+markers+'<circle id="here" r="25" stroke="#101924" stroke-width="8" fill="white"/>';
 let chart='<g fill="#abc1cf" font-size="14"><text x="0" y="25">速度</text><text x="0" y="45">m/s</text><text x="0" y="160">余量</text><text x="0" y="180">m</text></g>';
 for(let y of [20,110,150,220])chart+='<path stroke="#38505f" d="M70 '+y+' H770"/>';
 for(let group of [runs[0],chosen])for(let j of [0,1]){
   const pts=group.graph.map((g,i)=>[X(i),j?220-g[1]*31:110-g[0]*5.5]).filter((p,i)=>group.graph[i][1]>-98);
   chart+=line(pts,group===chosen?'#63dbcb':'#6f8494',1.6);
 }
 get('chart').innerHTML=chart+'<path stroke="#ff937a" stroke-dasharray="5" d="M70 213.8 H770"/><line y1="10" y2="235" stroke="white" id="cursor"/>';
 move();
}
function move(){
 let i=+slider.value,[x,y]=xy[i],[v,m]=runs[+pick.value].graph[i];
 get('here').setAttribute('cx',x);get('here').setAttribute('cy',y);
 for(let axis of ['x1','x2']) get('cursor').setAttribute(axis,X(i));
 get('readout').textContent=4*i+' m　'+(m<-98?'无记录':'速度 '+fmt(v,2)+' m/s　余量 '+fmt(m)+' m');
}
slider.oninput=move;pick.onchange=draw;
get('jump').onclick=()=>{const s=runs[+pick.value].metrics.unload_stations_m;slider.value=Math.round((s.find(v=>v>slider.value*4+4)??s[0]??0)/4);move()};
get('chart').onclick=ev=>{const box=ev.currentTarget.getBoundingClientRect();slider.value=Math.round(((ev.clientX-box.left)*780/box.width-70)/700*(N-1));move()};
draw();
</script></html>"""


def paired_summary(groups):
    """Pair exactly the same trajectory, learned file and driver across the split."""
    methods, holdout = groups["methods"], groups["holdout"]
    plan, validation = methods[0], holdout[0]
    keys = ("predict", "learn", "interp", "interp_learn")
    if (
        plan.get("route_format") != validation.get("route_format")
        or plan["source"].get("pix_reference.h") != validation["source"].get("pix_reference.h")
        or any(plan["profiles"][k] != validation["profiles"][k] for k in keys)
        or plan["road"] != validation["road"]
        or plan["alignment"]["gates_s_m"] != validation["alignment"]["gates_s_m"]
        or any(
            plan["source"][k] != validation["source"][k]
            for k in (
                "pix_driver.cpp",
                "pix_vehicle.py",
                "pix_plant.py",
                "pix_course.py",
                "native.py",
            )
        )
        or methods[1]["scorer"] != holdout[1]["scorer"]
    ):
        raise ValueError("unpaired study inputs")
    records = methods[1]["results"] + [r for r in holdout[1]["results"] if not r["training"]]
    lines = []
    for key in keys:
        rows = [r for r in records if r["profile"] == key]
        if len(rows) != 5 or {r["variant"] for r in rows} != {
            "nominal",
            "combined",
            "wet",
            "loaded",
            "drift",
        }:
            raise ValueError("unpaired vehicle variants")
        passed = sum(r["passed"] and r["time_goal"] for r in rows)
        times = [r["full_s"] for r in rows if r["finished"]]
        interval = f"{min(times):.2f} – {max(times):.2f}" if times else "—"
        native = rows[0]["surface"] == "native"
        lines.append(
            "<tr>"
            + "".join(
                f"<td>{value}</td>"
                for value in (
                    LABELS[key],
                    "原生" if native else "连续横断面",
                    f"{len(times)}/5",
                    interval,
                    f"{min(r['min_margin_m'] for r in rows):.3f}",
                    f"{max(r['peak_heading_deg'] for r in rows):.2f}",
                    f"{max(r['lateral_p95_m'] for r in rows):.3f}",
                    f"{1000 * max(r['unloaded_s'] for r in rows):.0f}",
                    f"{passed}/5" if native else f"仅诊断 {passed}/5",
                )
            )
            + "</tr>"
        )
    return (
        """<!doctype html><html lang="zh-CN"><meta charset="utf-8"><style>
body{background:#0d161d;color:#dfebef;font:16px/1.6 system-ui,sans-serif;margin:24px auto;padding:0 24px;max-width:1280px}
h1{font-size:26px}b{color:#74e0d1}section{padding:16px;border-radius:10px;background:#14232e;margin-top:14px;overflow:auto}
table{font-size:15px;white-space:nowrap;border-collapse:collapse;text-align:right;width:100%}
th,td{padding:12px 8px;border-bottom:1px solid #324653}td:first-child,th:first-child{text-align:left}
p,th{color:#a8c0ce;font-weight:400}strong{color:#ffad98}</style>
<h1>Hooke · 天门山下坡竞速对照</h1>
<p>CarMaker 15.1　·　原始道路文件　·　无局部避障　·　规划限速 15 m/s　·　独立控制器</p>
<section><b>同一条优化路线，五种工况</b>
<p>基准、组合扰动、低附着、载重制动、附带定位偏差。后面三种仅用于检验冻结策略。重复的训练趟只算一次。各项分别取最不利值，时间只统计完赛趟。</p>
<table><tr><th>策略</th><th>轮胎接触</th><th>完赛</th><th>全程含停稳 s</th><th>余量 m</th><th>航向 °</th><th>横偏 P95 m</th><th>低载荷 ms</th><th>筛查且达时</th></tr>"""
        + "".join(lines)
        + """</table>
<p>原生接触是验收依据。连续横断面改变了接触面插值，保留原始顶点和高程。<strong>插值组通过不能代替原生组通过。</strong> 低载荷表示任一轮垂向力 ≤1 N，按 1 毫秒积分步累计。</p></section>
<section><b>怎样看这组试验</b>
<p>方法对照页含原路线、纯追踪、清华误差限速、学习转向表、预测控制及迭代学习。留出工况页显示三种新车况。点击行切换，选择“下一处低载荷”检查里程。底部定位试验只使用合成观测。</p>
<p>同时核查运动指标、门间用时和含停稳的全程用时，比较阈值 970.838 秒。仿真车身、轮胎与制动未按比赛用车实测标定。未验证赛事计时、感知闭环和实车。</p></section></html>"""
    )


def bundle_reports(target, series, bench):
    """Bundle an explicit selection of diagnostic reports for offline review."""
    names = {
        "compare": "路线与速度",
        "sweep": "参数变化",
        "guard": "全程降速",
        "adaptive": "局部降速",
        "preview": "局部降速与长前视",
        "steering": "取消额外降速",
        "methods": "方法对照",
        "holdout": "留出工况",
    }
    pad = json.loads((bench / "summary.json").read_bytes())["results"][0]
    if pad["profile"] != "pad" or not pad["passed"]:
        raise ValueError("unverified bench")
    overview = f"平地标定参照　450 kg　·　0–30 km/h 用时 {pad['zero_to_30_kmh_s']:.2f} s　·　四轮峰值请求各 {max(pad['torque_max_nm']):.2f} N·m　·　仅单点拟合，未实车标定"
    reports = []
    studies = {}
    for group in series:
        plan = json.loads((group / "plan.json").read_bytes())
        summary = json.loads((group / "summary.json").read_bytes())
        if len(plan["cases"]) != summary["recorded"] or not summary["diagnostic_only"]:
            raise ValueError("incomplete trial series")
        if plan["mode"] in ("methods", "holdout"):
            studies[plan["mode"]] = (plan, summary)
        reports.append(
            dict(
                name=names[plan["mode"]], group=group.name, text=(group / "report.html").read_text()
            )
        )
    if len(studies) == 2:
        reports.insert(
            0, dict(name="五种工况总览", group="TM99 ↓ / Hooke", text=paired_summary(studies))
        )
    payload = json.dumps(reports, ensure_ascii=False).replace("<", "\\u003c")
    target.write_text(
        """<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>AutoRacer · 天门山 Hooke 车身试验</title>
<style>body{margin:0;background:#0d161d;color:#c9d5dc;font:14px system-ui,sans-serif}
nav{display:flex;align-items:center;gap:8px;padding:14px 22px 10px;overflow:auto}
button{border:1px solid #486575;border-radius:7px;font:inherit;white-space:nowrap;padding:8px 15px;color:inherit;background:#20313d;cursor:pointer}
button[aria-pressed=true]{background:#78e0cd;color:#0d2329}
small{white-space:nowrap;color:#a0b4c0}iframe{width:100%;border:0;height:calc(100vh - 104px)}</style>
<nav></nav><div style="padding:2px 24px 9px;color:#a4b6c4">__PAD__</div><iframe title="车身试验数据" sandbox="allow-scripts"></iframe>
<script>
const reports=__REPORTS__,nav=document.querySelector("nav"),frame=document.querySelector("iframe"),title=document.createElement("small");
function select(i){
  title.textContent=reports[i].group;
  frame.srcdoc=reports[i].text;
  Array.from(nav.querySelectorAll('button')).forEach((b,j)=>b.setAttribute('aria-pressed',i===j));
}
reports.forEach((item,i)=>{let b=document.createElement('button');b.textContent=item.name;b.onclick=()=>select(i);nav.append(b)});
nav.append(title);select(0);
</script></html>""".replace("__REPORTS__", payload).replace("__PAD__", overview)
    )


def planned_intervals(prepared, plan, s, gates):
    """Integrate the four reference tables over the same gates, independent of telemetry."""
    from . import pix_course as course
    from .pix_cloud import check

    estimates = {}
    for key in ("ours", "thu_geometry", "thu_speed", "thu_adapted"):
        r = course.decode(course.checked(prepared / (key + ".csv"), plan["profiles"][key]))
        speed = r[:, 2]
        check(len(speed) == len(s) and speed.max() <= 60/3.6
              and speed[0] == speed[-1] == 0 and speed[1:-1].min() > 0,
              "invalid 60 km/h comparison table")
        ds = np.diff(course.arc(r[:, :2]))
        time = np.r_[0., np.cumsum(2*ds/(speed[1:]+speed[:-1]))]
        estimates[key] = float(np.diff(np.interp(gates, s, time))[0])
    return estimates


def sensor_comparison(out, prepared, series):
    """Compare two completed 60 km/h sensor runs in the common downhill station frame."""
    import base64
    import gzip
    import hashlib
    from pathlib import Path
    from scipy.signal import find_peaks
    from . import pix_course as course, pix_score as score, pix_live as live, pix_gnss, pix_resilience
    from .pix_cloud import check, digest, save

    plan = json.loads((prepared / "plan.json").read_text())
    check(plan["max_kmh"] == 60 and plan["source_plan"] == pix_gnss.PLAN_HASH,
          "wrong comparison plan")
    source = prepared.parent / pix_gnss.ARCHIVED
    baseline = json.loads(course.checked(source / "plan.json", pix_gnss.PLAN_HASH))
    gates = np.array(baseline["alignment"]["gates_s_m"])
    check(np.array_equal(gates, plan["alignment"]["gates_s_m"])
          and plan["road"] == baseline["joint_sha256"], "different comparison road or gates")
    center, widths, _ = live.planning_surface(source, baseline)
    geometry = source.parent / baseline["geometry"]
    pix_resilience.check_geometry(geometry, baseline)
    held = pix_resilience.held_bounds(geometry, widths)
    a, e, _ = inputs()
    s = a[:, 0]
    samples = np.arange(0, len(s), 2)
    u = score.project(a[samples, 1:4], center)
    heading = np.unwrap(np.arctan2(*np.gradient(center[:, :2], axis=0).T[::-1]))
    normal = np.c_[-np.sin(heading), np.cos(heading)]
    edges = np.c_[center[:, :2] + normal * widths[:, :1], center[:, :2] - normal * widths[:, 1:]]
    data = [s[samples], *[np.interp(u, np.arange(len(center)), edge) for edge in edges.T]]
    # Sector boundaries are evaluated from the original 50 Hz trajectory, before downsampling.
    cuts = np.r_[gates[0], np.arange(1000., gates[1], 1000.), gates[1]]
    sectors, rows = [], []
    contract = None
    for name in ("pace", "pace-thu"):
        folder = series[name]
        row = json.loads((folder / "summary.json").read_text())
        record = json.loads(course.checked(folder / "plan.json", row["plan_sha256"]))
        trial = record["conditions"]
        live.validate_conditions(trial)
        # The optional camera records a one-way copy and is never an observation.
        check({k:v for k,v in trial.items() if k != "mip_camera"} == live.conditions(name, 60)
              and record["source_plan"] == plan["source_plan"] and record["track"] == plan["track"]
              and row["finished"] and row["max_kmh"] == 60, "incomplete or different sensor case")
        key = live.COMPARISON[name]
        sha = plan["profiles"][key]
        check(record["active_reference"] == sha and digest(folder / "agent/reference.csv") == sha,
              "comparison route mismatch")
        ref = course.decode(course.checked(prepared / (key + ".csv"), sha))
        run = folder.parent / row["run"]
        q = score.load(run, trial["variant"], sha)
        receipt = json.loads((folder / "execution.json").read_text())
        check(hashlib.sha256(q.tobytes()).hexdigest() == row["trace_sha256"]
              and receipt["frames"] == len(q) and receipt["inputs"]["agent/reference.csv"] == sha,
              "different recorded trace or controller input")
        used = json.loads((run / "inputs.json").read_text())["inputs"]
        fixed = (
            {k: h for k, h in used.items() if k != "reference.csv"},
            {k: record[k] for k in ("limits", "case", "receiver", "beams", "gnss_config")},
            receipt["compiled"], receipt["autoware"], receipt["inputs"]["agent/map.pcd"],
            receipt["inputs"]["scene.glb"],
        )
        check(contract is None or contract == fixed, "different vehicle, controller or scene")
        contract = fixed
        result, trace = score.evaluate(a, e, gates, ref, q, peak_limit=60/3.6)
        check(result["finished"] and all(abs(result[k] - row[k]) < 1e-6 for k in
              ("gate_interval_s", "full_s", "peak_speed_mps", "lateral_p95_m", "unloaded_s")),
              "different scoring or timing")
        progress = np.maximum.accumulate(trace[:, 1])
        times = np.interp(cuts, progress, q[:, 0])
        sectors.append(np.diff(times))
        road_margin = score.physical_margin(q, center, widths, trace=True)
        check(abs(road_margin.min() - row["physical_margin_m"]) < 1e-6, "different physical margin")
        held_margin = score.physical_margin(q, center, held, trace=True)
        check(abs(held_margin.min() - row["held_margin_m"]) < 1e-6
              and abs(trace[held_margin.argmin(), 1] - row["held_margin_at_m"]) < 1e-6,
              "different held-out margin")
        signals = np.c_[q[:, 1:3], q[:, 5]*3.6, q[:, 7:9]*100., np.degrees(q[:, 15:17].mean(1)),
                        road_margin, trace[:, 5]*100., q[:, 0]-times[0], q[:, 19:23].min(1),
                        np.degrees(q[:, 6])]
        data.extend([np.interp(s[samples], progress, col) for col in signals.T])
        data.extend([*ref[samples, :2].T, ref[samples, 2]*3.6])
        if name == "pace":
            curvature = abs(course.geometry(ref[:, :2])[2])
            turns = find_peaks(course.gaussian_filter1d(curvature, 7),
                               distance=85, prominence=.009, height=.021)[0] // 2
        rows.append(dict(series=folder.name, camera="mip_camera" in trial, reference=sha,
                         **{k: row[k] for k in ("run", "full_s", "gate_interval_s", "peak_kmh",
                             "min_margin_m", "held_margin_m", "held_margin_at_m", "physical_margin_m", "lateral_p95_m",
                             "lateral_max_m", "unloaded_s", "passed", "checks", "trace_sha256")}))

    table = np.column_stack(data)
    check(table.shape == (len(samples), 33) and np.isfinite(table).all(), "invalid comparison channels")
    header = ["station_m", "left_e", "left_n", "right_e", "right_n"]
    for prefix in ("pace_", "thu_"):
        header.extend(prefix + field for field in ("east", "north", "speed_kmh", "throttle_pct",
            "brake_pct", "front_deg", "road_margin_m", "tracking_cm", "from_gate_s",
            "min_wheel_n", "yaw_rate_deg_s", "target_east", "target_north", "target_kmh"))
    np.savetxt(out / "telemetry.csv", table, header=",".join(header), comments="", fmt="%.6f", delimiter=",")
    splits = np.column_stack((cuts[:-1], cuts[1:], *sectors, sectors[1]-sectors[0]))
    np.savetxt(out / "sectors.csv", splits, comments="", fmt="%.6f", delimiter=",",
               header="start_m,end_m,pace_s,thu_s,thu_minus_pace_s")
    report = dict(rows=rows, sectors=splits.tolist(), gates=gates.tolist(), turns=turns.tolist(),
                  planned_gate_s=planned_intervals(prepared, plan, s, gates),
                  prepared=prepared.name, alignment=plan["alignment"], passed=all(r["passed"] for r in rows))
    save(out / "comparison.json", report)
    template = Path(__file__).with_name("pix_compare.html").read_text()
    blob = gzip.compress(table.astype("<f4").tobytes(), compresslevel=6, mtime=0)
    path = out / "TM99-60.html"
    path.write_text(template.replace("__RECORDS__", json.dumps(report).replace("<", r"\u003c"))
                    .replace("__SIGNALS__", base64.b64encode(blob).decode()))
    return path


def sensor_view(out):
    """Self-contained sensor review. Score at 50 Hz, plot at 10 Hz in the browser."""
    from pathlib import Path

    from . import pix_localization as pl
    from . import pix_sensors as sensors
    from .pix_cloud import check, digest

    def read(name):
        return json.loads((out / name).read_text())

    summary = read("summary.json")
    check(
        digest(out / "scores.jsonl") == summary["scores_sha256"]
        and digest(out / "receiver.npy") == summary["receiver_sha256"],
        "stale scoring",
    )
    obs = sensors.packets(out)
    paired = np.load(out / "paired.npy")
    refs = np.load(out / "receiver.npy")
    pred = {name: np.load(out / (name + ".npy"), mmap_mode="r") for name in pl.CPP}
    for mode in pl.ROS_MODES:
        pred.update(pl.ros_results(out, mode, paired))
    groups = {key: [] for key in pred}
    index = {key: 0 for key in pred}
    for line in (out / "scores.jsonl").read_text().splitlines():
        r = json.loads(line)
        name = r["config"]
        if r["batch"] is not None:
            ref = refs[r["window"], ::5]
            dx, dy, _ = (pred[name][index[name], ::5, :3] - ref).T
            r["mm"] = (
                np.rint(1000 * (dy * np.cos(ref[:, 2]) - dx * np.sin(ref[:, 2])))
                .astype(int)
                .tolist()
            )
            index[name] += 1
        groups[name].append(r)
    check(all(index[k] == len(pred[k]) for k in pred), "incomplete detail")
    hits = []
    for a in obs:
        hits.append([np.flatnonzero(a[:, col]).tolist() for col in (7, 8)])
    data = dict(
        results=groups,
        summary=summary,
        hits=hits,
        controls=read("commands/summary.json")["methods"],
        isolation=read("isolation.json"),
        repeat=read("repeat_matching.json"),
        conditions=sensors.CASES,
        mount=read("mount/summary.json")["methods"]
        if (out / "mount/summary.json").is_file()
        else {},
    )
    template = Path(__file__).with_name("pix_sensor_view.html").read_text()
    payload = json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":")).replace(
        "<", "\\u003c"
    )
    path = out / "report.html"
    path.write_text(template.replace("/*INSERT_REPLAY*/null", payload))
    return path


def receiver_view(out, report, axis, data):
    """Single-file distance plot of receiver quality, missing scan support and stop requests."""
    names = dict(
        regular="原规则断星",
        downhill="下坡",
        uphill="上坡",
        repeat="下坡筛选复验",
        uniform="固定 5 Hz，无延迟",
        delay_only="固定 5 Hz，实测延迟",
        gaps_only="实测间隔，无延迟",
    )
    traces = []
    for row in report["results"]:
        key = row["key"]
        name = names.get(key)
        if not name:
            group, policy = key.rsplit("_", 1)
            name = names.get(group, group.replace("stress_", "压力种子 ")) + (
                " · 筛选" if policy == "screen" else " · 直接接收"
            )
        stats = row.get("receiver_stats") or {}
        traces.append(
            [
                name,
                round(row["pose_p95_m"] * 100, 2),
                round(row["pose_peak_m"] * 100, 2),
                round(row["pose_yaw_p95_deg"], 2),
                stats.get("propagated_before_stop", stats.get("used_propagated")),
                row.get("stop_station_m"),
                row["qualified"],
            ]
        )
    payload = dict(
        rows=traces,
        length=float(axis[-1, 0]),
        station=axis[:, 0].round(2).tolist(),
        down=data["downhill"]["quality"],
        up=data["uphill"]["quality"],
        gaps=report["results"][0].get("ndt_gaps", []),
        passed=report["qualified"],
        total=report["total"],
        closed=report["scope"] == "CarMaker closed loop",
    )
    html = """<!DOCTYPE html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>天门山 · GNSS 试验</title>
<style>
*{box-sizing:border-box}body{background:#101923;color:#e6edf2;margin:0 auto;padding:28px 4%;max-width:1250px;font:15px/1.65 system-ui,sans-serif}
h1{font-size:clamp(23px,3vw,35px);margin:6px 0}small{letter-spacing:2px;color:#64dbbf}
p{color:#afc0d0;margin:8px 0 18px}section{border:1px solid #334457;background:#182633;border-radius:13px;padding:16px;margin:16px 0}
b{color:#ffce7c}canvas{width:100%;height:158px;display:block;cursor:crosshair}input{width:100%;accent-color:#68dfbe}
i{display:inline-block;width:10px;height:10px;border-radius:3px;margin-right:5px}span{display:inline-block;margin-right:14px}
output{display:block;color:#f1d48e}table{border-collapse:collapse;text-align:right;width:100%;white-space:nowrap;font-variant-numeric:tabular-nums}
th,td{border-bottom:1px solid #344557;padding:7px 10px}td:first-child,th:first-child{text-align:left}th{color:#adc2d2}
tr:hover{background:#283947}button{background:#334354;color:white;font:inherit;border:0;border-radius:4px;padding:1px 8px;cursor:pointer}
</style><small>AUTORACER　/　TM99　/　HOOKE</small><h1>天门山卫星定位退化试验</h1>
<div id="status"></div><p id="note"></p>
<section><div id="legend"></div><canvas id="plot" aria-label="上下坡定位质量及点云缺口"></canvas>
<input type="range" id="cursor" min="0" step="1" aria-label="赛道里程"><output id="readout"></output></section>
<p>拖动滑块检查里程，点击表中停车位置跳转。两向采集均按下坡方向排列。色带显示录制质量投影，压力组另有随机偏移和故障。推算与无解合并标红。</p>
<section style="overflow:auto"><table><thead><tr><th>工况</th><th>横向 P95 / cm</th><th>峰值 / cm</th><th>航向 P95 / °</th>
<th>推算送入次数</th><th>请求停车 / m</th><th>判定</th></tr></thead><tbody id="rows"></tbody></table></section>
<p>横向误差相对于模拟车身。位置误差、恢复时间和故障幅度属于建模假设。接收机试验不能证明实车定位达到同等精度。</p>
<script>
const d=__RECEIVER_DATA__, el=id=>document.getElementById(id);
const c=el("plot"),slider=el("cursor"),colors=["#459c89","#82b6f8","#dfb259","#d490e2","#fa735f","#fa735f"],
labels=["固定解","浮点解","差分解","单点解","推算","无解"];
el("status").textContent=(d.closed?"CarMaker 闭环":"固定车身运动回放")+"　·　质量筛选组通过 "+d.passed+" / "+d.total;
el("note").textContent=d.closed?"检查车辆实际运动、余量、跟踪与用时。":"定位误差统计至首次请求停车或数据末尾。之后仅检查观测生成，无法据此判断停稳或完赛。";
el("legend").innerHTML=labels.map((t,i)=>'<span><i style="background:'+colors[i]+'"></i>'+t+'</span>').join("");
function pick(m){let i=d.station.findIndex(v=>v>=m);slider.value=i<0?d.station.length-1:i;draw()}
function draw(){
 const w=c.clientWidth,h=158,s=devicePixelRatio||1,x=m=>64+(w-74)*m/d.length;
 c.width=w*s;c.height=h*s;const g=c.getContext("2d");g.scale(s,s);g.font="12px system-ui";g.fillStyle="#acc4d4";
 for(let i=0;i<=10;i+=w>600?1:2) g.fillText(i+" km",x(i*1000)-10,15);
 for(const [r,k] of ["down","up"].entries()){
  const y=27+34*r;g.fillStyle="#e4edf4";g.fillText(r?"上坡":"下坡",2,y+15);
  let a=0;for(let b=1;b<=d[k].length;b++) if(d[k][b]!==d[k][a]){
   g.fillStyle=colors[d[k][a]];g.fillRect(x(d.station[a]),y,Math.max(1,x(d.station[b]??d.length)-x(d.station[a])),22);a=b}
 }
 g.fillStyle="#acbfce";g.fillText("点云缺口",2,111);g.fillText("停车请求",2,144);
 g.fillStyle="#ffc75e";for(const v of d.gaps)g.fillRect(x(v.start_m),97,x(v.end_m)-x(v.start_m),17);
 g.fillStyle="#ff8072";for(const row of d.rows)if(row[5]!=null)g.fillRect(x(row[5])-1,128,3,18);
 const i=+slider.value,m=d.station[i];g.fillStyle="white";g.fillRect(x(m),22,1.5,131);
 el("readout").textContent=m.toFixed(1)+" m　下坡 "+labels[d.down[i]]+"　上坡 "+labels[d.up[i]]+
 (d.gaps.some(v=>v.start_m<=m&&v.end_m>=m)?"　缺少匹配支持":"");
}
for(const [label,p,peak,yaw,count,stop,ok] of d.rows){
 const tr=el("rows").insertRow();for(const v of [label,p,peak,yaw,count??"—"])tr.insertCell().textContent=v;
 const td=tr.insertCell();if(stop==null)td.textContent="—";else{const btn=document.createElement("button");btn.textContent=stop.toFixed(1);btn.onclick=()=>{pick(stop);c.scrollIntoView({block:"center"})};td.append(btn)}
 const result=tr.insertCell();result.textContent=ok?"通过":"未通过";result.style.color=ok?"#69dfbc":"#ffa47f"
}
slider.max=d.station.length-1;slider.oninput=draw;window.onresize=draw;c.onclick=e=>pick((e.offsetX-64)*d.length/(c.clientWidth-74));
pick(d.rows.find(r=>r[5]!=null)?.[5]??d.length/2);
</script></html>"""
    dest = out / "report.html"
    dest.write_text(
        html.replace(
            "__RECEIVER_DATA__",
            json.dumps(payload, allow_nan=False, ensure_ascii=False).replace("<", "\\u003c"),
        )
    )
    return dest
