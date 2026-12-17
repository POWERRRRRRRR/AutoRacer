"use strict";
const $ = id => document.getElementById(id);
let modes, system, routeOptions;
const stages = {queued:"排队",running:"运行中",cancelled:"已取消",done:"已完成",failed:"失败",interrupted:"已中断"};
let context, selection, chosen, current, entries=[], version=0, generation=0;
const active=r=>["queued","running"].includes(r.status);
function warning(msg=""){$("alert").textContent=msg;$("alert").hidden=!msg;}
async function api(path,data) {
  const opts=data?{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(data)}:{};
  const res=await fetch("/"+path,opts), obj=await res.json();
  if(!res.ok)throw Error(obj.error||"请求失败");
  return obj;
}
window.onunhandledrejection=e=>warning(e.reason.message);
function options(node,values) {
  node.replaceChildren();
  for(const [key,label] of values)node.add(new Option(label,key));
}
function row(node,name,value) {
  const line=document.createElement("div"), left=document.createElement("span"), right=document.createElement("strong");
  line.className="row";left.textContent=name;right.textContent=value??"未记录";line.append(left,right);node.append(line);
}
function form(){
  const c=context.config, f=$("form");
  selection={...c.request}; f.replaceChildren();$("limitLabel").hidden=true;$("customLimit").value="3";
  for(const [field,title,values] of [
    ["vehicle","底盘",c.vehicles.map(o=>[o.id,o.model+" / "+o.id])],
    ["map","地图与路线",c.courses.map(o=>[o.map,(o.map==="hill"?"山路 · 地理坐标":"室内 · 本地坐标")+" / "+o.id])],
    ["localization","定位", [["ndt_only","NDT · 手动初始化"],["ndt_gnss_init","NDT + GNSS 初始化"],["ndt_gnss_fusion","NDT + GNSS 持续融合"]]],
    ["avoidance","局部避障",[["off","关闭"],["shadow","旁路观察"],["enabled","启用"]]],
    ["profile","性能预设",c.profiles.map(o=>[o.id,o.id+" / "+o.maximum_mps+" m/s"]).concat([["custom","自定义上限"]])]]) {
    const label=document.createElement("label"), s=document.createElement("select");
    label.textContent=title; s.id=field; options(s,values);s.value=selection[field];
    s.onchange=()=>{selection[field]=s.value;
      if(field==="profile")$("limitLabel").hidden=s.value!=="custom";
      if(field==="map")selection.course=c.courses.find(o=>o.map===s.value).id;preview();};
    label.append(s); f.append(label);
  }
  preview();
}
async function preview() {
  const id=++version, node=$("summary");
  node.replaceChildren();$("badge").textContent="校验中";$("json").textContent="";
  $("speed").textContent="—";
  const draft={...selection};
  if(draft.profile==="custom")draft.maximum_mps=$("customLimit").valueAsNumber;
  const r=await api("preview",draft);
  if(id!==version)return;
  $("badge").textContent={match:"静态匹配",conflict:"存在冲突",unknown:"证据不足"}[r.status];
  $("badge").className=r.status==="match"?"":"bad";
  $("car").textContent=context.config.vehicles.find(o=>o.id===selection.vehicle).model;
  $("vehicleKind").textContent=selection.vehicle;
  $("speed").textContent=r.maximum_mps??"—";
  if(r.status==="match"){
    row(node,"激活顺序",r.order.join(" → "));row(node,"所需输入",r.inputs.join(" · "));
    row(node,"轨迹来源",r.trajectory==="candidate"?"避障候选":"参考轨迹");
    row(node,"各方上限",["车辆","批准","适配","控制"].map((s,i)=>s+" "+r.speed_limits[["capability_mps","approved_mps","adapter_mps","controller_mps"][i]]).join(" · ")+" m/s");
    row(node,"配置摘要",r.sha256.slice(0,20));
  }else{
    row(node,"原因",r.reason||r.missing.join(" / "));
    if(r.reason?.includes("maximum_mps"))row(node,"修订建议","输入正数，并检查车辆能力、批准范围和适配器、控制器的上限。");
    if(r.reason?.includes("GNSS"))row(node,"修订建议","当前地图缺少地理基准。可选择手动初始化或改用地理对齐地图。");
  }
  $("json").textContent=JSON.stringify(r,null,2);
}
async function detail(id){
  chosen=id;localStorage.setItem("last",id);
  const r=await api("job",{id});if(id!==chosen)return;
  if(current?.id!==r.id)$("comparison").textContent="";
  current=r;
  const node=$("result");node.replaceChildren();
  row(node,"实验编号",id);row(node,"任务",modes[r.action]);row(node,"状态",stages[r.status]);
  if(r.episode)row(node,"会话",r.episode);
  if(r.elapsed_ms!=null)row(node,"计算耗时",r.elapsed_ms+" ms");
  if(r.error)row(node,"原因",r.error);
  const o=r.result;
  if(o?.metric){
    row(node,"速度 MAE",o.metric.value==null?"无可用样本":o.metric.value.toFixed(4)+" m/s");
    row(node,"有效样本",o.metric.valid+" / "+o.metric.feedback);
    row(node,"排除原因",JSON.stringify(o.metric.excluded));
    for(const [name,t] of Object.entries(o.trajectories))
      row(node,name==="turn"?"恒转率 1 s":"直行 1 s", t.mean_endpoint_error_m==null?"无参考":t.mean_endpoint_error_m.toFixed(4)+" m · 参考为定位估计");
  } else if(o) {
    if(o.use)row(node,"用途",o.use);
    if(r.action==="audit")row(node,"记录的避障模式",system?.avoidance[o.avoidance]||"未知");
    if(o.mismatches)row(node,"当前资产",o.mismatches.join(" · ")||"哈希匹配");
    if(o.paired!=null)row(node,"可对照帧",o.paired);
    if(o.variants){
      for(const v of o.variants)row(node,v.planner+" / "+v.controller,o.paired?
        v.target_controller_mae_mps.toFixed(5)+" / "+v.comparison_gate_mae_mps.toFixed(5)+" m/s":"无有效帧");
      row(node,"两列 MAE","目标与控制 / 输出与门控 · 仅录制对齐");
    }
    if(o.probes)row(node,"替身检查","4 项通过，不代表模型性能");
    if(o.exploratory)row(node,"留出段变化",o.improvement_m.toFixed(5)+" m · 仅探索");
    if(o.hooke2)row(node,"迁移限制","两车均未放行，详见阻塞项");
    if(o.outcome)row(node,"驾驶结果",o.outcome);
  }
  $("raw").textContent=JSON.stringify(r,null,2);$("tools").hidden=false;$("cancel").disabled=!active(r);
  $("download").disabled=active(r);$("again").disabled=active(r);
  const pick=$("other"), prior=preferred||pick.value;
  const opposite={replay:"straight",straight:"replay"}[r.action];
  options(pick,entries.filter(e=>e.episode===r.episode&&e.status==="done"&&e.action===opposite).map(e=>[e.id,modes[e.action]+" / "+e.id.slice(0,10)]));
  if([...pick.options].some(o=>o.value===prior))pick.value=prior;
  $("compare").disabled=!pick.value||!o?.metric;
}
async function refresh(){
  const count=++generation, items=await api("jobs");
  if(count!==generation)return;
  entries=items;
  if(!chosen)chosen=localStorage.getItem("last");
  if(!entries.some(x=>x.id===chosen))chosen=entries[0]?.id;
  const list=$("list");list.replaceChildren();
  if(!entries.length)list.textContent="尚无实验记录";
  for(const e of entries){
    const b=document.createElement("button"), sub=document.createElement("span");
    b.className=chosen===e.id?"selected":"";b.textContent=modes[e.action]+" · "+stages[e.status];
    sub.textContent=new Date(e.created*1000).toLocaleString()+" / "+e.id.slice(0,8);
    b.append(sub);b.onclick=()=>{chosen=e.id;refresh()};list.append(b);
  }
  if(chosen)await detail(chosen);
}
async function submit(parent=null) {
  const btn=parent?$("again"):$("submit");btn.disabled=true;
  try {
    const action=parent?current.action:$("action").value,episode=parent?current.episode:$("episode").value;
    const ticket=crypto.randomUUID().replaceAll("-","");
    chosen=(await api("submit",{ticket,action,episode,parent})).id;
    warning();await refresh();
  }finally{btn.disabled=false;}
}
function tab(run){
  $("home").hidden=true;$("homeTab").classList.remove("selected");
  $("routes").hidden=true;$("routesTab").classList.remove("selected");
  $("sim").hidden=true;$("simTab").classList.remove("selected");
  $("preview").hidden=run;$("runs").hidden=!run;warning();
  $("runsTab").classList.toggle("selected",run);$("previewTab").classList.toggle("selected",!run);
  if(run)refresh();
}
function home(){
  tab(false);$("preview").hidden=true;$("home").hidden=false;
  $("previewTab").classList.remove("selected");$("homeTab").classList.add("selected");
}
function inventory(){
  $("sourceInfo").textContent="本仓源码 "+system.source_sha256.slice(0,16)+" · "+system.maps.length+" 组地图与路线";
  for(const [key,v] of Object.entries(system.vehicles)){
    const card=document.createElement("article"),title=document.createElement("h2"),b=document.createElement("button");
    title.textContent=v.label;card.append(title);
    row(card,"产品安装",v.missing_packages.length?"缺少 "+v.missing_packages.join("、"):"已找到指定包");
    row(card,"轴距 / 最大转角",v.model.wheel_base_m+" m / "+v.model.max_steering_tire_angle_rad+" rad");
    row(card,"运行方案",v.model.profile?v.model.profile+" · "+v.model.maximum_speed_mps+" m/s":"缺少实车方案");
    b.textContent="核查 "+v.label+" 路线";b.className="primary";b.id="open-"+key;
    b.onclick=()=>{$("planVehicle").value=key;$("routesTab").click();};
    b.disabled=!system.maps.length;card.append(b);$("platforms").append(card);
  }
  row($("simInventory"),"部署包",system.simulation.bundle.slice(0,16));
  row($("simInventory"),"性能预设",Object.keys(system.simulation.profiles).length+" 组");
  row($("simInventory"),"访问范围",context.simulation?"远端仿真诊断":"本地快照");
  row($("runInventory"),"本机会话",context.episodes.length+" 份");
  row($("runInventory"),"实验类型",Object.keys(modes).length+" 种");
  row($("runInventory"),"执行范围","离线 · 无车辆写入");
}
async function start(){
  context=await api("context");modes=context.actions;form();
  $("homeTab").onclick=home;
  $("openSim").onclick=()=>$("simTab").click();
  $("openRuns").onclick=()=>$("runsTab").click();
  try{
    system=await api("system");inventory();
    options($("planVehicle"),Object.entries(system.vehicles).map(([k,v])=>[k,v.label]));
    options($("planAvoid"),Object.entries(system.avoidance));
    $("planAvoid").value="off";
    $("planVehicle").value="rc";
  }catch(e){$("sourceInfo").textContent=e.message;}
  options($("simProfile"),Object.keys(context.sim_profiles || {}).map(k=>[k,profileLabel(k)]));
  $("simProfile").value="cap10";
  $("checkPlan").onclick=checkPlan;
  for(const id of ["planVehicle","planLoc","planAvoid"])$(id).onchange=clearPlan;
  options($("episode"),context.episodes.map(e=>[e,e]));
  const sample=context.episodes.find(e=>e.startsWith("20261015T171652"));
  if(sample)$("episode").value=sample;
  options($("action"),Object.entries(modes).filter(([k])=>context.episodes.length||k==="research"));
  $("action").onchange=()=>{$("episode").disabled=$("action").value==="research";};
  $("form").onsubmit=e=>e.preventDefault();
  $("customLimit").oninput=preview;
  $("simTab").onclick=()=>{
    tab(false);$("preview").hidden=true;$("sim").hidden=false;
    $("previewTab").classList.remove("selected");$("simTab").classList.add("selected");
    simulations();
    if(context.simulation){previewSim();syncSim();}
  };
  $("routesTab").onclick=async()=>{
    tab(false);$("preview").hidden=true;$("routes").hidden=false;
    $("previewTab").classList.remove("selected");$("routesTab").classList.add("selected");
    const maps=await api("routes");
    options($("routePick"),maps.map(m=>[m,m]));
    $("routePick").onchange=screenRoute;
    $("screenRoute").onclick=screenRoute;
    if(maps.length)screenRoute();else warning("未找到本机产品地图和路线。");
  };
  $("reloadSim").onclick=()=>simulations();
  $("routesTab").hidden=context.simulation===undefined;
  if(context.simulation){
    document.querySelector(".mode").textContent="● 仿真诊断 · 无实车入口";
    $("simIntro").textContent="使用替代车身网格，激光遮挡可能变化。仅运行远端仿真。短测不参与全程验收。";
    $("dispatch").hidden=false;
    $("launchSim").onclick=launchSim;
    $("syncSim").onclick=()=>syncSim();
    $("stopSim").onclick=()=>syncSim("stop",{ticket:live.ticket});
    for(const id of ["simLoc","simProfile","simScope"])$(id).onchange=previewSim;
  }
  $("reset").onclick=form;$("previewTab").onclick=()=>tab(false);$("runsTab").onclick=()=>tab(true);
  $("refresh").onclick=refresh;$("submit").onclick=()=>submit();$("again").onclick=()=>submit(chosen);
  $("cancel").onclick=async()=>{await api("cancel",{id:chosen});await refresh();};
  $("other").onchange=()=>{$("comparison").textContent="";};
  $("compare").onclick=async()=>{const a=chosen,b=$("other").value,c=await api("compare",{a,b});
    if(a!==chosen||b!==$("other").value)return;
    $("comparison").textContent="恒转率相对直行的末端误差变化 "+c.delta_m.toFixed(5)+" m（"+c.samples+" 个参考点）";};
  $("download").onclick=async()=>{
    const id=current.id;
    const report=await api("export",{id});
    const a=document.createElement("a");a.href=URL.createObjectURL(new Blob([JSON.stringify(report,null,2)],{type:"application/json"}));
    a.download="AutoRacer-"+id+".json";a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000);
  };
  setInterval(()=>{if(!$("runs").hidden&&entries.some(active))refresh();},1100);
}
start();

async function simulations(preferred){
  const pick=$("simPick"), prior=preferred||pick.value, stats=$("simStats"), archive=$("archives");
  stats.replaceChildren();archive.replaceChildren();$("simDetails").hidden=true;
  const {runs,history,attempts=[],deployment}=await api("simulations");
  $("deployment").replaceChildren();
  row($("deployment"),"部署包",deployment.launcher.slice(0,16));
  row($("deployment"),"其他版本或未绑定",deployment.other_versions_or_unmanaged+" 份");
  const verdict={smoke:"短测",incomplete:"未完成",passed:"通过",rejected:"未通过"};
  for(const item of deployment.reports){
    row($("deployment"),planLabel(item.config),verdict[item.outcome]);
    const h=item.headroom;
    for(const [k,label,unit] of [["physical_margin_m","道路余量","m"],["heading_p95_deg","航向 P95","°"],
        ["tracking_heading_max_deg","跟踪航向峰值","°"],["speed_peak_mps","速度上界","m/s"],
        ["tracking_p95_m","横向误差","m"],["localization_p95_m","定位误差","m"],["apply_age_p95_s","命令龄期","s"],
        ["steady_speed_max_mps","稳态速度","m/s"]]){
      if(h[k]<0){
        row($("deployment"),label+"差额",(-h[k]).toFixed(3)+" "+unit+" · 阈值 "+item.limits[k].toFixed(3)+" "+unit);
        $("deployment").lastChild.classList.add("issue");
      }
    }
  }
  $("attemptPanel").hidden=!attempts.length;
  $("attemptList").replaceChildren();
  for(const a of attempts){
    row($("attemptList"),new Date(a.started*1000).toLocaleString(),planLabel(a.config)+" · "+phaseNames[a.status]+" · "+a.ticket.slice(0,10));
  }
  for(const r of runs)r.event=attempts.find(a=>a.ticket===r.managed?.ticket)?.event;
  for(const [key,title] of [["full_tm99_downhill","全程"],["prototype_segment","区段"]]){
    const h=history[key];row(archive,title,h?h.PASS+" 通过 · "+h.FAIL+" 未通过":"无记录");
  }
  options(pick,runs.map(r=>[r.session,r.session.slice(8,16)+" · "+r.session.slice(17,23)+" / "+r.variant+(r.managed?" · "+planLabel(r.managed.config):"")+(r.instrumented?" · 详细记录":"")]));
  pick.disabled=!runs.length;
  if(!runs.length){stats.textContent="尚未导入 TM99 会话。";return;}
  if(runs.some(r=>r.session===prior))pick.value=prior;
  pick.onchange=()=>renderSimulation(runs.find(r=>r.session===pick.value),runs);
  pick.onchange();
}
function renderSimulation(r,runs){
  const stats=$("simStats"), m=$("simMeasures"), v=r.metrics;
  stats.replaceChildren();m.replaceChildren();$("simDetails").hidden=false;
  const label={INCOMPLETE:"未完成",RUNNING:"采样时运行中",PASS:"通过",FAIL:"未通过",absent:"无终态报告"};
  if(r.managed){
    row(stats,"运行配置",planLabel(r.managed.config));
    const exceed=v.speed_peak_mps-r.managed.limit_mps;
    if(exceed>0){
      row(stats,"峰值高于规划限速","+"+exceed.toFixed(3)+" m/s");
      stats.lastChild.classList.add("issue");
    }
  }
  if(r.event){
    const e=r.event;
    row(stats,"故障记录",e.reason+" · "+e.now_sec.toFixed(3)+" s");
    stats.lastChild.classList.add("issue");
    row(stats,"源数据龄期",e.source_age_sec+" s / "+e.source_timeout_sec+" s");
    row(stats,"接收龄期",e.receipt_age_sec.toFixed(4)+" s / "+e.receipt_timeout_sec+" s");
    if(e.source_excess_ns===0&&e.source_age_sec>e.source_timeout_sec)
      row(stats,"时间边界","日志按纳秒重算恰等于阈值，浮点秒相减略超。保留故障结论。");
  }
  row(stats,"车体外观",r.proxy?"外廓替代网格 · 仅诊断":"未确认替代网格");
  row(stats,"路线进度",r.progress_m.toFixed(1)+" / "+r.course_m.toFixed(1)+" m");
  row(stats,"运行结果",(r.managed?.status==="sampled"?"已完成短测 · 未跑全程":label[r.runtime])+(r.ended==="SIM_ABORT"?" · 中止":""));
  row(stats,"原工程合同",r.managed?.config.scope==="smoke"?"短测不作全程判定":label[r.contract]);row(stats,"停稳确认",r.stopped?"已确认":"未确认");
  if(r.peer_count)row(stats,"同路线归档",r.peer_count+" 份全程合同，"+r.peer_pass+" 份通过，版本各异");
  const t=r.samples.at(-1)?.[0]||0, high=Math.max(10,Math.ceil(Math.max(0,...r.samples.map(x=>x[2]))/10)*10);
  $("ymid").textContent=high/2;$("ymax").textContent=high;$("xmax").textContent=t.toFixed(1)+" s";
  $("spark").setAttribute("points",r.samples.map(x=>(38+558*x[0]/(t||1))+","+(170-160*Math.max(0,x[2])/high)).join(" "));
  $("chartNote").textContent=t?r.samples.length+" 个仿真日志采样点 · 约每秒一次，负速度按零显示":"没有有效行驶区间";
  for(const [name,value,unit] of [["峰值车速",v.speed_peak_mps,"m/s"],["最小道路余量",v.physical_margin_m,"m"],
    ["横向误差 P95",v.tracking_p95_m,"m"],["定位误差 P95",v.localization_p95_m,"m"],["控制时龄 P95",v.apply_age_p95_s,"s"],
    ["仿真 / 墙钟",v.sim_wall,""]])row(m,name,value==null?"无数据":value.toFixed(3)+" "+unit);
  if(r.contract!=="absent"){
    row(stats,"合同通过项",(37-r.failed_checks.length)+" / 37");
    const labels={"localization_xy_p95":"定位误差 P95","heading_error_p95":"航向误差 P95","course_tracking_heading_error_max":"跟踪航向峰值",
                  "physical_road_margin":"最小道路余量","steady_speed_error_max":"稳速误差峰值"};
    for(const [key,value,unit,limit] of [
      ["physical_road_margin",v.physical_margin_m,"m","≥ 0.20"],
      ["localization_xy_p95",v.localization_p95_m,"m","≤ 1.00"],
      ["heading_error_p95",v.heading_p95_deg,"°","≤ 3.00"],
      ["course_tracking_heading_error_max",v.tracking_heading_max_deg,"°","≤ 8.00"],
      ["steady_speed_error_max",v.steady_speed_max_mps,"m/s","≤ 1.00"]]){
      if(value!=null&&r.failed_checks.includes(key)){
        row(stats,labels[key],value.toFixed(3)+" "+unit+"  ·  要求 "+limit+" "+unit);
        stats.lastChild.classList.add("issue");
      }
    }
  }
  row(m,"故障原因数",r.faults);
  if(r.ndt_timeout){
    const w=r.ndt_timeout;
    row(stats,"NDT 位姿过期","接收间隔 "+w.receipt_age_sec.toFixed(3)+" s / "+w.receipt_timeout_sec+" s，数据龄期 "+w.source_age_sec.toFixed(3)+" s / "+w.source_timeout_sec+" s");
    stats.lastChild.classList.add("issue");
  }
  if(r.ndt_peak)row(m,"已保留位姿最大龄期",r.ndt_peak[0].toFixed(3)+" s · 仅含 150 ms 窗口内的位姿");
  if(r.ndt_gap){
    const [missing,total,n,start,end,quality]=r.ndt_gap;
    row(m,"NDT 空值",missing+" / "+total+" 个采样点（无位姿或超出记录窗口）");
    row(m,"最长连续空值",n+" 个，"+start.toFixed(1)+" 至 "+end.toFixed(1)+" m，其中 "+quality+" 个有同期配准质量记录");
  }
  if(r.ndt_window){
    const [n,missing,fresh,median,all]=r.ndt_window;
    row(m,"8,230 ± 25 m",missing+" / "+n+" 个位姿空值。"+fresh+" 个新鲜耗时样本的中位数 "+
        median.toFixed(2)+" ms，本次全部采样为 "+all.toFixed(2)+" ms");
  }
  for(const [key,title] of [["min_physical_road_margin","最小余量位置"],["max_localization_xy_error","最大定位误差位置"]]){
    const pos=r.extrema_m[key], prior=r.nearby?.[key];
    if(pos!=null)row(m,title,pos.toFixed(1)+" m"+(prior?" · 同路线历史有 "+prior[0]+"/"+prior[1]+" 份记录的极值在前后 10 m 内":""));
  }
  if(r.failed_checks.length)row(m,"未通过项",r.failed_checks.join(" · "));
  if(r.clearance){
    const c=r.clearance;
    row(m,"余量复算",(c.side==="right"?"右":"左")+"侧路宽 "+c.extent_m.toFixed(3)+" − 车身半宽 "+
        c.half_width_m.toFixed(4)+" − 航向占宽 "+c.heading_sweep_m.toFixed(3)+" − 向该侧偏移 "+
        c.toward_edge_m.toFixed(3)+" ≈ "+c.margin_m.toFixed(3)+" m");
  }
  const other=runs.find(x=>x.session===r.paired_session);
  if(other){
    row(m,"对照组",other.variant+" · "+other.session.slice(8,23));
    for(const [title,k] of [["定位 P95","localization_p95_m"],["横向 P95","tracking_p95_m"],["道路余量","physical_margin_m"]]){
      if(v[k]!=null&&other.metrics[k]!=null){
        const change=v[k]-other.metrics[k];
        row(m,title+"差值",(change>0?"+":"")+change.toFixed(3)+" m · 本组减对照");
      }
    }
  }
  $("simNote").textContent="原工程合同只适用于这次运行。缺少五类工况的配对回归，不作稳健性或实车放行结论。";
  $("simHash").textContent=r.session+"\nSHA-256  "+r.sha256+(r.managed?"\n"+JSON.stringify(r.managed,null,2):"");
}

const phaseNames={idle:"就绪",starting:"正在启动",running:"运行中",stopping:"正在停止",collecting:"正在校验报告",
  sampled:"短测已结束",passed:"全程合同通过",rejected:"全程合同未通过",failed:"运行或报告采集失败",
  unconfirmed:"配置回读不符或缺失",cancelled:"已停止",timeout:"已超时",interrupted:"监控中断"};
let live=null, syncing=false, nextPoll;
function profileLabel(key){
  const pair=context.sim_profiles?.[key];
  if(!pair)return key;
  return (key==="course"?"原路线":pair[0]+" m/s")+" · "+pair[1]+" m/s²";
}
function planLabel(c){
  const profile=profileLabel(c.profile);
  return [c.localization==="fusion"?"融合":"NDT 对照",profile,c.scope==="smoke"?"短测":"全程"].join(" · ");
}
let simReview=null, simVersion=0;
function simSelection(){
  return {vehicle:$("simVehicle").value,route:$("simRoute").value,localization:$("simLoc").value,
                profile:$("simProfile").value,scope:$("simScope").value};
}
async function previewSim(){
  const ver=++simVersion;
  simReview=null;$("simPlan").textContent="正在复核仿真方案…";
  try{
    const plan=await api("sim/plan",simSelection());
    if(ver!==simVersion)return;
    simReview=plan;
    $("simPlan").textContent=planLabel(plan.config)+" · 方案 "+plan.plan_sha256.slice(0,16);
  }catch(e){if(ver===simVersion)$("simPlan").textContent=e.message;}
}
function launchSim(){
  const config=simSelection();
  if(!simReview||Object.keys(config).some(k=>config[k]!==simReview.config[k])){
    previewSim();warning("请核对更新后的仿真方案。");return;
  }
  syncSim("start",{ticket:crypto.randomUUID().replaceAll("-",""),config,plan_sha256:simReview.plan_sha256});
}
async function syncSim(op="status",payload={}){
  if(syncing)return;
  syncing=true;clearTimeout(nextPoll);
  for(const id of ["launchSim","stopSim","syncSim"])$(id).disabled=true;
  try{
    const job=await api("sim/"+op,payload);
    const busy=["starting","running","stopping","collecting"].includes(job.status);
    const changed=!busy&&job.ticket&&(job.ticket!==live?.ticket||job.status!==live?.status);
    live=job;
    $("liveStatus").textContent=phaseNames[job.status]||"未知状态";
    $("liveStatus").classList.toggle("bad",["rejected","failed","unconfirmed","timeout","interrupted"].includes(job.status));
    $("liveConfig").textContent=job.config?planLabel(job.config):"等待启动";
    for(const [i,id,unit] of [[0,"liveTime"," s"],[1,"liveDistance"," m"],[2,"liveSpeed"," m/s"]]){
      $(id).textContent=job.latest?job.latest[i].toFixed(i===2?2:1)+unit:"—";
    }
    $("liveNote").textContent=[
      job.session,job.confirmed?"启动配置已回读":"",job.nodes_ready?"已发现 ROS 节点":"",
      busy&&!job.latest?"等待 CarMaker 进度记录":"",
      job.snapshot?"报告已保存":(job.status==="failed"?"请检查本次远端日志":""),
      job.status==="sampled"?"短测未做全程判定":""
    ].filter(Boolean).join("  ·  ");
    $("liveData").textContent=JSON.stringify(job,null,2);
    $("launchSim").disabled=busy||!Object.hasOwn(phaseNames,job.status);
    $("stopSim").disabled=!["running","starting"].includes(job.status);
    for(const id of ["simLoc","simProfile","simScope"])$(id).disabled=busy;
    if(busy){
      $("simLoc").value=job.config.localization;
      $("simProfile").value=job.config.profile;
      $("simScope").value=job.config.scope;
      if(simReview&&Object.keys(job.config).some(k=>simReview.config[k]!==job.config[k]))previewSim();
      nextPoll=setTimeout(()=>syncSim(),2500);
    }
    if(changed)await simulations(job.session);
    try{await showTrace(job);}catch(e){$("simTrace").hidden=true;$("liveNote").textContent+=" · 路线未能校验";}
  }catch(e){
    $("simTrace").hidden=true;
    $("liveStatus").textContent="状态待确认";
    $("liveStatus").classList.add("bad");
    $("liveNote").textContent=e.message+" 请同步状态，勿重复启动。";
  }finally{
    $("syncSim").disabled=false;syncing=false;
  }
}

function drawCourse(svg,points,station,liveMode){
  const xs=points.map(p=>p[1]),ys=points.map(p=>p[2]);
  const left=Math.min(...xs),top=Math.max(...ys),w=Math.max(...xs)-left,h=top-Math.min(...ys);
  const scale=Math.min(528/(w||1),216/(h||1));
  const coords=points.map(([s,x,y])=>[280+(x-left-w/2)*scale,125+(top-y-h/2)*scale]);
  const index=points.findIndex(p=>p[0]>=station);
  const stop=index<0?points.length-1:index;
  function add(tag,attrs){
    const node=document.createElementNS("http://www.w3.org/2000/svg",tag);
    for(const [k,v] of Object.entries(attrs))node.setAttribute(k,v);
    svg.append(node);
  }
  function line(path,color){
    add("polyline",{points:path.map(p=>p.join(",")).join(" "),fill:"none",stroke:color,"stroke-width":3,"stroke-linejoin":"round"});
  }
  svg.replaceChildren();
  line(coords,liveMode?"#668197":"#66e3be");
  if(liveMode)line(coords.slice(0,stop+1),"#66e3be");
  const [cx,cy]=coords[stop];
  add("circle",{cx,cy,r:6,fill:liveMode?"#66e3be":"#f88164",stroke:"#fff","stroke-width":2});
}
let planShape;
async function showTrace(job){
  const t=job.telemetry;
  $("simTrace").hidden=!t;
  if(!t)return;
  if(!planShape)planShape=await api("sim/route",{});
  drawCourse($("livePlot"),planShape.points,t.progress_s_m,true);
  const n=$("traceStats");n.replaceChildren();
  row(n,"路线里程",t.progress_s_m.toFixed(1)+" / "+planShape.points.at(-1)[0].toFixed(1)+" m");
  row(n,"规划限速回读",job.config.profile==="course"?"原路线 · "+t.configured_speed_limit_mps+" m/s":t.configured_speed_limit_mps+" m/s");
  row(n,"已记录峰值",t.max_speed_mps.toFixed(2)+" m/s");
  if(t.max_speed_mps>t.configured_speed_limit_mps)n.lastChild.classList.add("issue");
}
let routeVersion=0, planVersion=0;
function clearPlan(){
  planVersion++;
  $("planResult").replaceChildren();
  $("planProof").textContent="";
  const selection=routeOptions?.[$("planVehicle").value];
  const blockers=selection?.blockers||[];
  for(const option of $("planAvoid").options)option.disabled=!selection?.avoidance.includes(option.value);
  if(!selection?.avoidance.includes($("planAvoid").value))$("planAvoid").value="off";
  $("assetNote").textContent=selection?.avoidance_note||"";
  $("planResult").textContent=blockers.join(" · ");
  $("checkPlan").disabled=!!blockers.length||!$("planLoc").value;
}
async function checkPlan(){
  clearPlan();
  const ver=planVersion, out=$("planResult");
  $("checkPlan").disabled=true;
  out.textContent="正在校验本仓资产并生成临时参数…";
  try{
    const p=await api("plan",{map:$("routePick").value,vehicle:$("planVehicle").value,
      localization:$("planLoc").value,avoidance:$("planAvoid").value});
    if(ver!==planVersion)return;
    out.replaceChildren();
    row(out,"运行方案",p.profile);
    row(out,"方案摘要",p.plan_sha256.slice(0,16));
    row(out,"方案限速",p.envelope.max_speed_mps+" m/s");
    row(out,"路线实算峰值",p.planned_peak_mps+" m/s");
    row(out,"纵向加速度",p.envelope.max_decel_mps2+" 至 "+p.envelope.max_accel_mps2+" m/s²");
    row(out,"侧向加速度上限",p.envelope.max_lateral_accel_mps2+" m/s²");
    row(out,"设备与行驶授权","未检查设备 · 无执行权");
    if(p.published_profile_matches===false)row(out,"发布时方案","与当前方案不同，已重新生成");
    $("planProof").textContent=JSON.stringify(p,null,2);
  }catch(e){if(ver===planVersion)out.textContent="未通过 · "+e.message;}
  finally{if(ver===planVersion)$("checkPlan").disabled=false;}
}
async function screenRoute(){
  routeOptions=null;options($("planLoc"),[]);clearPlan();
  const ver=++routeVersion, info=$("routeInfo"),limits=$("routeLimits");
  for(const id of ["routePlot","rcModel","hooke2Model","routeRaw","routeLimits"])$(id).replaceChildren();
  info.textContent="正在核对路线、点云和产品配置…";warning();
  try{
    const r=await api("route",{map:$("routePick").value});
    if(ver!==routeVersion)return;
    routeOptions=r.options;const modes=system?.localization||{};
    options($("planLoc"),r.map_modes.map(k=>[k,modes[k]]));clearPlan();
    info.replaceChildren();
    row(info,"路线长度",r.shape.length_m.toFixed(1)+" m");
    row(info,"最大曲率位置",r.shape.peak_s_m.toFixed(1)+" m");
    row(info,"点云分块",r.tiles+" 个哈希相符");
    row(info,"地图绑定",r.map_mismatches.length?"不一致 · "+r.map_mismatches.join(" / "):"四项摘要匹配");
    if(r.map_mismatches.length)info.lastChild.classList.add("issue");
    row(info,"地图未排除模式",r.map_modes.map(m=>({ndt_only:"NDT",ndt_gnss_init:"GNSS 初始化",ndt_gnss_fusion:"持续融合"})[m]).join(" / ")||"无法确认");
    row(info,"路线声明速度",r.course_speed_mps+" m/s");
    drawCourse($("routePlot"),r.shape.points,r.shape.peak_s_m,false);
    for(const [k,m] of Object.entries(r.models)){
      const node=$(k+"Model");
      if(!node)continue;
      row(node,"轴距",m.wheel_base_m+" m");
      row(node,"需求 / 上限",m.required_rad.toFixed(3)+" / "+m.max_steering_tire_angle_rad.toFixed(3)+" rad");
      row(node,"名义转角",m.feasible?"几何可行":"超限，需重做路线几何");
      if(!m.feasible)node.lastChild.classList.add("issue");
      if(k==="rc")row(node,"当前配置速度",m.maximum_speed_mps+" m/s");
    }
    row(limits,"RC 性能文件",r.profile_matches===null?"路线未提供审批摘要":r.profile_matches?"与审批摘要一致":"与路线审批摘要不同");
    row(limits,"Hooke2 迁移","仍需核对参考点、标定与独立性能配置");
    row(limits,"运行权限","仅静态核查，禁止据此放行");
    const {shape,...details}=r;
    $("routeRaw").textContent=JSON.stringify(details,null,2);
  }catch(e){if(ver===routeVersion)info.textContent="无法完成核查 · "+e.message;}
}
