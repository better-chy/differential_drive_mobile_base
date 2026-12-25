"use strict";
const $ = id => document.getElementById(id);
const pad=$("pad"), stick=$("stick"), hint=$("hint"), arm=$("arm"), stopBtn=$("stop");
const reverse=$("reverse");
let reversing=false;
let socket, state, pointer=null, x=0, y=0, limit=25, last=0, blocked=false;
function send(op, extra={}) {
  if(socket?.readyState===1) socket.send(JSON.stringify({op, stamp:state?.stamp, ...extra}));
}
const active=()=>state?.mine && state.phase==="active" && !blocked && !document.hidden;
let auto=false, video=null, retryAt=0;
const fields=["speed","distance","turn"];
const views=[$("raw"),$("debug")];
for(const c of views){
  c.parentElement.onclick=()=>{
    const big=c.parentElement.classList.contains("expanded");
    for(const v of views)v.parentElement.classList.remove("expanded");
    if(!big)c.parentElement.classList.add("expanded");
  };
}
const labels={starting:"正在选取目标…",preview:"拍照预览",auto_arm:"底盘确认中",following:"自动跟随"};
const states={SEARCHING:"寻找目标",LOCKED:"目标已锁定",LOST_COASTING:"短时丢失",REACQUIRE:"已停车 · 等待确认目标",IDLE:"已暂停"};
const waitReasons={
  "no person":"未检测到人体",
  "outside lock range":"请站在车前中央，距离 0.65～2.8 米",
  "appearance mismatch":"衣着与照片匹配度低",
  "position jump":"位置跳变，正在确认",
  "depth jump":"深度突变，正在确认",
  "ambiguous people":"多人相似，等待目标分开",
  "overlapping people":"人体框重叠，等待目标分开",
  "confirming photo match":"正在连续确认目标"
};
function values(){
  return Object.fromEntries(fields.map(id=>[id,Number($(id).value)/100]));
}
function showValues(){
  fields.forEach((id,i)=>{
    document.querySelector('output[for="'+id+'"]').textContent=values()[id].toFixed(2)+[" m/s"," m"," rad/s"][i];
  });
}
for(const id of fields) $(id).oninput=()=>{
  showValues();
  try{localStorage.setItem("agx.params.v3",JSON.stringify(values()));}catch{}
};
function setValues(v){
  for(const id of fields) if(Number.isFinite(v?.[id])) $(id).value=Math.round(v[id]*100);
  showValues();
}
try{
  const prev=JSON.parse(localStorage.getItem("agx.params.v2")) || JSON.parse(localStorage.getItem("agx.params"));
  const speed=prev?.speed<.32 ? prev.speed : 1.10;
  setValues(JSON.parse(localStorage.getItem("agx.params.v3")) || {...prev,speed});
}catch{showValues();}
function clearView(c){
  c.getContext("2d").clearRect(0,0,c.width,c.height);
  c.parentElement.classList.remove("live");
}
function closeVideo(){
  if(video)video.close();
  video=null; views.forEach(clearView);
}
function stream(token){
  if(!token || !auto || document.hidden){if(video)closeVideo();return;}
  if(video || performance.now()<retryAt)return;
  const ws=video=new WebSocket("ws://"+location.host+"/video");
  ws.binaryType="arraybuffer";
  ws.onopen=()=>ws.send(token);
  ws.onclose=()=>{if(video===ws){video=null;retryAt=performance.now()+800;views.forEach(clearView);}};
  ws.onmessage=e=>{
    const c=views[new Uint8Array(e.data,0,1)[0]];
    const img=new Image();
    const url=URL.createObjectURL(new Blob([e.data.slice(1)],{type:"image/jpeg"}));
    img.onload=()=>{
      if(video===ws){
        c.getContext("2d").drawImage(img,0,0,c.width,c.height);
        c.parentElement.classList.add("live");
        c.updated=performance.now();
      }
      URL.revokeObjectURL(url);
    };
    img.onerror=()=>URL.revokeObjectURL(url);
    img.src=url;
  };
}
function selectMode(on){
  if(state && state.phase!=="locked" && state.mine)return;
  auto=on;
  document.documentElement.classList.toggle("driving",!auto);
  if(auto)window.scrollTo(0,0);
  else requestAnimationFrame(guardTop);
  $("layout").classList.toggle("auto",auto);
  $("manualPanel").hidden=auto;
  $("followPanel").hidden=!auto;
  $("auto").setAttribute("aria-pressed",String(auto));
  $("manual").setAttribute("aria-pressed",String(!auto));
  $("tip").textContent=auto?"跟随启动后断线仍会行驶 · 离开前请停车":"从中心拖动 · 松手回零 · 空格停车";
  if(state) renderFollow(state);
}
$("auto").onclick=()=>selectMode(true);
$("manual").onclick=()=>selectMode(false);
for(const op of ["follow","preview"]) $(op).onclick=()=>{
  if(!$(op).disabled && !document.hidden){
    center();send(op,{values:values()});$(op).disabled=true;
  }
};
const poses={front:"正面",back:"背面"};
for(const side of Object.keys(poses)){
  $(side).onclick=()=>{
    if(!$(side).disabled && !document.hidden)send("capture",{side});
  };
}
function renderPhotos(enrollment){
  $("photos").hidden=!enrollment;
  const shots=enrollment?.shots || {};
  for(const [side,label] of Object.entries(poses)){
    const button=$(side), image=button.querySelector("img");
    const taken=!!shots[side];
    button.disabled=!enrollment || enrollment.pending || (side==="back" && !shots.front);
    button.classList.toggle("taken",taken);
    button.querySelector("span").textContent=(taken?"重拍":"拍")+label;
    if(!taken)image.removeAttribute("src");
    else if(enrollment.images?.[side])image.src="data:image/jpeg;base64,"+enrollment.images[side];
    image.hidden=!taken;
  }
  const tip=$("photoTip");
  tip.classList.toggle("warn",!!enrollment?.error);
  tip.textContent=!enrollment?"开始前请用小车相机拍一张正面照和一张背面照。":
    enrollment.pending?"正在拍摄…":enrollment.error ||
    (!shots.front?"请单独站在车前约 1.5 至 2 米处，面向相机拍正面。":
     !shots.back?"请转身背对相机，站稳后拍背面。":
     "请确认两张照片是同一人的正面和背面。重拍正面后需再拍背面。");
}
function renderFollow(s){
  const free=s.phase==="locked" && !s.busy;
  const status=labels[s.phase], data=s.tracking||{};
  $("manual").disabled=$("auto").disabled=s.mine && !free;
  arm.hidden=auto;
  arm.disabled=!free || !s.ready;
  $("follow").hidden=!auto;
  const enrollment=s.enrollment;
  renderPhotos(enrollment);
  $("photoTip").hidden=!free && !enrollment;
  $("follow").disabled=!s.warm || !s.ready || !enrollment?.shots.front ||
    !enrollment.shots.back || enrollment.pending;
  $("follow").textContent=status && s.phase!=="preview"?status:"开始跟随";
  $("settings").disabled=!free && !enrollment;
  $("preview").disabled=!free || !s.warm;
  $("preview").hidden=!!status;
  if(s.values && !s.mine)setValues(s.values);
  if(status)$("mode").textContent=status;
  if(s.busy && s.phase==="locked")hint.textContent="其他控制端占用";
  else if(s.phase==="following")hint.textContent=s.note || "本机跟随中 · 手机断线仍会行驶";
  else if(status)hint.textContent=!s.mine?"其他设备正在使用跟随功能，你仍可停车":
    s.phase==="preview"?(enrollment?.shots.back?"确认周围安全后开始跟随":"拍摄期间底盘保持锁定"):
    status;
  else if(auto && free && !s.warm) hint.textContent="正在预热，长时间未就绪请检查相机连接";
  else if(auto && free) hint.textContent=s.note || (s.ready?"打开预览后按提示拍摄":"底盘未就绪，可先预览画面");
  if(!auto && status)hint.textContent="自动跟随已打开，可切换查看画面";
  $("tracking").textContent=(enrollment?"拍照预览":states[data.state]||status||(s.warm?"相机与模型已就绪":"相机与模型预热中"))+(data.track_id?" #"+data.track_id:"");
  $("range").textContent="距离 "+(data.distance_m==null?"—":data.distance_m.toFixed(2)+" m");
  $("bearing").textContent="偏角 "+(data.bearing_deg==null?"—":data.bearing_deg+"°");
  $("fps").textContent=(data.vision_fps??"—")+" FPS";
  $("reason").classList.toggle("warn",!!data.obstacle_too_close);
  const waiting=s.phase==="following" && waitReasons[data.detail];
  $("reason").textContent=data.obstacle_too_close?"前方障碍":waiting ||
    (s.phase==="following" ? s.v.toFixed(2)+" m/s" : status||"未运行");
  stream(s.video);
  for(const c of views)if(c.updated && performance.now()-c.updated>1000){clearView(c);c.updated=0;}
}
function center() {
  pointer=null; x=y=0;
  reversing=false;
  reverse.classList.remove("held");
  stick.style.transform="";
}
function release() {
  if(active()) send("release");
  center();
}
function lock(force=false) {
  if(!force && state?.phase==="following"){center();return;}
  if(force || state?.mine || blocked) {
    const was=blocked;
    blocked=true;
    if(!was) send("stop");
  }
  center();
}
function heartbeat(){
  if(!state?.mine || blocked) return;
  const passive=["starting","preview"].includes(state.phase);
  if(document.hidden || performance.now()-last>(passive?550:210)) {lock(); return;}
  send("hold",{x,y,limit:reversing?25:limit});
}
function draw(s){
  const acquired=s.mine && !state?.mine;
  state=s;
  if(s.phase==="following" && !auto)selectMode(true);
  $("max").textContent=(s.fullSpeed*limit/100).toFixed(2)+" m/s";
  last=performance.now();
  // Echo each automatic-mode heartbeat immediately. Don't wait another 55 ms.
  if(acquired || labels[s.phase]) heartbeat();
  if(s.phase==="locked") blocked=false;
  if(!active()) center();
  $("link").textContent=s.sim?"模拟测试":"网页在线"; $("link").className="badge ok";
  $("usb").textContent=s.ready?"ROS 已连接":"等待 ROS 驱动";
  $("usb").className=s.ready?"ok":"";
  $("can").textContent=s.online?"CAN 有应答":s.phase==="arming"?"CAN 握手中":"CAN 待确认";
  $("can").className=s.online?"ok":"";
  $("linear").textContent=s.v.toFixed(3);
  $("angular").textContent=s.w.toFixed(3);
  $("mode").textContent=({locked:"已锁定",arming:"确认中",active:s.mine?"已使能":"其他设备控制中",stopping:"正在停车"})[s.phase];
  pad.classList.toggle("live",active());
  reverse.disabled=!active();
  arm.textContent=active()?"控制中":s.phase==="arming"?"等待应答":"启用控制";
  stopBtn.disabled=false;
  for(const button of $("limits").children) button.disabled=s.phase!=="locked";
  document.querySelectorAll(".axles b").forEach((b,i)=>b.textContent=s.speed?s.speed[i].toFixed(1):"—");
  $("feedback").textContent=s.speed?"编码器实测":"等待编码器数据";
  if(s.sim) $("sim").textContent="模拟底盘";
  hint.textContent=active()?"按住中心拖动，松手回零 · 空闲 15 秒锁定":
    s.phase==="arming"?"等待 STM32 确认，请勿推杆":
    s.phase==="stopping"?"正在解除使能…":
    s.phase==="active"?"其他设备正在控制，你仍可停车":
    !s.ready?"驱动未就绪，请检查 USB-CAN 连接":
    s.note || "请先确认周围安全，再启用控制";
  renderFollow(s);
}
function reset(){
  const autonomous=state?.phase==="following";
  closeVideo();
  renderPhotos(null);
  $("follow").disabled=true;
  $("preview").disabled=$("settings").disabled=true;
  $("tracking").textContent="等待连接";
  $("manual").disabled=$("auto").disabled=false;
  state=null; blocked=false; center();
  $("link").className="badge"; $("link").textContent="未连接";
  $("mode").textContent="状态未知"; $("usb").textContent="ROS 未连接"; $("can").textContent="CAN 待确认";
  $("usb").className=$("can").className="";
  $("linear").textContent=$("angular").textContent="—";
  document.querySelectorAll(".axles b").forEach(b=>b.textContent="—");
  $("feedback").textContent="等待编码器数据";
  reverse.disabled=arm.disabled=stopBtn.disabled=true; pad.classList.remove("live");
  arm.textContent="已断开"; hint.textContent=autonomous?"正在重连 · 小车可能仍在跟随，网页暂时无法停车":"连接中断，正在重连…";
}
let backoff=600;
function connect(){
  const ws=socket=new WebSocket("ws://"+location.host+"/ws");
  ws.onmessage=e=>{if(socket===ws)draw(JSON.parse(e.data));};
  // 指数退避重连，避免服务端不可用时高频重试
  const deadline=setTimeout(()=>{if(ws.readyState===0)ws.close();},4000);
  ws.onclose=()=>{clearTimeout(deadline);if(socket===ws){if(state)reset();setTimeout(connect,backoff);backoff=Math.min(backoff*1.6,4000);}};
  ws.onopen=()=>{clearTimeout(deadline);last=performance.now();backoff=600;};
}
arm.onclick=()=>{if(!arm.disabled && !document.hidden){center();send("arm");arm.disabled=true;}};
stopBtn.onpointerdown=e=>{if(!stopBtn.disabled){e.preventDefault();lock(true);}};
stopBtn.onclick=e=>{if(!e.detail)lock(true);};
for(const b of $("limits").children) b.onclick=()=>{
  limit=Number(b.dataset.n);
  $("max").textContent=((state?.fullSpeed??1.5)*limit/100).toFixed(2)+" m/s";
  for(const a of $("limits").children)a.classList.toggle("chosen",a===b);
};
function offset(e){
  const r=pad.getBoundingClientRect();
  return [(e.clientX-r.left-r.width/2)/r.width,(e.clientY-r.top-r.height/2)/r.height];
}
pad.onpointerdown=e=>{
  if(!active() || pointer!==null || e.button!==0 || Math.hypot(...offset(e))>.18)return;
  e.preventDefault();pad.setPointerCapture(e.pointerId);pointer=e.pointerId;
};
pad.onpointermove=e=>{
  if(pointer!==e.pointerId || reversing || !active())return;
  if(e.cancelable)e.preventDefault();
  if(e.pointerType==="mouse" && !e.buttons){release();return;}
  const [a,b]=offset(e), norm=Math.hypot(a,b), radius=.319;
  const k=Math.min(1,Math.max(0,(norm-.035)/(radius-.035)))/(norm||1);
  x=+(a*k).toFixed(3);y=+(-b*k).toFixed(3);
  stick.style.transform="translate("+x*100+"%,"+-y*100+"%)";
};
reverse.onpointerdown=e=>{
  if(!active() || pointer!==null || e.button!==0)return;
  e.preventDefault();
  reverse.setPointerCapture(e.pointerId);
  pointer=e.pointerId;reversing=true;x=0;y=-1;
  reverse.classList.add("held");
};
reverse.onpointermove=e=>{
  if(!reversing || pointer!==e.pointerId)return;
  const r=reverse.getBoundingClientRect();
  if(e.clientX<r.left || e.clientX>r.right || e.clientY<r.top || e.clientY>r.bottom ||
     (e.pointerType==="mouse" && !e.buttons))release();
};
for(const el of [pad,reverse]){
  el.onlostpointercapture=el.onpointerup=el.onpointercancel=e=>{if(pointer===e.pointerId)release();};
  el.oncontextmenu=e=>e.preventDefault();
}
function guardTop(){
  if(!auto && window.scrollY<1)window.scrollTo(0,3);
}
for(const event of ["pageshow","resize","scroll"])window.addEventListener(event,guardTop,{passive:true});
guardTop();
// Capture before bubbling, including a finger dragged outside the control.
for(const event of ["touchstart","touchmove"]){
  window.addEventListener(event,e=>{
    if(auto || !(pad.contains(e.target) || reverse.contains(e.target)))return;
    guardTop();
    if(e.cancelable)e.preventDefault();
  },{capture:true,passive:false});
}
window.addEventListener("touchcancel",()=>{if(pointer!==null)release();},{capture:true});
window.addEventListener("blur",()=>lock());
window.addEventListener("pagehide",()=>lock());
window.addEventListener("resize",release);
document.addEventListener("visibilitychange",()=>{if(document.hidden)lock();});
window.addEventListener("keydown",e=>{if(e.code==="Space"&&state){e.preventDefault();if(!e.repeat)lock(true);}});
setInterval(()=>{
  if(!labels[state?.phase])heartbeat();
  if(socket?.readyState===1 && performance.now()-last>600){
    lock();const old=socket;socket=null;old.close();reset();setTimeout(connect,600);
  }
},55);
connect();
