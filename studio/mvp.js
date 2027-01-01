'use strict';
const $=id=>document.getElementById(id);
const version=new URL(document.currentScript.src).searchParams.get('v')||'dev';
const canvas=$('map'),ctx=canvas.getContext('2d');
const sample=[{x:0,y:0},{x:7,y:0},{x:14,y:1},{x:20,y:4},{x:25,y:8}];
const states=['INIT','READY','RUNNING','PAUSED','DEGRADED','STOPPED','FAULT','ESTOP'];
const missions=['PENDING','ACTIVE','PAUSED','SUCCEEDED','FAILED','CANCELED'];
const actionLabels={REPORT_ONLY:'报告 / 正常',DEGRADE:'降级',STOP:'停车',EMERGENCY_STOP:'急停'};
let route=[],obstacles=[],frames=[],events=[],history=[],mode='draw',selected=null,drag=null;
let center={x:12,y:4},scale=12,worker=null,idx=0,playing=false,playStart=0,playIndex=0,raf=0;
let result=null,runInputs=null;
const copy=v=>JSON.parse(JSON.stringify(v));
const dist=(a,b)=>Math.hypot(a.x-b.x,a.y-b.y);
const length=()=>route.reduce((s,p,i)=>i?s+dist(p,route[i-1]):s,0);
function say(s){$('status').textContent=s;}
function verdict(s,tone=''){$('verdict').textContent=s;$('verdict').dataset.tone=tone;}
function dims(){return {w:canvas.clientWidth,h:canvas.clientHeight};}
function screen(p){const {w,h}=dims();return [w/2+(p.x-center.x)*scale,h/2-(p.y-center.y)*scale];}
function world(x,y){const {w,h}=dims();return{x:center.x+(x-w/2)/scale,y:center.y-(y-h/2)/scale};}
function pos(e){const b=canvas.getBoundingClientRect();return{x:e.clientX-b.left,y:e.clientY-b.top};}
function fit(){const all=[...route,...obstacles.map(o=>o.pose)];const {w,h}=dims();if(!all.length){center={x:0,y:0};scale=Math.max(3,Math.min(w,h)/38);}
else{const xs=all.map(p=>p.x),ys=all.map(p=>p.y);const x0=Math.min(...xs),x1=Math.max(...xs),y0=Math.min(...ys),y1=Math.max(...ys);center={x:(x0+x1)/2,y:(y0+y1)/2};scale=Math.max(.02,Math.min(70,(w-90)/Math.max(15,x1-x0),(h-110)/Math.max(15,y1-y0)));}draw();}
function line(a,color,width,dash=[]){if(a.length<2)return;ctx.beginPath();a.forEach((p,i)=>{const xy=screen(p);i?ctx.lineTo(...xy):ctx.moveTo(...xy)});ctx.strokeStyle=color;ctx.lineWidth=width;ctx.setLineDash(dash);ctx.stroke();ctx.setLineDash([]);}
function draw(){const {w,h}=dims();if(w<1||h<1)return;const d=Math.min(devicePixelRatio||1,2);canvas.width=w*d;canvas.height=h*d;ctx.setTransform(d,0,0,d,0,0);ctx.fillStyle='#0c1522';ctx.fillRect(0,0,w,h);
const step=10**Math.ceil(Math.log10(42/scale));const a=world(0,h),b=world(w,0);
ctx.strokeStyle='#203047';ctx.lineWidth=1;ctx.beginPath();
for(let x=Math.ceil(a.x/step)*step;x<b.x;x+=step){const q=screen({x,y:0})[0];ctx.moveTo(q,0);ctx.lineTo(q,h)}
for(let y=Math.ceil(a.y/step)*step;y<b.y;y+=step){const q=screen({x:0,y})[1];ctx.moveTo(0,q);ctx.lineTo(w,q)}ctx.stroke();
$('scale').style.width=step*scale+'px';$('scale').textContent=step+' m';
obstacles.forEach((o,i)=>{const [x,y]=screen(o.pose);ctx.beginPath();ctx.arc(x,y,Math.max(3,o.radius*scale),0,Math.PI*2);ctx.fillStyle='#b9515880';ctx.fill();ctx.strokeStyle=selected?.kind==='obstacle'&&selected.i===i?'#fff':'#ff858d';ctx.lineWidth=2;ctx.stroke();ctx.fillStyle='#ffd6d7';ctx.font='11px system-ui';ctx.fillText('O'+(i+1),x+o.radius*scale+3,y);});
line(route,'#69a8ff',2.4);
route.forEach((p,i)=>{const [x,y]=screen(p),endpoint=i===0||i===route.length-1;ctx.beginPath();ctx.arc(x,y,endpoint?6:3.4,0,Math.PI*2);ctx.fillStyle=i===0?'#69dcb2':i===route.length-1?'#fa9399':'#bdd7ff';ctx.fill();if(selected?.kind==='route'&&selected.i===i){ctx.strokeStyle='#fff';ctx.lineWidth=2;ctx.stroke()}if(endpoint){ctx.fillStyle='#e8eff9';ctx.font='bold 12px system-ui';ctx.fillText(i===0?'起点 S':'终点 G',x+9,y-9);}});
if(frames.length){const f=frames[idx]||frames[0];line(frames.slice(0,idx+1).map(x=>x.pose),'#69dcb2',2.5);line(f.trajectory||[],'#f4c56e',2,[6,4]);const [x,y]=screen(f.pose);ctx.save();ctx.translate(x,y);ctx.rotate(-f.pose.yaw);const l=4*scale,b=1.8*scale;ctx.fillStyle='#285999';ctx.strokeStyle='#b6dcff';ctx.lineWidth=2;ctx.fillRect(-l/2,-b/2,l,b);ctx.strokeRect(-l/2,-b/2,l,b);ctx.fillStyle='#eff9ff';ctx.beginPath();ctx.moveTo(l/2,0);ctx.lineTo(l/2-Math.min(10,l/3),-Math.min(6,b/2));ctx.lineTo(l/2-Math.min(10,l/3),Math.min(6,b/2));ctx.fill();ctx.restore();}
}
function snapshot(){history.push(copy({route,obstacles}));if(history.length>50)history.shift();}
function setMode(m){mode=m;for(const [key,id] of Object.entries({draw:'drawMode',obstacle:'obstacleMode',move:'moveMode',pan:'panMode'}))$(id).setAttribute('aria-pressed',String(m===key));canvas.style.cursor=m==='pan'?'grab':m==='move'?'move':'crosshair';}
function pause(){playing=false;cancelAnimationFrame(raf);$('play').textContent='播放';}
function resetOutput(){pause();frames=[];idx=0;events=[];result=null;runInputs=null;$('seek').max=0;$('seek').value=0;$('seek').disabled=true;$('play').disabled=true;$('export').disabled=true;verdict('待下发');$('resultNote').textContent='车速、转角、跟踪误差均来自 C++ 仿真。';renderFrame();}
function refresh(){ $('routeInfo').textContent=route.length+' 路点 · '+length().toFixed(1)+' m · '+obstacles.length+' 障碍物';$('undo').disabled=!!worker||!history.length;$('remove').disabled=!!worker||!selected;$('run').disabled=!!worker;draw();}
function edit(){if(worker){say('请先取消当前计算');return false;}resetOutput();return true;}
function replace(r,o=[]){if(!edit())return;snapshot();route=copy(r);obstacles=copy(o);selected=null;setMode('draw');refresh();fit();say(r.length?'路线就绪，可下发仿真':'点击地图添加起点和路点');}
$('example').onclick=()=>replace(sample);$('clear').onclick=()=>replace([]);
for(const [id,m] of Object.entries({drawMode:'draw',obstacleMode:'obstacle',moveMode:'move',panMode:'pan'}))$(id).onclick=()=>setMode(m);
$('fit').onclick=fit;$('zoomIn').onclick=()=>{scale=Math.min(100,scale*1.25);draw()};$('zoomOut').onclick=()=>{scale=Math.max(.02,scale/1.25);draw()};
$('undo').onclick=()=>{if(!worker&&history.length&&edit()){const s=history.pop();route=s.route;obstacles=s.obstacles;selected=null;refresh();}};
$('remove').onclick=()=>{if(selected&&edit()){snapshot();(selected.kind==='route'?route:obstacles).splice(selected.i,1);selected=null;refresh();}};
canvas.onpointerdown=e=>{const q=pos(e),p=world(q.x,q.y),m=worker?'pan':mode;
if(m==='pan'){drag={q,center:{...center}};canvas.setPointerCapture(e.pointerId);return;}
if(m==='move'){const i=route.findIndex(x=>dist(x,p)*scale<13);const j=obstacles.findIndex(x=>dist(x.pose,p)<=x.radius+8/scale);selected=i>=0?{kind:'route',i}:j>=0?{kind:'obstacle',i:j}:null;if(selected&&edit()){snapshot();drag={selected:{...selected}};canvas.setPointerCapture(e.pointerId)}refresh();return;}
if(!edit())return;
if(m==='draw'){if(route.length>=500){say('最多 500 个路点');return;}if(route.length&&dist(route.at(-1),p)<.1){say('相邻路点至少相距 0.1 m');return;}snapshot();route.push(p);selected={kind:'route',i:route.length-1};}
else if(m==='obstacle'){const radius=Number($('radius').value);if(!Number.isFinite(radius)||radius<.2||radius>10){say('障碍物半径必须为 0.2–10 m');return;}if(obstacles.length>=100){say('最多 100 个障碍物');return;}snapshot();obstacles.push({pose:p,radius});selected={kind:'obstacle',i:obstacles.length-1};}refresh();say('草稿已更新，重新下发可验证');};
canvas.onpointermove=e=>{const q=pos(e),p=world(q.x,q.y);$('cursor').textContent='X '+p.x.toFixed(1)+' / Y '+p.y.toFixed(1)+' m';if(!drag)return;if(drag.selected){const {kind,i}=drag.selected;if(kind==='route')route[i]=p;else obstacles[i].pose=p;refresh();}else{center={x:drag.center.x-(q.x-drag.q.x)/scale,y:drag.center.y+(q.y-drag.q.y)/scale};draw();}};
canvas.onpointerup=canvas.onpointercancel=()=>drag=null;
canvas.onwheel=e=>{e.preventDefault();const q=pos(e),p=world(q.x,q.y);scale=Math.max(.02,Math.min(100,scale*Math.exp(-e.deltaY*.001)));const n=world(q.x,q.y);center.x+=p.x-n.x;center.y+=p.y-n.y;draw()};
new ResizeObserver(draw).observe(canvas);
$('csv').onchange=async e=>{const f=e.target.files[0];e.target.value='';if(!f||worker)return;try{if(f.size>1e6)throw Error('CSV 文件过大');const rows=(await f.text()).replace(/^\uFEFF/,'').trim().split(/\r?\n/).filter(x=>x.trim());let head=rows[0].split(',').map(s=>s.trim().toLowerCase());let xi=0,yi=1;if(head.includes('x')&&head.includes('y')){xi=head.indexOf('x');yi=head.indexOf('y');rows.shift()}const pts=rows.map((row,i)=>{const v=row.split(',').map(x=>x.trim());if(!v[xi]||!v[yi]||!Number.isFinite(+v[xi])||!Number.isFinite(+v[yi]))throw Error('第 '+(i+1)+' 行缺少有效 x,y');return{x:+v[xi],y:+v[yi]}});if(pts.length<2||pts.length>500)throw Error('需要 2–500 路点');replace(pts);}catch(err){say(err.message);}};
function validate(){if(route.length<2)return '至少需要起点和终点';if(route.length>500)return '最多 500 路点';if(route.some((p,i)=>!Number.isFinite(p.x)||!Number.isFinite(p.y)||Math.abs(p.x)>1e6||Math.abs(p.y)>1e6||(i&&dist(p,route[i-1])<.1)))return '路点无效或相邻路点过近';if(dist(route[0],route.at(-1))<1.5)return '起点和终点至少相距 1.5 m（当前仅支持开放路线）';if(length()>150)return 'MVP 路线最长 150 m';return '';}
function metric(label,value){const d=document.createElement('div');d.className='metric';const s=document.createElement('span'),b=document.createElement('b');s.textContent=label;b.textContent=value;d.append(s,b);return d;}
const fixed=(v,n=2)=>Number.isFinite(v)?v.toFixed(n):'—';
function renderFrame(){const f=frames[idx];$('elapsed').textContent=(f?.t||0).toFixed(1)+' s';$('seek').value=idx;
$('telemetry').replaceChildren(metric('车速 m/s',fixed(f?.speed)),metric('转角 °',fixed(f?f.steering*180/Math.PI:null,1)),metric('跟踪偏差 m',fixed(f?.tracking_error_m)),metric('距终点 m',fixed(f?.goal_distance_m)),metric('Runtime',states[f?.state]||'—'),metric('任务状态',missions[f?.mission_state]||'—'));
$('safety').textContent=actionLabels[f?.safety_action]||'—';
const box=$('faults');box.replaceChildren();if(!f?.faults?.length){const p=document.createElement('p');p.className='subtle';p.textContent=f?'当前无活动故障':'暂无故障数据';box.append(p)}else for(const fault of f.faults){const row=document.createElement('div');row.className='fault';const small=document.createElement('small');small.textContent=fault.severity+' · '+fault.code;row.append(small,document.createTextNode(fault.message));box.append(row)}
const visible=events.filter(e=>e.t<=(f?.t||0)).slice(-8);$('events').replaceChildren(...visible.map(e=>{const d=document.createElement('div');d.textContent=e.t.toFixed(2)+' s · '+e.text;return d}));draw();}
function analyze(){const last=frames.at(-1);let traveled=0,maxError=0,minClear=null;for(let i=0;i<frames.length;i++){const f=frames[i];maxError=Math.max(maxError,f.tracking_error_m||0);if(f.clearance_m!=null)minClear=minClear===null?f.clearance_m:Math.min(minClear,f.clearance_m);if(i)traveled+=dist(f.pose,frames[i-1].pose);}
const stationary=last.speed<.05,arrived=last.mission_state===3&&stationary,blocked=['STOP','EMERGENCY_STOP'].includes(last.safety_action)&&stationary;
if(minClear!==null&&minClear<0)result={outcome:'clearance_violation',text:'未通过：进入模拟安全边界',tone:'bad'};
else if(blocked) result={outcome:'safety_stop',text:'安全停车 · 任务未完成',tone:'warn'};
else if(arrived)result={outcome:'goal_reached',text:maxError>1.5?'已到达 · 偏差较大':'到达终点 · 仿真完成',tone:maxError>1.5?'warn':'good'};
else result={outcome:'incomplete',text:'未完成 · 达到仿真时限',tone:'warn'};
Object.assign(result,{duration_s:last.t,max_tracking_error_m:maxError,traveled_m:traveled,min_clearance_m:minClear,mission_state:missions[last.mission_state],safety_action:last.safety_action});
verdict(result.text,result.tone);$('resultNote').textContent='最大偏差 '+maxError.toFixed(2)+' m · 行驶 '+traveled.toFixed(1)+' m · '+last.t.toFixed(1)+' s'+(minClear==null?'':' · 最小模拟余量 '+minClear.toFixed(2)+' m');$('export').disabled=false;
}
function play(){if(!frames.length)return;if(idx>=frames.length-1)idx=0;playing=true;playStart=performance.now();playIndex=idx;$('play').textContent='暂停';const loop=now=>{if(!playing)return;const elapsed=(now-playStart)/1000*Number($('speed').value);const target=Math.min(frames.length-1,playIndex+Math.floor(elapsed/.05));if(target!==idx){idx=target;renderFrame()}if(idx>=frames.length-1){pause();return;}raf=requestAnimationFrame(loop)};raf=requestAnimationFrame(loop);}
$('play').onclick=()=>playing?pause():play();$('seek').oninput=()=>{pause();idx=Number($('seek').value);renderFrame()};$('speed').onchange=()=>{if(playing){pause();play()}};
function finishWorker(){worker?.terminate();worker=null;$('cancel').disabled=true;refresh();}
$('cancel').onclick=()=>{finishWorker();resetOutput();say('已取消计算，未得出验证结果');};
$('run').onclick=()=>{if(worker)return;const problem=validate();if(problem){say(problem);verdict('路线待修正','warn');return;}resetOutput();runInputs=copy({route,obstacles,fault:$('fault').value});const steps=Math.min(2400,Math.max(400,Math.ceil((length()/1.5+25)*20)));
const text=['ROS2DriveScenarioV1',route.length,...route.map(p=>p.x+' '+p.y),obstacles.length,...obstacles.map(o=>o.pose.x+' '+o.pose.y+' '+o.radius)].join('\n');
try{worker=new Worker('sim-worker.js?v='+encodeURIComponent(version));const active=worker;$('run').disabled=true;$('cancel').disabled=false;say('路线已下发至本地 C++ Runtime，正在计算…');verdict('仿真中');
worker.onmessage=e=>{if(worker!==active)return;const d=e.data;if(d.frame){const f=d.frame,old=frames.at(-1);if(!Array.isArray(f.faults)||!Number.isFinite(f.tracking_error_m)){finishWorker();resetOutput();say('仿真数据版本不匹配，请刷新');return;}const key=JSON.stringify([f.state,f.safety_action,f.planning_reason,f.faults.map(x=>x.code)]);const oldKey=old&&JSON.stringify([old.state,old.safety_action,old.planning_reason,old.faults.map(x=>x.code)]);if(key!==oldKey)events.push({t:f.t,text:states[f.state]+' / '+f.safety_action+(f.faults.length?' / '+f.faults.map(x=>x.code).join(', '):'')});frames.push(f);if(frames.length%100===0)say('C++ 已计算 '+f.t.toFixed(1)+' s');}
else if(d.error){finishWorker();resetOutput();say('C++ 拒绝或计算失败：'+d.error);verdict('仿真失败','bad');}
else if(d.done){finishWorker();if(!frames.length){say('未收到仿真结果');return;}analyze();$('seek').max=frames.length-1;$('seek').disabled=false;$('play').disabled=false;idx=0;renderFrame();say('计算完成，可回放或查看最终状态');play();}};
worker.onerror=e=>{if(worker===active){finishWorker();resetOutput();say('仿真启动失败：'+e.message);verdict('仿真失败','bad');}};worker.postMessage({scene:'port_transport',mvp:true,text,steps,fault:runInputs.fault});}catch(err){finishWorker();say(err.message);}};
$('export').onclick=()=>{if(!result)return;const blob=new Blob([JSON.stringify({format:'ROS2DriveMVPReportV1',inputs:runInputs,result,events,frames},null,2)],{type:'application/json'}),url=URL.createObjectURL(blob),a=document.createElement('a');a.href=url;a.download='ros2drive-simulation.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);};
setMode('draw');resetOutput();replace(sample);history=[];refresh();
