let session=null,seq=0,tick=null,heartbeatBusy=false,phase='IDLE',localError='';
const pad=document.querySelector('#drivePad'),keys=new Set(),$=s=>document.querySelector(s);
const phases={IDLE:'未连接',CONNECTING:'正在连接并准备建图',MAPPING:'建图中',SAVING:'停车并保存地图',SAVED:'新地图已保存',PLANNING:'正在生成实测与PDF标准路线',CANDIDATES:'候选已生成，请选择后上传',UPLOADING:'正在上传所选路线',READY:'路线准备完成（未发车）',ERROR:'任务失败'};
const credential=()=>({host:$('#host').value.trim(),password:$('#password').value,auto_plan:$('#autoPlan').checked});
async function request(url,data){let r=await fetch(url,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)}),d=await r.json();if(data&&Object.prototype.hasOwnProperty.call(data,'password'))$('#password').value='';if(!r.ok)throw Error(d.error);return d}
function release(){keys.clear();document.querySelectorAll('[data-key]').forEach(b=>b.classList.remove('held'));}
function focused(){return document.hasFocus()&&!document.hidden&&(document.activeElement===pad||pad.contains(document.activeElement))}
function show(d){const previousPhase=phase;phase=d.phase||phase;
 if(Object.prototype.hasOwnProperty.call(d,'map_preview')){const m=d.map_preview;$('#mapPreviewPanel').hidden=!m;if(m&&$('#mapPreview').getAttribute('src')!==m.url){$('#mapPreview').src=m.url;$('#mapPreviewName').textContent=m.name;if(previousPhase==='SAVING')$('#mapPreviewPanel').scrollIntoView({block:'start',behavior:'smooth'});}}
 if(d.routes&&previousPhase==='PLANNING')$('#routePanel').scrollIntoView({block:'start',behavior:'smooth'});
if(Object.prototype.hasOwnProperty.call(d,"routes"))renderRoutes(d.routes);if(d.telemetry?.tick!==undefined)tick=d.telemetry.tick;let busy=['CONNECTING','MAPPING','SAVING','PLANNING','UPLOADING'].includes(phase);$('#connect').disabled=busy;$('#plan').disabled=busy;updateRouteSelection(busy);$('#finishMapping').disabled=!session||!['CONNECTING','MAPPING'].includes(phase);$('#save').disabled=busy||!data;$('#loadHistory').disabled=busy||!templateEntries.length;$('#loadLastPlan').disabled=busy||!templateEntries.some(e=>e.kind==='package');
 let ready=d.telemetry_fresh&&d.telemetry?.ready;$('#remoteState').textContent=(phases[phase]||phase)+(phase==='MAPPING'?(ready?' · 传感器就绪':' · 等待传感器，遥控回中'):'')+(d.telemetry?.pwm!==undefined?' · PWM '+d.telemetry.pwm+' / 舵角 '+d.telemetry.angle:'')+((d.error||localError)?' · '+(d.error||localError):'');if(d.logs)$('#remoteLog').textContent=d.logs.join('\n');if($('#uploadStatus'))$('#uploadStatus').textContent=d.error||localError||(uploadPending?'正在提交上传请求…':phase==='UPLOADING'?'正在上传所选路线，请稍候…':phase==='READY'?'上传成功，未发车。':'');if(['READY','ERROR','SAVED','CANDIDATES'].includes(phase))release();}
$('#connect').onclick=async()=>{try{if(hasUnsavedTemplate&&$('#autoPlan').checked)throw Error('规划参数尚未保存，请先保存再开始自动规划建图');localError='';release();let d=await request('/api/remote/start',credential());session=d.session;seq=0;tick=null;show(d);pad.focus()}catch(e){localError=e.message;show({phase})}};
$('#finishMapping').onclick=async()=>{release();try{show(await request('/api/remote/stop',{session}))}catch(e){localError=e.message;show({phase})}};
$('#plan').onclick=async()=>{release();localError='';try{if(hasUnsavedTemplate)throw Error('规划参数尚未保存，请先保存再规划');show(await request('/api/remote/plan',credential()))}catch(e){localError=e.message;show({phase})}};
pad.addEventListener('keydown',e=>{let key=e.key.toLowerCase();if(key==='escape'){e.preventDefault();$('#finishMapping').click();return}if(key===' '){key='x';release()}if('wsadqex'.includes(key)&&key.length===1){e.preventDefault();keys.add(key)}});
document.addEventListener('keyup',e=>{keys.delete(e.key===' '?'x':e.key.toLowerCase())});
pad.addEventListener('focusout',e=>{if(!pad.contains(e.relatedTarget))release()});window.addEventListener('blur',release);document.addEventListener('visibilitychange',release);
document.querySelectorAll('[data-key]').forEach(button=>{button.addEventListener('pointerdown',e=>{e.preventDefault();pad.focus();button.setPointerCapture(e.pointerId);if(button.dataset.key==='x')release();keys.add(button.dataset.key);button.classList.add('held')});for(let ev of ['pointerup','pointercancel','lostpointercapture'])button.addEventListener(ev,()=>{keys.delete(button.dataset.key);button.classList.remove('held')})});
setInterval(async()=>{if(!session||heartbeatBusy||!['CONNECTING','MAPPING'].includes(phase))return;heartbeatBusy=true;try{show(await request('/api/remote/keys',{session,seq:++seq,echo:tick,keys:[...keys].join(''),focused:focused()}))}catch(e){release();$('#remoteState').textContent='遥控连接异常，已松键：'+e.message}finally{heartbeatBusy=false}},50);
let pollBusy=false;setInterval(async()=>{if(pollBusy)return;pollBusy=true;try{show(await (await fetch('/api/remote/status',{cache:'no-store'})).json());if(phase==='READY'){let d=await (await fetch('/api/latest')).json();if(d.url){$('#latest').href=d.url;$('#latest').hidden=false;$('#empty').hidden=true}}}catch(e){release();if($('#uploadStatus'))$('#uploadStatus').textContent='状态更新失败：'+e.message}finally{pollBusy=false}},500);
window.addEventListener('pagehide',()=>{release();if(session)navigator.sendBeacon('/api/remote/stop',new Blob([JSON.stringify({session})],{type:'application/json'}))});

window.vehicleSwitchBlocked=()=>hasUnsavedTemplate?'请先保存当前车的规划模板，再切换车辆。':'';

let uploadPending=false;
const routeLabel=c=>(c.mode==='pdf'?'PDF标准':'实测')+' · '+(c.side==='above'?'中桶上绕':'中桶下绕');
let routeGeneration=null,routeIndex=null,selectedCandidate=null,routeRenderKey=null;
function updateRouteSelection(busy=['CONNECTING','MAPPING','SAVING','PLANNING','UPLOADING'].includes(phase)){
 const selected=routeIndex?.candidates.find(c=>c.available&&c.id===selectedCandidate);
 $('#uploadRoute').disabled=busy||uploadPending||!selected;
 document.querySelectorAll('input[name=route]').forEach(el=>el.disabled=busy);
 $('#selectedRoute').textContent=selected?('已选择：'+routeLabel(selected)+(routeIndex.uploaded_id===selected.id?' · 已上传':' · 待上传')):'尚未选择路线';
}
function renderRoutes(index){
 const key=JSON.stringify(index);if(key===routeRenderKey)return;
 routeIndex=index;$('#routeChoices').replaceChildren();
 if(!index){routeGeneration=null;selectedCandidate=null;$('#routeSource').textContent='请生成本次地图的候选路线。';updateRouteSelection();routeRenderKey=key;return;}
 if(routeGeneration!==index.generation){routeGeneration=index.generation;selectedCandidate=index.uploaded_id||index.recommended_id||index.candidates.find(c=>c.available&&c.side===index.recommended)?.id;}
 $('#routeSource').textContent='实测地图：'+index.source_map+'；PDF标准使用理想场地及起终点，不随实测桶位调整。';
 for(const c of index.candidates){
  const card=document.createElement('label');card.className='routeChoice'+(c.available?'':' unavailable');
  const title=document.createElement('strong');title.textContent=routeLabel(c)+((index.recommended_id?index.recommended_id===c.id:index.recommended===c.side)?' · 推荐':'');
  if(c.available){const input=document.createElement('input');input.type='radio';input.name='route';input.value=c.id;input.checked=c.id===selectedCandidate;input.setAttribute('aria-label','选择'+routeLabel(c));input.onchange=()=>{selectedCandidate=c.id;updateRouteSelection()};card.append(input);}
  card.append(title);const desc=document.createElement('p');desc.textContent=c.available?('全长 '+c.length_m.toFixed(2)+' m · 中桶车身净距 '+(c.middle_gap_m*100).toFixed(1)+' cm'):('不可用：'+c.reason);
  if(c.available && Number.isFinite(c.pre_light_straight_m))desc.textContent+=' · 制动前直线 '+c.pre_light_straight_m.toFixed(2)+' m';card.append(desc);
  if(c.available){const img=document.createElement('img');img.src=c.preview_url;img.alt=title.textContent+'路径预览';card.append(img);const link=document.createElement('a');link.href=c.detail_url;link.target='_blank';link.rel='noopener';link.textContent='放大查看路线';card.append(link);}
  $('#routeChoices').append(card);
 }
 updateRouteSelection();routeRenderKey=key;
}
$('#uploadRoute').onclick=async()=>{if(uploadPending)return;release();localError='';uploadPending=true;show({phase});try{if(hasUnsavedTemplate)throw Error('请先保存参数并重新生成候选路线');show(await request('/api/remote/upload',{...credential(),candidate_id:selectedCandidate}))}catch(e){localError=e.message;show({phase})}finally{uploadPending=false;show({phase})}};
