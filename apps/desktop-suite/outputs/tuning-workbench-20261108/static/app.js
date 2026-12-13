const $=s=>document.querySelector(s), esc=s=>String(s??'').replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
let token='',schema=[],state={},draft={},base={},savedId='',selectedRun=null,compareRun=null,lastNotice=null,runCache=new Map(),busy=false,toastTimer;
let followLatest=true,renderedRunKey=null,runSignatures=new Map();
let speedLinked=false,lockedSpeedRatio=null,speedRatioInvalid=false;
let vehicleSnapshot=null,draftLoaded=false,savingVersion=false,refreshing=false;
const fmt=(v,n=3)=>v==null||!Number.isFinite(Number(v))?'—':Number(v).toFixed(n), date=t=>new Date(t*1000).toLocaleString('zh-CN',{hour12:false,timeZone:'Asia/Hong_Kong'});
function toast(s){$('#toast').textContent=s;$('#toast').style.display='block';clearTimeout(toastTimer);toastTimer=setTimeout(()=>$('#toast').style.display='none',6500)}
async function api(path,data){
 const send=()=>fetch(path,{method:data?'POST':'GET',headers:data?{'Content-Type':'application/json','X-Workbench-Token':token}:{},body:data?JSON.stringify(data):undefined});
 let r=await send();
 if(data&&r.status===403){
  const fresh=await fetch('/api/bootstrap',{cache:'no-store'});
  if(fresh.ok){const b=await fresh.json();if(typeof b.token==='string'&&b.token&&b.token!==token){token=b.token;r=await send()}}
 }
 const j=await r.json();if(!r.ok)throw Error(j.error||r.statusText);return j
}
function tab(name){if(!['tune','runs','versions'].includes(name))name='tune';for(const el of document.querySelectorAll('[id^="tab-"]'))el.classList.toggle('hidden',el.id!=='tab-'+name);for(const el of document.querySelectorAll('.nav'))el.classList.toggle('active',el.dataset.tab===name);$('#page-title').textContent={tune:'参数工作台',runs:'轮次与对比',versions:'参数版本'}[name];window.history?.replaceState(null,'','#'+name);window.scrollTo?.(0,0);if(name==='runs')loadRuns()}
document.querySelectorAll('.nav').forEach(b=>b.onclick=()=>tab(b.dataset.tab));
function speedPanel(){return `<div class="speed-link"><div class="section-head"><div><h3>直线 / 弯道速度关联</h3><p id="speed-relation" class="relation">读取当前比例…</p></div><label class="check"><input id="speed-linked" type="checkbox">锁定比例联动</label></div><div class="ratio-edit"><label>弯道速度占直线速度<input id="speed-ratio" type="number" min="0" step="any" disabled></label><span>%</span><p class="hint" id="speed-link-status">关闭时可分别调速；开启后修改任一速度，另一项按比例同步。</p></div><div id="speed-examples"></div><p class="hint">比例仅关联两个目标速度，不代表实测速度比例；保存和下发的是计算后的两项速度。速度和比例仅要求为有效正数，不设人为上限；旧范围仅供参考，不阻止保存或下发，也不会截断数值。</p></div>`}
// The main chassis stores servo endpoints as integer pulses around neutral.
const servoCenter = 1500, servoPulsePerRad = 1300;
function amplitudeRad(pulse, direction) {
 return Number(((pulse - servoCenter) * direction / servoPulsePerRad).toFixed(8));
}
function tuningField(spec, profile) {
 const direction = {steering_left_pwm: 1, steering_right_pwm: -1}[spec.key];
 if (profile !== 'main' || !direction) return spec;
 const bounds = [spec.min, spec.max].map(pulse => amplitudeRad(pulse, direction));
 const side = direction === 1 ? '左' : '右';
 return {...spec, direction, label: side+'转幅度上限', unit: 'rad',
  inputMin: Math.min(...bounds), inputMax: Math.max(...bounds), step: 'any',
  help: '填正数。数值越大，允许的'+side+'转指令幅度越大。'};
}
function inputValue(spec, stored) {
 if (spec?.direction && Number.isFinite(stored)) return amplitudeRad(stored, spec.direction);
 return stored ?? '';
}
function displayValue(spec, stored) {
 const value = inputValue(spec, stored);
 return spec?.direction && value !== '' ? value+' rad' : value;
}
function readField(spec, input) {
 if (input.type === 'checkbox') return Number(input.checked);
 if (input.tagName === 'SELECT') return input.value;
 if (input.value === '') return null;
 if (!spec.direction) return Number(input.value);
 if (!input.validity.valid) return null;
 return servoCenter + spec.direction * Math.round(input.valueAsNumber * servoPulsePerRad);
}
function fillFields() {
 for (const spec of schema) {
  const input = $(`[data-key="${spec.key}"]`);
  if (spec.checkbox) input.checked = !!draft[spec.key];
  else input.value = inputValue(spec, draft[spec.key]);
 }
}
function renderFields(){const groups=[...new Set(schema.map(x=>x.group))];$('#parameter-groups').innerHTML=groups.map(g=>`<div class="param-group"><h3>${esc(g)}</h3>${g==='速度 PI'?speedPanel():g==='定点转向补偿'?'<p id="turn-zone-summary" class="hint"></p>':''}<div class="param-grid">${schema.filter(s=>s.group===g).map(s=>{const guide=s.direction?null:TuningAid.guide[s.key];return `<div class="param" data-param="${s.key}"><label>${esc(s.label)}${s.checkbox?`<input type="checkbox" data-key="${s.key}" style="width:auto;padding:0">`:s.options?`<select data-key="${s.key}">${Object.entries(s.options).map(([k,v])=>`<option value="${k}">${esc(v)}</option>`).join('')}</select>`:`<input type="number" data-key="${s.key}" min="${s.inputMin??s.min}" ${s.max==null?'':`max="${s.inputMax??s.max}"`} step="${s.exclusive_min?'any':s.step}"><span class="unit">${esc(s.unit)}</span>`}</label><p class="explain">${esc(guide?.what||s.help||'')}</p>${guide?`<details class="parameter-help"><summary>${s.options?'算法选择与观察指标':'调大 / 调小的影响'}</summary><p><b>${s.options?'如何选':'调大'}</b>${esc(guide.up)}</p><p><b>${s.options?'注意':'调小'}</b>${esc(guide.down)}</p><p><b>看什么</b>${esc(guide.watch)}</p></details>`:''}</div>`}).join('')}</div></div>`).join('');
 document.querySelectorAll('[data-key]').forEach(e=>e.oninput=()=>{const key=e.dataset.key,value=readField(schema.find(s=>s.key===key),e);draft=speedLinked&&['straight_speed','turn_speed'].includes(key)?TuningAid.linked(draft,key,value,lockedSpeedRatio):{...draft,[key]:value};if(speedLinked&&['straight_speed','turn_speed'].includes(key)){const other=key==='straight_speed'?'turn_speed':'straight_speed';$(`[data-key="${other}"]`).value=draft[other]??''}changed()});
 $('#speed-linked').onchange=e=>{const r=TuningAid.ratio(draft);if(e.target.checked&&r===null){e.target.checked=false;toast('先填入有效的直线和弯道速度');return}speedLinked=e.target.checked;lockedSpeedRatio=r;speedRatioInvalid=false;$('#speed-ratio').value=r===null?'':Number((r*100).toFixed(4));changed()};
 $('#speed-ratio').oninput=e=>{const value=e.target.value===''?null:Number(e.target.value);speedRatioInvalid=value===null||!Number.isFinite(value)||value<=0;if(!speedRatioInvalid){lockedSpeedRatio=value/100;draft=TuningAid.linked(draft,'straight_speed',draft.straight_speed,lockedSpeedRatio);$('[data-key="turn_speed"]').value=draft.turn_speed??''}changed()};
}
function renderSpeedRelation(){if(!$('#speed-relation'))return;const r=TuningAid.ratio(draft);$('#speed-linked').checked=speedLinked;$('#speed-ratio').disabled=!speedLinked;if(document.activeElement!==$('#speed-ratio')&&!speedRatioInvalid)$('#speed-ratio').value=r===null?'':Number(((speedLinked?lockedSpeedRatio:r)*100).toFixed(4));$('#speed-ratio').classList.toggle('invalid-ratio',speedRatioInvalid&&speedLinked);
 $('#speed-relation').textContent=r===null?'填写速度后显示比例':`直线 : 弯道 = 1 : ${r.toFixed(4)}　｜　弯道为直线的 ${(r*100).toFixed(2)}%`;
 $('#speed-link-status').textContent=speedLinked?`已锁定：弯速 = 直线速度 × ${fmt(lockedSpeedRatio,6)}。修改任一速度会同步另一项；载入版本时按该版本重新计算比例。`:'关闭时分别调整；开启后双向联动，也可直接修改百分比。';
 if(r===null){$('#speed-examples').innerHTML='';return}const s=draft.straight_speed,t=draft.turn_speed,sl=schema.find(x=>x.key==='straight_speed'),tl=schema.find(x=>x.key==='turn_speed');$('#speed-examples').innerHTML=`<table><tr><th>等比例示例（不自动应用）</th><th>直线 m/s</th><th>弯道 m/s</th><th>旧范围参考（不限制保存）</th></tr>${[.9,1,1.1].map(k=>`<tr><td>${k===1?'当前草稿':k<1?'两项降低10%':'两项增加10%'}</td><td>${fmt(s*k,3)}</td><td>${fmt(t*k,3)}</td><td>${s*k<sl.reference_min||s*k>sl.reference_max||t*k<tl.reference_min||t*k>tl.reference_max?'超出旧范围，可保存':'旧范围内'}</td></tr>`).join('')}</table>`;
}
function draftValues(values){return {...Object.fromEntries(schema.filter(s=>s.optional_legacy).map(s=>[s.key,s.default])),...Object.fromEntries(Object.entries(values).filter(([k])=>schema.some(s=>s.key===k)))}}
// Main-car versions saved before the light-heading checkbox always start with it off.
function matchesBeforeLightHeading(version, id, values) {
 return state.vehicle_profile==='main' && version.id===id && values.light_heading_enabled===0
  && !Object.hasOwn(version.values,'light_heading_enabled')
  && Object.keys(values).length===Object.keys(version.values).length+1
  && Object.entries(version.values).every(([key,value])=>values[key]===value);
}
function hasAddedDefaults(values){return Object.keys(values).some(k=>!schema.some(s=>s.key===k))||schema.some(s=>s.optional_legacy&&s.key!=='light_heading_enabled'&&values[s.key]===undefined)}
function loadVersion(id){const v=state.versions.find(v=>v.id===id);if(!v)return;$('#draft-source').textContent='手动载入版本：'+v.id;draftLoaded=true;draft=draftValues(v.values);base={...draft};savedId=hasAddedDefaults(v.values)?'':id;if(hasAddedDefaults(v.values))$('#draft-source').textContent+='；历史版本字段与当前表不同，请读取车端并保存新版';lockedSpeedRatio=TuningAid.ratio(draft);speedRatioInvalid=false;$('#version-select').value=id;$('#version-name').value=v.name;$('#version-note').value=v.note||'';fillFields();changed()}
function loadInitialParameters(){const accepted=null;const p=accepted?{...accepted,source:'备用车本地参考配置（未下发）'}:TuningAid.initialParameters(state);if(!p)return;draftLoaded=true;draft=draftValues(p.values);base={...draft};const stored=state.versions.find(v=>p.hash?v.hash===p.hash:v.id===p.id)||state.versions.find(v=>matchesBeforeLightHeading(v,p.id,p.values));savedId=hasAddedDefaults(p.values)?'':stored?.id||'';$('#version-select').value=savedId;$('#version-name').value=stored?.name||p.id;$('#version-note').value=stored?.note||'';$('#draft-source').textContent='默认载入：'+p.source+' · '+p.id+(hasAddedDefaults(p.values)?'；旧记录缺少新增字段，草稿填兼容默认值；建议读取车载参数确认':'');lockedSpeedRatio=TuningAid.ratio(draft);speedRatioInvalid=false;fillFields();changed()}
function changed(){const diff=schema.filter(s=>draft[s.key]!==base[s.key]);let invalid=false;for(const s of schema){const v=draft[s.key],bad=s.options?!Object.hasOwn(s.options,v):v===null||!Number.isFinite(v)||v<s.min||(s.exclusive_min&&v<=s.min)||(s.max!=null&&v>s.max)||(s.integer&&!Number.isInteger(v));$(`[data-param="${s.key}"]`).classList.toggle('invalid',bad);invalid ||= bad}
 const relationships=draft.forward_min>draft.forward_pwm||draft.forward_pwm>draft.forward_max||draft.startup_pwm>draft.forward_max;invalid ||= relationships||(speedLinked&&speedRatioInvalid);
 $('#dirty').textContent=invalid?'参数需检查':diff.length?`${diff.length} 项未保存`:savedId?'已保存':'车载快照 · 待保存';$('#dirty').className='pill'+(diff.length||invalid?' changed':'');$('#diff-list').innerHTML=diff.length?diff.map(s=>`<div class="diff-row"><span>${esc(s.label)}</span><span>${esc(displayValue(s,base[s.key]))} → <b>${esc(displayValue(s,draft[s.key]))}</b></span></div>`).join(''):'与载入的基准一致';if(relationships)$('#diff-list').innerHTML+='<p class="error">检查PWM上下限关系（含起步PWM）</p>';$('#save').disabled=savingVersion||invalid||!schema.length;$('#deploy').disabled=invalid||diff.length>0||!savedId||!state.online||!state.vehicle?.hook_installed;renderSpeedRelation();renderVehicleSnapshot();renderAlgorithmNote()}
function renderAlgorithmNote(){const method=draft.tracking_method;$('#algorithm-parameter-note').textContent=method==='rpp'?'当前轻量RPP：按实测速度选择前视点，按曲率与减速距离调速，保留陀螺仪内环。新版RPP的预测时间使用实测陀螺仪角速度，设0关闭；预测PP航向增益、横向P和航向P不参与。直线与弯道速度为设定上限；急弯临时限速。':method==='predictive_pp'?'当前预测 Pure Pursuit：横向P、航向P不参与控制。调转弯响应请看前视距离、速度前视系数、预测时间、预测PP航向修正和左右转倍率。':method==='pure_pursuit'?'当前 Pure Pursuit：横向P、航向P、预测时间、预测PP航向修正不参与控制。':method==='pid'?'当前横向P＋航向P＋曲率前馈：前视距离仍影响速度预览，但预测时间和预测PP航向修正不参与转向。':'';}
function renderVehicleSnapshot(){const p=vehicleSnapshot;if(!p)return;$('#vehicle-parameter-table').innerHTML=`<details><summary>展开全部 ${schema.length} 项参数与草稿对照</summary><table><tr><th>参数</th><th>车载读取值</th><th>当前草稿</th></tr>${schema.map(s=>`<tr><td>${esc(s.label)}</td><td>${esc(displayValue(s,p.values[s.key]))}</td><td>${esc(displayValue(s,draft[s.key]))}${p.values[s.key]!==draft[s.key]?'　≠':''}</td></tr>`).join('')}</table></details>`;}
async function readVehicleParameters(){const button=$('#read-vehicle');button.disabled=true;vehicleSnapshot=null;$('#vehicle-parameter-table').innerHTML='';$('#load-vehicle').disabled=true;$('#vehicle-read-status').textContent='正在从小车读取…';try{const p=await api('/api/vehicle-parameters',{});vehicleSnapshot=p;$('#vehicle-read-status').textContent=`${date(p.read_at)} · ${p.host} · ${p.source==='live_controller'?'本轮控制器实际生效（'+p.run_id+'）':'车辆空闲：下次启动配置，尚未本轮运行确认'} · ${p.version} · 直线 ${fmt(p.values.straight_speed)} / 弯道 ${fmt(p.values.turn_speed)} m/s${p.next_launch_version!==p.version?' · 下次启动另为 '+p.next_launch_version:''}${p.error?' · 参数错误：'+p.error:''}`;$('#load-vehicle').disabled=!!p.error;renderVehicleSnapshot();toast('读取完成；草稿未改变')}catch(e){$('#vehicle-read-status').textContent='读取失败：'+e.message;toast(e.message)}finally{button.disabled=false}}
function loadVehicleSnapshot(){if(!vehicleSnapshot||vehicleSnapshot.error)return;const p=vehicleSnapshot;$('#draft-source').textContent='手动读取车载参数：'+p.version;draftLoaded=true;draft=draftValues(p.values);base={...draft};const match=state.versions.find(v=>v.hash===p.hash&&JSON.stringify(v.values)===JSON.stringify(p.values))||state.versions.find(v=>v.hash===p.hash)||state.versions.find(v=>matchesBeforeLightHeading(v,p.version,p.values));savedId=hasAddedDefaults(p.values)?'':match?.id||'';$('#version-select').value=savedId;$('#version-name').value=match?.name||'车载参数 '+p.version;$('#version-note').value=`读取自 ${p.host}，${date(p.read_at)}，${p.source==='live_controller'?'控制器实际回报':'下次启动配置'} ${p.version}`;lockedSpeedRatio=TuningAid.ratio(draft);speedRatioInvalid=false;fillFields();changed();toast('已载入草稿，未下发到小车')}
$('#read-vehicle').onclick=readVehicleParameters;$('#load-vehicle').onclick=loadVehicleSnapshot;
function renderState(){const v=state.vehicle,live=v?.live;const zoneNote=$('#turn-zone-summary');if(zoneNote)zoneNote.textContent=v?.turn_zones?('当前路线大弯区间（距起点沿路线里程）：'+v.turn_zones.map(z=>`${z.side==='left'?'左转':'右转'} ${z.start_m.toFixed(2)}–${z.end_m.toFixed(2)} m`).join('；')+'。其余位置使用普通倍率。数值为手动试验初值，需实车验证。'):'读取车载路线后显示大弯区间。';$('#connection-pill').textContent=state.online?'已连接 · '+state.settings.host:'离线';$('#connection-pill').className='pill'+(state.online?' good':'');$('#side-status').textContent=state.online?'车辆已连接':'车辆未连接';$('#side-dot').className='dot'+(state.online?' good':'');$('#live-state').textContent=live?`本轮运行 · ${live.reason}${live.crosswalk?.approach_speed_limit!=null?' · 斑马线接近限速 '+fmt(live.crosswalk.approach_speed_limit,2)+'m/s':''}${live.speed_source==='scan'?' · 雷达校验反馈':''}`:state.online?'车辆空闲 / 无活动导航':'等待连接';$('#apply-state').textContent=live?.tuning?`控制器生效：${live.tuning.version}${live.tuning.pending_version?'　待应用：'+live.tuning.pending_version:''}`:v?.tuning?`下次启动配置：${v.tuning.version}（尚无本轮生效回报）`:'以当前路线包为准';$('#poll-time').textContent=state.last_poll?'更新 '+new Date(state.last_poll*1000).toLocaleTimeString('zh-CN',{timeZone:'Asia/Hong_Kong',hour12:false})+(state.busy?' · 同步中':''):'尚未同步';$('#connection-error').textContent=state.error||'';
 const old=$('#version-select').value;$('#version-select').innerHTML=state.versions.map(v=>`<option value="${v.id}">${esc(v.name)} · ${v.id}</option>`).join('');if(state.versions.some(v=>v.id===old))$('#version-select').value=old;if(!draftLoaded)loadInitialParameters();
 $('#versions-list').innerHTML=state.versions.slice().reverse().map(v=>`<div class="version-card"><div><strong>${esc(v.name)}</strong><small>${v.id} · ${date(v.created)} · ${v.hash.slice(0,12)}</small><p>${esc(v.note)}</p></div><button data-load="${v.id}">载入此版本</button></div>`).join('')||'<p class="hint">连接小车后自动建立初始版本。</p>';document.querySelectorAll('[data-load]').forEach(b=>b.onclick=()=>{loadVersion(b.dataset.load);tab('tune')});
 for(const r of state.runs){const signature=JSON.stringify(r);if(runSignatures.get(r.id)!==signature)runCache.delete(r.id);runSignatures.set(r.id,signature)}
 const compareChoice=$('#compare-select').value;const view=TuningAid.runView(state.runs,$('#run-select').value,compareChoice,followLatest),runChoice=view.id;const opts=state.runs.map(r=>`<option value="${r.id}">${r.id.replace('forward-','')} · ${r.outcome==='finished'?'完赛':r.outcome==='tasks_incomplete'?'任务未完成':'中断/未完成'}${r.annotation.validity==='invalid'?' · 作废':''}</option>`).join('');$('#run-select').innerHTML=opts;$('#compare-select').innerHTML='<option value="auto">自动选择上一轮（优先同路线）</option><option value="">不对照</option>'+opts;if(state.runs.some(r=>r.id===runChoice))$('#run-select').value=runChoice;if(compareChoice==='auto'||compareChoice===''||state.runs.some(r=>r.id===compareChoice))$('#compare-select').value=compareChoice;
 $('#follow-latest').checked=followLatest;
 $('#run-freshness').textContent=state.runs.length?(followLatest?`自动跟随最新归档：${view.latest}`:`正在查看历史轮次：${view.id}；最新归档：${view.latest}。勾选自动跟随可回到最新。`):'尚无归档轮次。';
 if(state.notice&&lastNotice!==state.notice.id){if(lastNotice!==null){toast('新一轮日志已生成：'+state.notice.id);if(window.Notification?.permission==='granted')new Notification('DUOIA 本轮日志已归档',{body:state.notice.id})}lastNotice=state.notice.id}changed()}
async function refresh(){if(refreshing)return;refreshing=true;try{const next=await api('/api/state');const versions=new Map([...state.versions,...next.versions].map(v=>[v.id,v]));state={...next,versions:[...versions.values()].sort((a,b)=>a.number-b.number)};renderState();if(!$('#tab-runs').classList.contains('hidden')&&renderedRunKey!==TuningAid.runView(state.runs,$('#run-select').value,$('#compare-select').value,followLatest).key)await loadRuns()}catch(e){toast('工作台连接中断：'+e.message)}finally{refreshing=false}}
$('#version-select').onchange=e=>loadVersion(e.target.value);$('#reset').onclick=()=>{if(savedId)return loadVersion(savedId);draft={...base};fillFields();changed()};
$('#save').onclick=async()=>{
 if(savingVersion)return;
 savingVersion=true;
 const button=$('#save');button.disabled=true;button.textContent='正在保存…';
 const submitted={...draft},name=$('#version-name').value,note=$('#version-note').value;
 try{
  const v=await api('/api/version',{name,values:submitted,note});
  if(!state.versions.some(item=>item.id===v.id))state.versions.push(v);
  renderState();
  if(schema.every(s=>draft[s.key]===submitted[s.key])&&$('#version-name').value===name&&$('#version-note').value===note)loadVersion(v.id);
  toast('已保存 '+v.id);
 }catch(e){toast('保存失败：'+e.message)}
 finally{savingVersion=false;button.textContent='保存新版本';changed()}
};
$('#deploy').onclick=async()=>{if(busy)return;busy=true;$('#deploy').disabled=true;try{const r=await api('/api/deploy',{id:savedId,mode:$('#apply-mode').value});$('#deploy-feedback').textContent=`已下发 ${r.requested}；${r.mode==='next_run'?'下一轮启动读取':'等待停稳后控制器确认'}。`;toast('参数请求已写入小车，尚不等于已生效');await refresh()}catch(e){toast(e.message)}finally{busy=false;changed()}};
$('#connection-toggle').onclick=()=>$('#connection-panel').classList.toggle('hidden');$('#connection-form').onsubmit=async e=>{e.preventDefault();try{const connected=await api('/api/connect',{host:$('#host').value.trim(),password:$('#password').value,monitor:$('#monitor').checked});if(!connected.immediate_sync)await api('/api/sync',{});$('#password').value='';toast('正在连接小车');setTimeout(refresh,1000)}catch(e){toast(e.message)}};
$('#sync').onclick=async()=>{await api('/api/sync',{}).catch(e=>toast(e.message));toast('正在读取车辆状态与新日志')};
$('#notify').onclick=async()=>{if(!window.Notification)return toast('当前浏览器不支持系统通知，网页内通知仍可用');const permission=await Notification.requestPermission();toast(permission==='granted'?'已开启本机完成通知':'保留网页内通知')};
function chart(id,series,{xy=false,xUnit=null}={}){const el=$(id);const good=series.flatMap(s=>s.points.filter(p=>p&&Number.isFinite(p[0])&&Number.isFinite(p[1])));if(!good.length){el.innerHTML='<p class="hint">当前轮次没有此项有效样本</p>';return}const W=560,H=260,L=48,R=14,T=16,B=32;let xmin=Math.min(...good.map(p=>p[0])),xmax=Math.max(...good.map(p=>p[0])),ymin=Math.min(...good.map(p=>p[1])),ymax=Math.max(...good.map(p=>p[1]));if(xmax===xmin)xmax=xmin+1;if(ymax===ymin){ymax+=.1;ymin-=.1}let pad=(ymax-ymin)*.08;ymax+=pad;ymin-=pad;if(xy){const ratio=(W-L-R)/(H-T-B),dx=xmax-xmin,dy=ymax-ymin;if(dx/dy>ratio){let middle=(ymax+ymin)/2;ymin=middle-dx/ratio/2;ymax=middle+dx/ratio/2}else{let middle=(xmax+xmin)/2;xmin=middle-dy*ratio/2;xmax=middle+dy*ratio/2}}const sx=x=>L+(x-xmin)/(xmax-xmin)*(W-L-R),sy=y=>H-B-(y-ymin)/(ymax-ymin)*(H-T-B);let svg=`<svg viewBox="0 0 ${W} ${H}" role="img" aria-label="${esc(el.parentElement.querySelector('h3,h2')?.textContent||'数据曲线')}">`;
 for(let i=0;i<=4;i++){let y=ymin+(ymax-ymin)*i/4,x=xmin+(xmax-xmin)*i/4;svg+=`<path d="M${L},${sy(y)}H${W-R}" stroke="#e7edf3"/><text x="${L-7}" y="${sy(y)+4}" text-anchor="end" fill="#8a9bad" font-size="10">${y.toFixed(Math.abs(ymax-ymin)>30?0:2)}</text><text x="${sx(x)}" y="${H-10}" text-anchor="middle" fill="#8a9bad" font-size="10">${x.toFixed(1)}</text>`}
 series.forEach(s=>{let d='',pen=false,prev=null;for(const p of s.points){if(!p||!Number.isFinite(p[0])||!Number.isFinite(p[1])){pen=false;continue}if(!xy&&prev&&p[0]-prev[0]>.75)pen=false;d+=(pen?'L':'M')+sx(p[0]).toFixed(2)+','+sy(p[1]).toFixed(2);pen=true;prev=p}svg+=`<path d="${d}" fill="none" stroke="${s.color}" stroke-width="1.8" ${s.dash?'stroke-dasharray="5 3"':''}/>`});svg+='</svg>';el.innerHTML=svg+`<div class="legend">${series.map(s=>`<span><i style="background:${s.color}"></i>${esc(s.name)}</span>`).join('')}</div><div class="chart-tooltip"></div>`;
 const tip=el.querySelector('.chart-tooltip');el.querySelector('svg').onmousemove=e=>{const rect=e.currentTarget.getBoundingClientRect(),x=xmin+((e.clientX-rect.left)/rect.width*W-L)/(W-L-R)*(xmax-xmin);let lines=[];for(const s of series){const valid=s.points.filter(p=>p&&Number.isFinite(p[1]));if(!valid.length)continue;const p=valid.reduce((a,b)=>Math.abs(b[0]-x)<Math.abs(a[0]-x)?b:a);lines.push(`${s.name}: ${p[1].toFixed(3)} (${p[0].toFixed(2)}${xUnit??(xy?'m':'s')})`)}tip.textContent=lines.join(' ｜ ');tip.style.display='block';tip.style.left='20px';tip.style.top='12px'};el.querySelector('svg').onmouseleave=()=>tip.style.display='none';}
async function getRun(id){if(!id)return null;if(!runCache.has(id))runCache.set(id,await api('/api/run?id='+encodeURIComponent(id)));return runCache.get(id)}
let loadSerial=0;
async function loadRuns(){const serial=++loadSerial,viewKey=TuningAid.runView(state.runs,$('#run-select').value,$('#compare-select').value,followLatest).key;try{const r=await getRun($('#run-select').value);const choice=$('#compare-select').value;const c=await getRun(choice==='auto'?r?.comparison?.baseline_id:choice);if(serial!==loadSerial)return;selectedRun=r;compareRun=c;renderedRunKey=viewKey;if(!r){$('#run-meta').textContent='尚无已归档轮次。连接小车并开启自动监测后，每轮结束自动生成。';return}drawRun(r,c)}catch(e){toast(e.message)}}
$('#run-select').onchange=()=>{followLatest=false;renderState();loadRuns()};$('#compare-select').onchange=loadRuns;
$('#follow-latest').onchange=e=>{followLatest=e.target.checked;renderState();loadRuns()};
function drawRun(r,c){window.dispatchEvent(new CustomEvent("run-fit-selected",{detail:r.id}));let notes=[];if(r.annotation.validity!=='autonomous')notes.push('本轮未标记为“自主无接触”，指标可能受碰撞或干预影响。');if(r.outcome!=='finished')notes.push('本轮未完整完赛，不能把截短的误差统计当成改善。');if(r.parameter_changes)notes.push('本轮包含热应用，参数变化已按样本记录。');if(c&&r.route_hash!==c.route_hash)notes.push('两轮路线不同，耗时与误差只作参考，不是同条件对照。');if(c&&c.annotation.validity!=='autonomous')notes.push('对照轮含未确认或无效数据。');$('#comparison-warning').textContent=notes.join(' ');$('#run-meta').textContent=`${r.id} · ${r.duration.toFixed(2)}s · ${r.parameters.map(p=>p.id).join(' → ')} · 地图 ${r.map_hash.slice(0,10)} · ${r.invalid_rows}行解析失败 · 日志SHA ${r.raw_sha256.slice(0,12)}`;
 const m=r.metrics,cm=c?.metrics,metrics=[['速度 RMSE',m.speed?.rmse,cm?.speed?.rmse,'m/s'],['横向偏差 P95',m.lateral?.p95,cm?.lateral?.p95,'m'],['航向误差 P95',m.heading?.p95,cm?.heading?.p95,'°'],['斑马线 HOLD',m.crosswalk_hold_s,cm?.crosswalk_hold_s,'s']];$('#metrics').innerHTML=metrics.map(([label,v,other,unit])=>`<div class="metric"><span>${label}</span><b>${fmt(v,2)} <span>${unit}</span></b><small>${c?'对照 '+fmt(other,2)+' '+unit:'行驶段指标 / 停稳后等待'}</small></div>`).join('');$('#validity').value=r.annotation.validity;$('#annotation-note').value=r.annotation.note||'';
 const line=(run,key,name,color,driveOnly=false)=>({name,color,points:run.records.map(x=>driveOnly&&!x.driving?null:[x.t,x[key]])});const compare=(key,drive=false)=>c?[line(c,key,'对照轮', '#8b62cc',drive)]:[];
 chart('#chart-route',[{name:'规划路线',color:'#2368e8',points:r.route.map(p=>[p[0],p[1]])},{name:'控制定位',color:'#e87f41',points:r.records.map(x=>x.pose?[x.pose[0],x.pose[1]]:null)},...(c&&r.map_hash===c.map_hash?[{name:'对照轮定位',color:'#8b62cc',points:c.records.map(x=>x.pose?[x.pose[0],x.pose[1]]:null)}]:[])],{xy:true});
 chart('#chart-speed',[line(r,'target','目标','#2368e8'),line(r,'speed','控制反馈','#e87f41'),...compare('speed')]);chart('#chart-lateral',[line(r,'lateral','本轮横向偏差','#2368e8',true),...compare('lateral',true)]);chart('#chart-heading',[line(r,'heading_error_deg','本轮航向误差','#2368e8',true),...compare('heading_error_deg',true)]);chart('#chart-yaw',[line(r,'reference_yaw_rate','曲率参考','#2368e8'),line(r,'odom_yaw_rate','里程计差分','#e87f41'),{name:'内环角速度目标',color:'#8b62cc',points:r.records.map(x=>[x.t,x.gyro?.active?x.gyro.reference:null])},{name:'陀螺仪实测（滤波）',color:'#16a085',points:r.records.map(x=>[x.t,x.gyro?.valid?x.gyro.filtered:null])},...compare('odom_yaw_rate')]);chart('#chart-pwm',[line(r,'pwm','本轮PWM','#2368e8'),...compare('pwm')]);chart('#chart-steer',[line(r,'steering','本轮指令','#2368e8'),...compare('steering')]);chart('#chart-error',[line(r,'speed_error','本轮误差','#2368e8'),...compare('speed_error')]);
 const params=r.parameters.at(-1)?.values||{},other=c?.parameters.at(-1)?.values||state.versions[0]?.values||{};$('#run-param-diff').innerHTML=`<p class="hint">${c?'对照所选轮次':'对照V1初始参数'}；本表属于 ${esc(r.id)}，不是车端当前配置；多版本轮次此表显示最后版本，完整变化保留在JSON。</p><table><tr><th>参数</th><th>对照</th><th>本轮最后版本</th></tr>${schema.filter(s=>params[s.key]!==other[s.key]).map(s=>`<tr><td>${esc(s.label)}</td><td>${esc(displayValue(s,other[s.key]))}</td><td>${esc(displayValue(s,params[s.key]))}</td></tr>`).join('')||'<tr><td colspan="3">参数一致</td></tr>'}</table><p class="hint">速度 IAE：${fmt(m.speed_iae)} m · 最大横向偏差：${fmt(m.lateral?.maximum)} m · 等待重置事件：${m.reset_count}</p>`;
 const labels={bbox_trigger:'识别达到停车条件',brake_started:'开始制动',stopped_wait_started:'确认停稳，开始等待',resume_tracking:'恢复寻迹',red_stop:'红灯停车',green_detected:'检测到绿灯',green_resume:'绿灯恢复',traffic_monitor_started:'开始红绿灯监测'};$('#events').innerHTML=r.events.map(e=>`<div class="event"><b>${fmt(e.t,2)}s</b><span>${esc(labels[e.event]||e.event)}</span></div>`).join('')||'<p class="hint">本轮没有视觉事件记录。</p>';
}
$('#annotate').onclick=async()=>{if(!selectedRun)return;try{await api('/api/annotate',{id:selectedRun.id,validity:$('#validity').value,note:$('#annotation-note').value});runCache.delete(selectedRun.id);await loadRuns();await refresh();toast('实测确认已保存，原始日志未改动')}catch(e){toast(e.message)}};
$('#export-json').onclick=()=>{if(selectedRun)location.href='/api/export?id='+encodeURIComponent(selectedRun.id)};$('#export-csv').onclick=()=>{if(selectedRun)location.href='/api/export?format=csv&id='+encodeURIComponent(selectedRun.id)};
(async()=>{try{const b=await api('/api/bootstrap');token=b.token;state=b.state;schema=b.schema.map(s=>tuningField(s,state.vehicle_profile));renderServiceControls(b.features);$('#read-vehicle').disabled=!b.features?.vehicle_parameters;if(!b.features?.vehicle_parameters){$('#read-vehicle').textContent='读取参数（需重启工作台）';$('#vehicle-read-status').textContent='代码已更新，当前后台仍是旧版本；重启本机工作台服务后即可主动读取。草稿和车载参数保持不变。'}$('#host').value=state.settings.host;$('#monitor').checked=state.settings.monitor;renderFields();if(state.vehicle_profile==='backup'){$('#apply-mode').querySelector('[value=stationary]').remove();document.querySelector('.locked').textContent='车辆标定和启动阈值仅下一轮生效；斑马线、红绿灯沿用原路线包及测试开关。';}renderState();tab((location.hash||'#tune').slice(1));if(!state.password_set)$('#connection-panel').classList.remove('hidden');setInterval(refresh,3000)}catch(e){toast(e.message)}})();

function renderServiceControls(features){
 const panel=document.createElement('div');panel.className='card';panel.style.margin='0 0 20px';
 if(!features?.speed_input_unlimited){
  panel.innerHTML='<b>此端口仍是旧后台。</b> <a href="http://127.0.0.1:8771/">打开新版调参工作台（解除提速输入上限）</a><p>历史轮次与参数已迁移。请在新版连接小车后调参。</p>';
 }else{
  panel.innerHTML='<b>提速参数手动输入不限上限</b><p>包括速度、加减速度、RPP调速参数、速度PI、起步补偿及前进PWM。数值仍须有效，PWM须满足上下限关系；实际输出以车端驱动上限为准。</p><button id="stop-workbench-service">关闭本地工作台后台</button>';
  panel.querySelector('button').onclick=async()=>{if(!confirm('关闭本地工作台后台？不会停止小车或建图IDE。'))return;try{await api('/api/shutdown',{});panel.innerHTML='本地工作台后台已关闭。需要时使用原启动入口重新打开。';}catch(e){toast(e.message)}};
 }
 document.querySelector('main').prepend(panel);
}

window.vehicleSwitchBlocked=()=>savingVersion||busy?'当前操作尚未完成，请稍后切换。':draftLoaded&&schema.some(s=>draft[s.key]!==base[s.key])?'请先保存当前车的参数草稿，再切换车辆。':'';
