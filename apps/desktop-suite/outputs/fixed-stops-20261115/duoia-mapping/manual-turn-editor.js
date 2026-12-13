/* Route-distance selection: crossing branches stay distinct. No navigation commands. */
(()=>{
function nearby(route,x,y){
 const d=route.map(p=>Math.hypot(p[0]-x,p[1]-y)),best=Math.min(...d);if(best>.35)return [];
 const groups=[];let group=[];
 for(let i=0;i<d.length;i++){if(d[i]<=Math.min(.35,best+.12))group.push(i);else if(group.length){groups.push(group);group=[];}}
 if(group.length)groups.push(group);
 return groups.map(g=>g.reduce((a,b)=>d[a]<d[b]?a:b)).sort((a,b)=>d[a]-d[b]);
}
function interval(route,index,before,after,side,scale,fade){
 if(!Number.isInteger(index)||!route[index])throw Error('请先在路线图上选点');
 if(![before,after,scale,fade].every(Number.isFinite)||before<0||after<0||before+after<.05)throw Error('请输入有效作用范围，至少0.05米');
 if(scale<.05||scale>1.5||fade<.1||fade>1)throw Error('倍率范围0.05–1.5，过渡距离0.1–1米');
 const s=route[index][2];return {index,side,start_m:Math.max(0,s-before),end_m:Math.min(route.at(-1)[2],s+after),scale,fade_m:fade};
}
if(typeof module!=='undefined')module.exports={nearby,interval};
if(typeof document==='undefined')return;
let snapshot=null,draft=null,chosen=null,editing=-1,busy=false;
const $=id=>document.getElementById('mt-'+id),say=t=>{$('status').textContent=t;};
async function api(data){const r=await fetch('/api/manual-turns',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)}),v=await r.json();if(!r.ok)throw Error(v.error||'操作失败');return v;}
function pointName(i){const p=snapshot.route[i];return `${p[2].toFixed(2)}m · (${p[0].toFixed(2)}, ${p[1].toFixed(2)}) · 朝向${(p[3]*180/Math.PI).toFixed(0)}°`;}
function selectPoint(indices){$('branch').replaceChildren(...indices.map(i=>new Option(pointName(i),String(i))));chosen=indices[0]??null;editing=-1;$('add').textContent='添加此区间';draw();}
function current(){return interval(snapshot.route,chosen,Number($('before').value),Number($('after').value),$('side').value,Number($('scale').value),Number($('fade').value));}
function draw(){
 if(!snapshot)return;const svg=$('map'),m=snapshot.map,r=snapshot.route,ns='http://www.w3.org/2000/svg';svg.replaceChildren();
 const width=m.width*m.resolution,height=m.height*m.resolution;
 svg.setAttribute('viewBox',`${m.origin[0]-.12} ${-m.origin[1]-height-.12} ${width+.24} ${height+.24}`);
 function node(tag,attrs){const n=document.createElementNS(ns,tag);for(const [k,v] of Object.entries(attrs))n.setAttribute(k,String(v));svg.append(n);return n;}
 node('image',{href:m.url,x:m.origin[0],y:-m.origin[1]-height,width,height});
 function line(start,end,color,w,dash=''){const pts=r.filter(p=>p[2]>=start&&p[2]<=end);if(pts.length)node('polyline',{points:pts.map(p=>`${p[0]},${-p[1]}`).join(' '),fill:'none',stroke:color,'stroke-width':w,'stroke-dasharray':dash,'stroke-linecap':'round','pointer-events':'none'});}
 line(0,r.at(-1)[2],'#8c98aa',.025);
 for(const z of snapshot.auto){const on=snapshot.auto_settings['turn_'+z.side+'_enabled'];line(z.start_m,z.end_m,z.side==='left'?'#1675d1':'#d26c18',.055,on?'':'.07 .05');}
 for(const z of draft.zones){line(Math.max(0,z.start_m-z.fade_m),z.end_m+z.fade_m,'#a441b3',.07,'.04 .05');line(z.start_m,z.end_m,'#a441b3',.07,draft.enabled?'':'.08 .05');}
 for(const s of [0,5.34,10.33,11.2,13.08,16.89,r.at(-1)[2]]){
  const p=r.reduce((a,b)=>Math.abs(a[2]-s)<Math.abs(b[2]-s)?a:b);node('circle',{cx:p[0],cy:-p[1],r:.035,fill:'#24354b'});
  const t=node('text',{x:p[0]+.045,y:-p[1]-.10,'font-size':.13,fill:'#24354b','pointer-events':'none'});t.textContent=`${p[2].toFixed(2)}m`;
 }
 if(chosen!==null){const p=r[chosen];try{const z=current();line(z.start_m,z.end_m,'#00a2a2',.035);}catch(_){}
  node('circle',{cx:p[0],cy:-p[1],r:.09,fill:'none',stroke:'#e83d54','stroke-width':.025});
  node('line',{x1:p[0],y1:-p[1],x2:p[0]+.22*Math.cos(p[3]),y2:-p[1]-.22*Math.sin(p[3]),stroke:'#e83d54','stroke-width':.025});
 }
}
function render(){
 $('enabled').checked=draft.enabled;$('list').replaceChildren();
 draft.zones.forEach((z,i)=>{const row=document.createElement('div');row.className='mt-row';const text=document.createElement('span');text.textContent=`${i+1}. ${z.side==='left'?'左转':'右转'} ${z.start_m.toFixed(2)}–${z.end_m.toFixed(2)}m → ${z.scale}×（过渡 ${z.fade_m}m）`;
 const edit=document.createElement('button');edit.textContent='选中修改';edit.onclick=()=>{selectPoint([z.index]);editing=i;$('side').value=z.side;$('before').value=(snapshot.route[z.index][2]-z.start_m).toFixed(3);$('after').value=(z.end_m-snapshot.route[z.index][2]).toFixed(3);$('scale').value=z.scale;$('fade').value=z.fade_m;$('add').textContent='更新此区间';draw();};
 const del=document.createElement('button');del.textContent='删除';del.onclick=()=>{draft.zones.splice(i,1);editing=-1;$('add').textContent='添加此区间';render();say('草稿已修改，保存后下一轮生效。');};row.append(text,edit,del);$('list').append(row);});
 if(!draft.zones.length)$('list').textContent='尚无手动补偿区间。';draw();
}
async function operation(fn){if(busy)return;busy=true;const controls=()=>document.querySelectorAll('#manual-turn-panel button,#manual-turn-panel input,#manual-turn-panel select');controls().forEach(e=>e.disabled=true);try{await fn();}catch(e){say(e.message);}finally{busy=false;controls().forEach(e=>e.disabled=false);}}
async function init(){
 const profile=await (await fetch('/api/vehicle-profile')).json();if(profile.id!=='backup'&&profile.vehicle_profile!=='backup')return;
 const panel=document.createElement('section');panel.className='card';panel.id='manual-turn-panel';
 panel.innerHTML=`<h2>手动选点转向补偿</h2><p>直接读取这辆车已上传的路线。点击路线选点，按行驶里程设置作用范围；交叉处可在“选中位置”中选择经过分支。</p>
 <button id="mt-read">重新读取车载路线</button> <button id="mt-middle">选中中间桶下方参考点</button><p id="mt-info"></p>
 <svg id="mt-map" style="touch-action:manipulation;cursor:crosshair" aria-label="手动补偿路线图"></svg>
 <small>蓝：自动左大弯；橙：自动右大弯；紫：手动区间；青：当前选点范围；红圈和短线：选点与行驶方向。虚线表示关闭或过渡区。自动区间倍率在调参台设置。</small>
 <div class="mt-fields"><label>选中位置<select id="mt-branch" aria-label="选中路线位置"></select></label><label>补偿方向<select id="mt-side"><option value="right">右转</option><option value="left">左转</option></select></label>
 <label>选点前范围（米）<input id="mt-before" type="number" min="0" step="0.05" value="0.7"></label><label>选点后范围（米）<input id="mt-after" type="number" min="0" step="0.05" value="0.8"></label>
 <label>该段倍率<input id="mt-scale" type="number" min="0.05" max="1.5" step="0.01" value="0.65"></label><label>两端过渡（米）<input id="mt-fade" type="number" min="0.1" max="1" step="0.05" value="0.3"></label></div>
 <button id="mt-add">添加此区间</button><div id="mt-list"></div><label style="display:flex;justify-content:flex-start"><input id="mt-enabled" type="checkbox" style="width:auto">启用手动选点补偿</label>
 <button id="mt-save">保存到此车（下一轮生效）</button><p id="mt-status" role="status"></p>
 <small>手动区间优先于自动大弯倍率，按左右转分别替代。关闭后恢复调参台原设置。补偿绑定当前路线，换路线后须重新选点；保存不会发车。增大倍率只能加强已有转向，直行指令不会因此主动转弯。</small>
 <style>.mt-fields{display:grid;grid-template-columns:1fr 1fr;gap:0 24px}.mt-fields label:first-child{grid-column:1/-1;grid-template-columns:120px 1fr}.mt-fields select{padding:8px;min-width:0;max-width:100%}.mt-row{display:flex;align-items:center;gap:10px;flex-wrap:wrap;margin:12px 0}.mt-row span{flex:1;min-width:240px}#mt-status{white-space:pre-wrap;color:#875121}@media(max-width:650px){.mt-fields{grid-template-columns:1fr}}</style>`;
 document.getElementById('routePanel').after(panel);
 $('read').onclick=()=>operation(async()=>{say('读取车载路线和补偿设置…');snapshot=await api({action:'read'});draft=structuredClone(snapshot.manual);chosen=null;editing=-1;$('branch').replaceChildren();$('add').textContent='添加此区间';$('info').textContent=`当前车载路线：${snapshot.package} · 全长 ${snapshot.route.at(-1)[2].toFixed(2)}m`;
 render();say(snapshot.manual.status==='route_changed'?'路线已变化，旧选点已失效。请为当前路线重新选点。':snapshot.manual.status==='invalid'?'车载手动补偿配置无效，已停用；请重新编辑保存。':'已读取。点击路线或选中参考点后编辑。');});
 $('middle').onclick=()=>{if(!snapshot)return say('请先读取车载路线');const r=snapshot.route;const candidates=r.map((p,i)=>({p,i})).filter(x=>x.p[4]<-.1&&x.p[0]>3&&x.p[0]<5&&x.p[1]>.9&&x.p[1]<1.8);if(!candidates.length)return say('当前路线未找到该参考区域，请直接在图上选点');const best=candidates.reduce((a,b)=>Math.hypot(a.p[0]-4.15,a.p[1]-1.42)<Math.hypot(b.p[0]-4.15,b.p[1]-1.42)?a:b);selectPoint([best.i]);$('side').value='right';draw();say('已选中中间桶下方参考点。检查红圈和行驶方向后添加区间。');};
 $('map').onclick=e=>{if(!snapshot||busy)return;const pt=$('map').createSVGPoint();pt.x=e.clientX;pt.y=e.clientY;const p=pt.matrixTransform($('map').getScreenCTM().inverse()),ids=nearby(snapshot.route,p.x,-p.y);if(!ids.length)return say('请点击路线附近（0.35米以内）');selectPoint(ids);say(ids.length>1?'附近有多个经过分支，请按里程和朝向选择。':'已选点。调整范围和倍率后点击添加。');};
 $('branch').onchange=()=>{chosen=Number($('branch').value);draw();};
 for(const id of ['before','after','side','scale','fade'])$(id).oninput=draw;
 $('enabled').onchange=()=>{if(!draft)return;draft.enabled=$('enabled').checked;render();say('开关草稿已修改，保存后下一轮生效。');};
 $('add').onclick=()=>{try{if(!snapshot)throw Error('请先读取车载路线');const z=current();if(editing>=0)draft.zones[editing]=z;else draft.zones.push(z);editing=-1;$('add').textContent='添加此区间';render();say('区间已加入草稿，勾选启用并保存后下一轮生效。');}catch(e){say(e.message);}};
 $('save').onclick=()=>operation(async()=>{if(!snapshot)throw Error('请先读取车载路线');say('正在保存并核对车载设置…');const v=await api({action:'save',revision:snapshot.revision,manual:draft});snapshot.revision=v.revision;draft=v.manual;render();say(`已保存到备用车：${draft.enabled?'启用':'关闭'}，${draft.zones.length}个手动区间；下一轮启动生效。`);});
 $('read').click();
}
init().catch(e=>console.error('手动补偿编辑器',e));
})();
