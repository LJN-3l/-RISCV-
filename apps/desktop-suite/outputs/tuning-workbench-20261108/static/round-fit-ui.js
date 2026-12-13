let fittedResult=null,fitRequest=0,fitSelected=null,fittedFocus='auto';
const fitReason={not_finished:'日志未记录完赛',parameters_changed_or_missing:'本轮参数变化或缺失',less_than_8s_tracking:'有效寻迹不足8秒',route_coverage_below_90pct:'路线覆盖不足90%',marked_invalid_contact_or_intervention:'标记接触/干预/作废',different_route_hash:'路线不同',different_map_hash:'地图不同',different_release:'控制版本不同',different_feedback_source:'反馈来源不同',too_few_comparable_runs:'可比轮次不足',parameters_changed_together_or_poor_excitation:'参数总是一起变化，无法分清各项作用',bootstrap_insufficient_independent_variation:'独立变化不足'};
function fitText(s){if(s?.startsWith('changed_fixed_parameter:')){let k=s.split(':')[1];return '固定参数改变：'+(schema.find(x=>x.key===k)?.label||k)}return fitReason[s]||s}
function fitFocus(){return $('#fit-focus')?.value||'auto'}
async function updateRoundFit(id){if(!id)return;let requestId=++fitRequest,requestedFocus=fitFocus();fitSelected=id;$('#fit-result').textContent=requestedFocus==='auto'?'正在核对各路段、历史试验和候选参数，计算完成后给出一个下一轮方案…':'正在核对原始日志并拟合…';$('#fit-load').disabled=true;$('#fit-apply').disabled=true;$('#fit-export').disabled=true;try{let r=await api('/api/recommendation?id='+encodeURIComponent(id)+'&focus='+encodeURIComponent(requestedFocus));if(requestId!==fitRequest)return;fittedResult=r;fittedFocus=requestedFocus;let fit=r.fit,seg=r.latest_metrics.segments;
 let html=localFitHTML(r);html+=`<details><summary>完整轮次回归（与局部建议独立）</summary><p class="note"><b>${esc(r.reason)}</b></p><p class="hint">基准：${esc(r.base_run)} · ${esc(r.model_version)} · 可比完整轮次 ${r.samples.length} · 排除 ${r.excluded.length} · 覆盖 ${(r.latest_metrics.coverage_fraction*100).toFixed(1)}%</p>`;
 if(r.latest_quality_reasons.length)html+=`<p>${r.latest_quality_reasons.map(x=>esc(fitText(x))).join('；')}</p>`;
 html+='<table><tr><th>实测分段</th><th>秒</th><th>横向RMSE/m</th><th>航向RMSE/°</th><th>速度RMSE/(m/s)</th></tr>'+Object.entries(seg).map(([k,m])=>`<tr><td>${{all:'全寻迹',straight:'直道',left:'左弯',right:'右弯'}[k]}</td><td>${fmt(m?.seconds,2)}</td><td>${fmt(m?.lateral_rmse_m)}</td><td>${fmt(m?.heading_rmse_deg,2)}</td><td>${fmt(m?.speed_rmse_mps)}</td></tr>`).join('')+'</table>';
 if(fit)html+=`<p>拟合变量：${fit.keys.map(k=>esc(schema.find(s=>s.key===k)?.label||k)).join('、')}<br>留一轮预测MAE：${fmt(fit.loo_mae)}；均值基线MAE：${fmt(fit.loo_baseline_mae)}；改进：${fit.loo_improvement==null?'未验证':fmt(fit.loo_improvement*100,1)+'%'}<br>${fit.reason?esc(fitText(fit.reason)):''}</p>`;
 if(r.suggestions.length)html+='<table><tr><th>建议只改这一项</th><th>本轮</th><th>候选</th><th>预测评分下降（非实测）</th></tr>'+r.suggestions.map(s=>`<tr><td>${esc(s.label)}</td><td>${s.before}</td><td>${s.after}</td><td>${fmt(s.predicted_score_reduction)}</td></tr>`).join('')+'</table>';
 else html+=`<p><b>下一步：</b>${esc(r.experiment.instruction)}</p>`+r.experiment.candidates.map(c=>`<p>${esc(c.label)}：${esc(schema.find(s=>s.key===c.key)?.label||c.key)} ${c.before} → ${c.after}（辨识试验，未判定优劣）</p>`).join('');
 html+=`<details><summary>数学模型、入选轮次和排除依据</summary><p>J = 时间加权均值[(横向误差/0.15m)² + 0.5×(航向误差/0.25rad)² + 0.25×(速度误差/0.30m/s)²]。这些分母是评分尺度，不是比赛限制。</p><p>J ≈ β₀ + Σ βᵢ×(参数ᵢ−本轮参数ᵢ)/参数尺度。使用岭回归、留一整轮验证、整轮重采样置信区间；新地图、版本或速度不混合。只建议有数据支持的单项小步变化。</p><p>${esc(r.assumption)}</p><p>入选：${r.samples.map(x=>esc(x.id)).join('、')||'无'}</p>${fitExclusionsHTML(r.excluded)}<p>${r.limitations.map(esc).join('<br>')}</p></details>`;
 if(!r.vehicle_context?.known||!r.vehicle_context.same_release)html+='<p class="note">当前车辆版本未确认或与此轮不同。此模型不能当成新版本的实测结果；先使用当前版本完成基准轮。</p>';
 html+='</details>';$('#fit-result').innerHTML=html;$('#fit-export').disabled=false;$('#fit-load').disabled=!r.apply_preview;$('#fit-apply').disabled=!r.apply_preview;
 const points=r.samples.map((s,i)=>[i+1,s.score]);chart('#fit-chart',[{name:'完整实测轮评分',color:'#2368e8',points},...(fit?.loo_predictions?[{name:'留一轮预测（非实测）',color:'#e87f41',points:fit.loo_predictions.map((v,i)=>[i+1,v])}]:[])],{xUnit:'轮'});
 const pair=r.local?.comparisons?.[0];if(pair?.new?.losses&&pair?.old?.losses){const xs=pair.new.losses.map((v,i)=>pair.start_m+i*.1);chart('#fit-chart',[{name:'前轮同段误差评分',color:'#e87f41',points:pair.old.losses.map((v,i)=>[xs[i],v])},{name:'本轮同段误差评分',color:'#2368e8',points:pair.new.losses.map((v,i)=>[xs[i],v])}],{xUnit:'m'})}
 }catch(e){if(requestId===fitRequest)$('#fit-result').textContent='拟合失败：'+e.message}}
window.addEventListener('run-fit-selected',e=>updateRoundFit(e.detail));
$('#fit-refresh').onclick=()=>updateRoundFit(selectedRun?.id||fitSelected);
$('#fit-focus').onchange=()=>updateRoundFit(selectedRun?.id||fitSelected);
$('#fit-result').addEventListener('click',e=>{const b=e.target.closest('[data-fit-scenario]');if(!b)return;const focus=b.dataset.fitScenario;if(!['traffic','turn'].includes(focus))return;$('#fit-focus').value=focus;updateRoundFit(selectedRun?.id||fitSelected)});
$('#fit-load').onclick=()=>{let p=fittedResult?.apply_preview;if(!p)return;
 // Preserve every unrelated manual draft edit.
 const c=p.change;if(draft[c.key]!==c.before){toast('草稿中该参数与车载基准不同，请先核对；未覆盖草稿');return}
 draft[c.key]=c.after;savedId='';draftLoaded=true;
 fillFields();
 $('#version-name').value=(fittedResult.local?.mode==='comprehensive_search'?'综合优化 ':'局部探索 ')+fittedResult.base_run;$('#version-note').value=c.label+': '+c.before+' → '+c.after+'；尚未实车验证';
 changed();tab('tune');toast('仅该项载入草稿，未下发')};
$('#fit-apply').onclick=async()=>{let r=fittedResult,p=r?.apply_preview;if(!p)return;
 $('#fit-apply').disabled=true;
 try{let reply=await api('/api/apply-recommendation',{run:r.base_run,preview_token:p.token,focus:fittedFocus});
  toast('已保存并下发 '+reply.version+'，下次启动生效；本轮运行参数不变');
  $('#fit-result').insertAdjacentHTML('afterbegin',`<p class="note">已下发 ${esc(reply.version)}：${esc(reply.change.label)} ${reply.change.before} → ${reply.change.after}。下次启动生效，等待新日志验证。</p>`);
  fittedResult.apply_preview=null;$('#fit-load').disabled=true;await refresh();
 }catch(e){toast(e.message);$('#fit-result').insertAdjacentHTML('afterbegin',`<p class="note">${esc(e.message)}；刷新建议后再试。</p>`)}
};
$('#fit-export').onclick=()=>{if(!fittedResult)return;let url=URL.createObjectURL(new Blob([JSON.stringify(fittedResult,null,2)],{type:'application/json'}));let a=document.createElement('a');a.href=url;a.download=fittedResult.base_run+'-parameter-model.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000)};

function localFitHTML(r){const l=r.local;if(!l)return '';if(l.mode==='comprehensive_search')return comprehensiveFitHTML(r);if(l.mode==='scenario_search')return scenarioFitHTML(r);let w=l.window,s=l.suggestion,p=r.apply_preview;
 let h=`<h3>${l.mode==='traffic_phase_search'?'红绿灯前分阶段调参':'局部弯道调参'} · ${!s?'诊断 / 暂无候选':l.confidence==='single_pair_observation'?'单项对照候选':'待验证的单项试验'}</h3><p><b>${esc(fitText(l.reason||l.status))}</b></p>`;
 if(l.focus)h+=`<p>${esc(l.focus)}</p>`;
 if(w)h+=`<p>${w.direction==='left'?'左':'右'}弯，已覆盖路线距离 ${fmt(w.start_m,2)}–${fmt(w.end_m,2)} 米；${l.diagnosis.samples} 个样本。横偏 RMSE ${fmt(w.lateral_rmse_m)} 米，最大 ${fmt(w.max_lateral_m)} 米；航向误差 ${fmt(w.heading_min_deg,1)}° 至 ${fmt(w.heading_max_deg,1)}°。</p>`;
 if(s)h+=`<p>基于该轮的建议：<b>${esc(s.label)} ${s.before} → ${s.after}</b>。${esc(s.basis)}</p><p class="hint">仅是下一轮候选，没有编造预测改善幅度。速度不变。</p>`;
 if(p)h+=`<p class="note">一键下发预览（以当前车载值为准）：<b>${esc(p.change.label)} ${p.change.before} → ${p.change.after}</b>；直线 ${p.values.straight_speed} / 弯道 ${p.values.turn_speed} m/s 保持。${p.transfer?'当前版本或参数与日志不同，此次仅迁移探索方向；新版本需重新积累对照。':''}</p>`;
 else if(r.application)h+=`<p class="note">该轮建议已下发 ${esc(r.application.version)}，等待下一轮日志再计算，不重复叠加。</p>`;
 else if(s)h+='<p class="note">候选已生成。连接车辆并刷新建议后显示一键下发预览；算法不同时需重新建立基准。</p>';
 if(l.comparisons.length)h+='<table><tr><th>对照轮次</th><th>共同距离/m</th><th>前轮→本轮评分（越低越好）</th><th>变化</th><th>同时改变参数数</th></tr>'+l.comparisons.map(c=>`<tr><td>${esc(c.id)}</td><td>${fmt(c.start_m,1)}–${fmt(c.end_m,1)}</td><td>${fmt(c.old.score)} → ${fmt(c.new.score)}</td><td>${fmt(c.relative_change*100,1)}%</td><td>${c.changed_parameters.length}${c.changed_parameters.length!==1?'，不归因':''}${!c.comparable_speed?'；速度条件不同':''}</td></tr>`).join('')+'</table>';
 if(l.phases)h+=phaseFitHTML(l);
 h+='<details><summary>局部模型规则</summary><p>未完赛可以参与；至少5个样本、连续0.7秒且覆盖0.6米。相同地图、路线、控制版本、反馈来源及单项参数变化时，按共同距离每0.1米对比，禁止外推。横偏、航向和速度误差使用与完整模型相同的归一化尺度，但按距离加权。多个参数一起改变只展示比较，不判定单项作用。已标记碰撞/干预/作废轮次排除，未标记轮次按用户约定无干预处理。</p>';
 h+=l.mode==='traffic_phase_search'?'<p>分阶段模式不再由第一组对照的固定10%门槛决定调参。先展示同参数波动、参数是否被独立试过、制动前响应滞后，再给有明确假设的单项试验。尚未辨识出的参数不宣称已找到最优值；制动后的样本不参与响应拟合。</p>':'<p>无红绿灯事件时仍使用通用局部探索：初始约3%；同段评分改善超过10%再试2%，变差超过10%回退最多5%；差异小时观察。</p>';
 h+='<p>不是轨迹仿真，不保证下一轮一定改善。提前结束不单独视为变差。</p></details>';
 return h;
}

function phaseFitHTML(l){let h=`<p class="note">${esc(l.structural_note)}</p>`;
 const names={turn:'停车前弯道',exit:'出弯至制动前',brake:'制动',wait:'等待',resume:'恢复至日志结束'};
 h+='<table><tr><th>阶段</th><th>样本 / 秒</th><th>横偏RMSE/m</th><th>航向RMSE/°</th><th>首→末航向误差/°</th><th>累计转动/°</th></tr>'+Object.entries(l.phases).map(([k,m])=>m?`<tr><td>${names[k]}</td><td>${m.samples} / ${fmt(m.seconds,2)}</td><td>${fmt(m.lateral_rmse_m)}</td><td>${fmt(m.heading_rmse_deg,1)}</td><td>${fmt(m.heading_start_deg,1)} → ${fmt(m.heading_end_deg,1)}</td><td>${fmt(m.yaw_change_deg,1)}</td></tr>`:'').join('')+'</table><p class="hint">航向来自日志定位；累计转动不是航向误差。各阶段时间加权，短片段样本不足时仅作诊断。</p>';
 const rep=l.repeatability,lag=l.response;
 h+=`<p>同参数重复对照 ${rep.pairs} 组；同弯评分最大实测变化 ${rep.max_observed_relative_change==null?'暂无重复':fmt(rep.max_observed_relative_change*100,1)+'%'}。${esc(rep.note)}</p>`;
 h+=`<p>本组曾变化的参数：${l.identifiability.observed_changed_keys.map(k=>esc(schema.find(s=>s.key===k)?.label||k)).join('、')||'无'}；尚未变化的候选参数：${l.identifiability.untested_keys.map(k=>esc(schema.find(s=>s.key===k)?.label||k)).join('、')||'无'}。</p>`;
 if(lag.status==='observed')h+=`<p><b>响应滞后扫描：</b>${lag.runs.length} 轮、${lag.samples} 个制动前样本；接近最小验证误差的延迟区间 ${lag.near_best_range_s.map(x=>fmt(x,2)).join('–')} 秒（误差在最小值5%内，非置信区间）。留出轮角速度RMSE：零延迟 ${fmt(lag.zero_delay_rmse_rad_s)} → 最佳延迟 ${fmt(lag.rmse_rad_s)} rad/s；均值基线 ${fmt(lag.mean_baseline_rmse_rad_s)} rad/s。</p><details><summary>查看延迟扫描实算数据</summary><table><tr><th>延迟/秒</th><th>留出轮RMSE/(rad/s)</th></tr>${lag.profile.map(p=>`<tr><td>${fmt(p.delay_s,2)}</td><td>${fmt(p.rmse_rad_s)}</td></tr>`).join('')}</table></details>`;
 h+=`<p class="hint">${esc(lag.note)}</p><details><summary>各轮停车前后对照</summary><table><tr><th>轮次</th><th>出弯航向RMSE/°</th><th>制动首→末航向误差/°</th><th>制动转动/°</th></tr>${l.phase_history.map(r=>`<tr><td>${esc(r.id)}</td><td>${fmt(r.phases.exit?.heading_rmse_deg,1)}</td><td>${fmt(r.phases.brake?.heading_start_deg,1)} → ${fmt(r.phases.brake?.heading_end_deg,1)}</td><td>${fmt(r.phases.brake?.yaw_change_deg,1)}</td></tr>`).join('')}</table></details>`;
 h+='<p><b>下一轮验证：</b></p><ol>'+l.validation_plan.map(x=>`<li>${esc(x)}</li>`).join('')+'</ol>';return h;
}


function fitExclusionsHTML(excluded){
 const counts=new Map();for(const run of excluded||[])for(const reason of new Set(run.reasons||[])){const label=fitText(reason);counts.set(label,(counts.get(label)||0)+1)}
 if(!excluded?.length)return '<p>排除：无</p>';
 return `<details><summary>排除原因汇总（${excluded.length}轮，可展开核对）</summary><p class="hint">一轮可以有多个原因，计数不相加为总轮数。</p><table><tr><th>原因</th><th>涉及轮数</th></tr>${[...counts].sort((a,b)=>b[1]-a[1]).map(([reason,n])=>`<tr><td>${esc(reason)}</td><td>${n}</td></tr>`).join('')}</table><details><summary>逐轮原始排除明细</summary>${excluded.map(run=>`<p>${esc(run.id)}：${(run.reasons||[]).map(reason=>esc(fitText(reason))).join('；')}</p>`).join('')}</details></details>`;
}

function scenarioFitHTML(r){
 const l=r.local,s=l.suggestion,p=r.apply_preview,selected=l.selected_focus;
 const selectedName={traffic:'红绿灯前出弯',turn:'最后一个弯道'}[selected]||'自动诊断';
 let h=`<h3>分场景调参 · ${esc(selectedName)}</h3><p><b>${esc(fitText(l.reason||l.status))}</b></p>`;
 if(l.focus)h+=`<p>${esc(l.focus)}</p>`;
 h+='<div class="charts">'+(l.scenarios||[]).map(x=>{
  const m=x.metrics||{},active=x.id===selected;
  const source=x.source_run?`${x.current_run?'本轮实测':'历史轮次参考'}：${x.source_run}`:'本场景暂无可用实测';
  return `<section class="card"><h3>${esc(x.title||x.id)}${active?' · 当前选择':''}</h3><p class="${x.current_run?'hint':'note'}">${esc(source)}${!x.current_run&&x.source_run?'；不是本轮已经到达此处':''}</p><p>${esc(x.reason||x.status||'等待诊断')}</p>${m.samples!=null?`<p>有效样本 ${m.samples}；${fmt(m.seconds,2)} 秒；路线距离 ${fmt(m.start_m,2)}–${fmt(m.end_m,2)} 米。</p><p>横偏 RMSE ${fmt(m.lateral_rmse_m)} m · 峰值 ${fmt(m.peak_lateral_m)} m<br>航向 RMSE ${fmt(m.heading_rmse_deg,1)}° · 转向指令到限 ${m.steering_saturation_fraction==null?'—':fmt(m.steering_saturation_fraction*100,1)+'%'}</p>`:''}${!active&&['traffic','turn'].includes(x.id)?`<button data-fit-scenario="${x.id}">查看这一场景的建议</button>`:''}</section>`;
 }).join('')+'</div>';
 if(l.issues?.length)h+='<p class="note">'+l.issues.map(esc).join('<br>')+'</p>';
 if(s)h+=`<p>当前场景的单项候选：<b>${esc(s.label)} ${s.before} → ${s.after}</b>。${esc(s.basis||'')}</p><p class="hint">这是下一轮待验证的试验值，不是已验证最优参数；只应用当前选中的一项，速度保持。</p>`;
 else h+='<p class="note">当前场景没有可下发的数值候选；下方列出具体原因与下一步验证，不把无效改动当成建议。</p>';
 if(p)h+=`<p class="note">一键下发预览（以当前车载值为准）：<b>${esc(p.change.label)} ${p.change.before} → ${p.change.after}</b>；直线 ${p.values.straight_speed} / 弯道 ${p.values.turn_speed} m/s 保持。${p.transfer?'当前参数或版本与选用日志不同，迁移后仍需建立对照。':''}</p>`;
 else if(r.application)h+=`<p class="note">该轮建议已下发 ${esc(r.application.version)}，等待新一轮日志，不重复叠加。</p>`;
 else if(s)h+='<p class="note">候选已生成；连接车辆并刷新建议后显示一键下发预览。</p>';
 const e=l.experiment_state;
 if(e)h+=`<p><b>上次试验评估：</b>${esc(e.reason||e.status||'暂无')}</p>${e.compared_run?`<p class="hint">对照 ${esc(e.compared_run)}${e.previous_score!=null&&e.current_score!=null?`；同段评分 ${fmt(e.previous_score)} → ${fmt(e.current_score)}`:''}${e.relative_change!=null?`；变化 ${fmt(e.relative_change*100,1)}%`:''}。观测变化不等于参数因果作用。</p>`:''}`;
 if(l.comparisons?.length)h+='<details><summary>同一场景的共同距离对照</summary><table><tr><th>对照轮次</th><th>共同距离/m</th><th>前轮→本轮评分</th><th>变化</th><th>改变参数数</th></tr>'+l.comparisons.map(c=>`<tr><td>${esc(c.id)}</td><td>${fmt(c.start_m,1)}–${fmt(c.end_m,1)}</td><td>${fmt(c.old?.score)} → ${fmt(c.new?.score)}</td><td>${fmt(c.relative_change*100,1)}%</td><td>${c.changed_parameters?.length??'—'}${c.changed_parameters?.length!==1?'，不归因':''}${c.comparable_speed===false?'；速度条件不同':''}</td></tr>`).join('')+'</table></details>';
 if(l.sensitivity?.length)h+='<details><summary>参数能否改变当前指令：计算依据</summary><p class="hint">使用记录下来的状态检查参数对转向指令的影响；不是未来轨迹仿真，不把指令变化率当成完赛改善率。处于限幅时，增加倍率可能完全不改变输出。</p><table><tr><th>单项试值</th><th>平均指令变化/rad</th><th>指令发生变化的样本</th><th>基准指令复算MAE/rad</th><th>判断</th></tr>'+l.sensitivity.map(x=>`<tr><td>${esc(x.label||x.key)} ${x.before} → ${x.after}</td><td>${fmt(x.mean_command_delta_rad,4)}</td><td>${x.changed_fraction==null?'—':fmt(x.changed_fraction*100,1)+'%'}</td><td>${fmt(x.baseline_mae_rad,4)}</td><td>${x.eligible?'可列为试验':'不采用'}：${esc(x.reason||'')}</td></tr>`).join('')+'</table></details>';
 if(l.validation_plan?.length)h+='<p><b>下一步：</b></p><ol>'+l.validation_plan.map(x=>`<li>${esc(x)}</li>`).join('')+'</ol>';
 h+='<details><summary>本模型的计算边界</summary><p>弯道与红绿灯前出弯分别诊断，可手动选择本次要解决的问题。历史参考轮会明确标注来源，不代替本轮未到达路段的实测。停止段不混入寻迹参数比较；标记作废、碰撞或干预的轮次排除。</p><p>小样本允许提出明确假设的试验，但不会据此承诺改善。改变参数、指令限幅、历史波动和版本差异都会影响结论；真实效果仍由下一轮同路段日志验证。</p></details>';
 return h;
}

function gyroFitHTML(g){
 if(!g||typeof g!=='object')return '<p class="hint">本轮尚无陀螺仪闭环诊断；旧日志不能验证新增闭环的效果。</p>';
 const m=g.overall||{},pct=v=>Number.isFinite(v)?fmt(v*100,1)+'%':'—';
 const state=g.enabled===false?'本轮未启用':g.enabled===true?(m.valid_samples>0?'本轮已启用':'本轮已启用，暂无有效反馈'):'本轮启用状态未知';
 let h=`<p><b>陀螺仪反馈：</b>${esc(state)} · 运动段有效覆盖 ${pct(m.valid_fraction)} · 角速度残差 RMSE ${fmt(m.error_rmse_rad_s,3)} rad/s · 修正受限 ${pct(m.saturated_fraction)}</p>`;
 h+='<p class="hint">残差 = 参考角速度 − 滤波后陀螺仪角速度；它衡量转向响应，不能作为位置真值或完赛效果。</p>';
 h+=`<details><summary>陀螺仪分阶段数据与失效原因</summary><p>${esc(g.reason||m.reason||'等待可用数据。')}</p>`;
 if(m.motion_samples!=null||m.valid_samples!=null)h+=`<p>有效样本 ${esc(String(m.valid_samples??'—'))} / 运动样本 ${esc(String(m.motion_samples??'—'))}；有效连续片段合计 ${fmt(m.seconds,2)} 秒。${m.logged_samples!=null?'含陀螺仪字段 '+esc(String(m.logged_samples))+' 个样本。':''}</p>`;
 const phases=Object.entries(g.phases||{}).filter(([,value])=>value&&typeof value==='object');
 if(phases.length)h+='<table><tr><th>阶段</th><th>有效样本 / 覆盖率</th><th>残差RMSE/(rad/s)</th><th>平均残差/(rad/s)</th><th>附加指令RMSE/rad</th><th>修正受限</th><th>判断</th></tr>'+phases.map(([name,p])=>`<tr><td>${esc(name)}</td><td>${esc(String(p.valid_samples??'—'))} / ${pct(p.valid_fraction)}</td><td>${fmt(p.error_rmse_rad_s,3)}</td><td>${fmt(p.error_bias_rad_s,3)}</td><td>${fmt(p.correction_rmse_rad,4)}</td><td>${pct(p.saturated_fraction)}</td><td>${esc(p.reason||'暂无判断')}</td></tr>`).join('')+'</table>';
 const reasonNames={missing_log:'缺少陀螺仪字段',disabled:'闭环关闭',low_speed:'低于启用速度',source_stale:'IMU源时间戳过期',receive_stale:'接收消息超时',future_timestamp:'消息时间戳超前',unknown_imu_transform:'缺少IMU到车身的坐标变换',unknown_imu_frame:'IMU未提供坐标系',duplicate_or_out_of_order:'消息重复或乱序',nonfinite_rate:'角速度不是有限数值',nonfinite_or_inconsistent_residual:'残差字段无效或不一致',invalid_or_inactive:'反馈无效或未参与控制',no_message:'尚无消息'};
 const failures=Object.entries(m.invalid_reasons||{});
 if(failures.length)h+='<p>未参与闭环的运动样本：'+failures.map(([reason,count])=>`${esc(reasonNames[reason]||reason)} ${esc(String(count))}`).join('；')+'。</p>';
 h+=`<p class="hint">${esc(g.note||'只统计有可靠运动日志的片段；无效消息回退到原寻迹控制。')} 修正受限包含附加量、舵机端点或指令变化率限制，不等于实测舵机力矩饱和。</p></details>`;
 return h;
}

function parameterConsiderationHTML(l){
 const entries=Array.isArray(l.parameter_consideration)?l.parameter_consideration:
  Array.isArray(l.optimization?.parameter_consideration)?l.optimization.parameter_consideration:null;
 if(!entries)return '';
 const rows=entries.filter(x=>x&&typeof x==='object');
 const names={user_fixed:'按你的要求固定',manual_hardware:'硬件边界，手动调整',architecture_fixed:'控制模式，手动选择',inactive:'当前未生效',waiting_logs:'等待可重建日志',constrained:'受参数范围约束',output_insensitive:'当前输出不敏感',waiting_evidence:'等待单项对照证据',searched:'已参与综合搜索'};
 let h=`<details><summary>全部参数参与情况（${rows.length}项）</summary><p class="hint">逐项核对是否生效、是否有足够记录与可辨识的调整作用。综合比较后只选一个下一轮改动；固定或暂不调整的项目列明原因。</p>`;
 if(rows.length)h+='<table><tr><th>参数</th><th>本轮值</th><th>参与情况</th><th>依据 / 暂不调整原因</th></tr>'+rows.map(x=>{const spec=schema.find(s=>s.key===x.key);return `<tr><td>${esc(spec?.label||x.label||x.key||'—')}</td><td>${esc(String(x.value==null||typeof x.value==='number'&&!Number.isFinite(x.value)?'—':displayValue(spec,x.value)))}</td><td>${esc(names[x.status]||x.status||'未提供状态')}</td><td>${esc(x.reason||'暂无依据')}</td></tr>`}).join('')+'</table>';
 else h+='<p>本次结果未提供逐项参与记录。</p>';
 return h+'</details>';
}

function comprehensiveFitHTML(r){
 const l=r.local,o=l.optimization||{},hw=l.hardware||{},s=l.suggestion,p=r.apply_preview;
 const selected=p?.change||s,values=p?.values||r.base_values||{};
 let h='<section class="card"><h3>下一轮综合方案</h3>';
 if(r.vehicle_context?.same_release===false&&r.vehicle_context.next_launch_gyro_enabled===1)h+=`<p class="note">当前车端 ${esc(r.vehicle_context.next_launch_version||'新版本')} 已配置开启陀螺仪内环，下一轮启动使用。下方统计来自所选旧轮次，尚未包含这次改动的实测结果。</p>`;
 h+='<p class="hint">综合比较全部生效维度及各路段表现，再选择一项下一轮待验证的改动。各参数的搜索结果与保留原因列在下方。</p>';
 if(selected){
  h+=`<p><b>${esc(selected.label||selected.key)} ${esc(String(selected.before))} → ${esc(String(selected.after))}</b></p>`;
  h+=`<p>直线 <b>${esc(String(values.straight_speed??'—'))}</b> / 弯道 <b>${esc(String(values.turn_speed??'—'))}</b> m/s 保持；本轮只改这一项。</p>`;
  h+=`<p>${esc(o.selected_basis||s?.basis||l.reason||'候选待下一轮实测验证。')}</p>`;
  if(p)h+='<p class="hint">已核对当前车载参数，可点击下方“一键应用下一轮方案”。跑完后自动用新日志评估。</p>';
  else if(r.application)h+=`<p class="note">本轮建议已应用为 ${esc(r.application.version)}，等待新一轮日志验证。</p>`;
  else if(r.vehicle_context?.known&&r.vehicle_context.same_release===false)h+='<p class="note">这是旧控制版本的日志建议。车端已换版本，请先用当前参数跑一轮，新日志归档后再生成可一键应用的方案。</p>';
  else h+='<p class="note">方案已算出，暂不能下发：请连接车辆并刷新核对当前参数、路线及版本。</p>';
 }else{
  h+=`<p><b>${esc(l.reason||'当前没有可下发的数值调整。')}</b></p>`;
  if(o.trial_note)h+=`<p>${esc(o.trial_note)}</p>`;
 }
 if(selected&&o.trial_note)h+=`<p><b>上一轮反馈：</b>${esc(o.trial_note)}</p>`;
 const phaseNames=Array.isArray(o.phase_names)?o.phase_names:[];
 h+=`<p class="hint">${o.context_runs!=null?`可比实测 ${esc(String(o.context_runs))} 轮 · `:''}${o.evaluated_candidates!=null?`计算 ${esc(String(o.evaluated_candidates))} 个候选 · `:''}${phaseNames.length?'综合检查 '+phaseNames.map(esc).join('、'):''}</p>`;
 h+=`<p class="hint">${esc(o.precision_note||'细化步长需同时超过指令分辨率和数据噪声；小数位更多不代表实际精度更高。')} 候选仍需实测验证，不能保证一次达到最优或完赛。</p></section>`;
 if(hw.right_pwm!=null||hw.note){
  h+='<p class="note"><b>右转当前能力：</b>';
  if(hw.right_pwm!=null)h+=`端点 ${esc(String(hw.right_pwm))} PWM`;
  if(hw.right_scale!=null)h+=`，倍率 ${esc(String(hw.right_scale))}`;
  if(hw.right_limit_rad!=null)h+=`，指令上限 ${fmt(hw.right_limit_rad,4)} rad`;
  if(hw.saturated_fraction!=null)h+=`，到限样本 ${fmt(hw.saturated_fraction*100,1)}%`;
  h+=`。${esc(hw.note||'倍率影响未限幅的指令，不能突破最终输出端点。')}</p>`;
 }
 h+=gyroFitHTML(l.gyro);
 h+=parameterConsiderationHTML(l);
 if(l.issues?.length)h+='<details><summary>需要关注的控制问题</summary><p>'+l.issues.map(esc).join('<br>')+'</p></details>';
 if(o.ranking?.length){
  h+=`<details><summary>候选比较与细化依据（${o.ranking.length}项）</summary><p>${esc(o.objective_note||'比较各路段的指令作用和历史证据；排序分不是预测完赛率。')}</p>`;
  if(Array.isArray(o.parameters_considered))h+=`<p>参与搜索：${o.parameters_considered.map(k=>esc(schema.find(x=>x.key===k)?.label||k)).join('、')}。</p>`;
  else if(o.parameters_considered!=null)h+=`<p>参与搜索参数数：${esc(String(o.parameters_considered))}。</p>`;
  h+='<table><tr><th>候选单项</th><th>排序分</th><th>指令作用/rad</th><th>PWM作用</th><th>依据</th></tr>'+o.ranking.map(x=>`<tr><td>${esc(x.label||x.key)} ${esc(String(x.before))} → ${esc(String(x.after))}</td><td>${fmt(x.rank_score,4)}</td><td>${fmt(x.command_effect_rad,4)}</td><td>${fmt(x.pwm_effect,2)}</td><td>${esc(x.reason||'')}${x.phase_scores?.length?'<br>'+x.phase_scores.map(v=>`${esc(v.phase)}：${fmt(v.score,4)}${v.delta!=null?'（变化 '+fmt(v.delta,4)+'）':''}`).join('<br>'):''}</td></tr>`).join('')+'</table></details>';
 }
 h+='<details><summary>各路段诊断与指令敏感度</summary>'+scenarioFitHTML(r)+'</details>';
 return h;
}
