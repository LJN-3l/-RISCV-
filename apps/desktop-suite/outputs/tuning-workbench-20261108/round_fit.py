"""Auditable between-run local response model. Never deploys or edits raw logs.

This models observed closed-loop performance, not hidden servo torque or true
position. A single trace cannot identify the effect of every tuning parameter.
"""
from pathlib import Path
from collections import Counter
import hashlib,json,math,time
import numpy as np
from tuning_schema import SCHEMA,validate

MODEL_VERSION='round-local-ridge-v1'
FIT_KEYS=('lookahead','prediction_s','heading_gain','lateral_p_gain','heading_p_gain',
          'steering_right_scale','steering_left_scale','steering_rate','speed_kp','speed_ki','gyro_kp',
          'gyro_filter_tau','gyro_max_correction','speed_lookahead_gain','acceleration','deceleration',
          'forward_pwm','forward_min','startup_pwm','startup_boost_s')
SCALES=dict(lookahead=.05,prediction_s=.02,heading_gain=.03,lateral_p_gain=.1,heading_p_gain=.1,
            steering_right_scale=.05,steering_left_scale=.05,steering_rate=.1,speed_kp=2.,speed_ki=.2,gyro_kp=.02,
            gyro_filter_tau=.01,gyro_max_correction=.005,speed_lookahead_gain=.01,
            acceleration=.02,deceleration=.02,forward_pwm=1.,forward_min=1.,startup_pwm=1.,startup_boost_s=.01)
SPECS={x['key']:x for x in SCHEMA}
POLICY=dict(history_limit=40,minimum_runs=8,runs_per_variable=3,maximum_variables=4,
            max_condition=30.,ridge=.01,bootstrap_draws=300,seed=20261115,
            validation_min_improvement=.10,slope_sign_probability=.90,
            maximum_step_fraction=.05,velocity_changed=False,
            metric_scales=dict(lateral_m=.15,heading_rad=.25,speed_mps=.30),
            metric_weights=dict(lateral=1.,heading=.5,speed=.25))

def finite(*values):
    return all(isinstance(v,(int,float)) and not isinstance(v,bool) and math.isfinite(v) for v in values)

def sample_metrics(report):
    """Time-weight consecutive tracking intervals only; retain every rejection count."""
    groups={k:[] for k in ('all','straight','left','right')};rejected=Counter();total=0
    route=report.get('route',[]);records=report.get('records',[])
    for a,b in zip(records,records[1:]):
        total+=1
        if not a.get('driving') or not b.get('driving'):rejected['not_tracking']+=1;continue
        if a.get('parameter_hash')!=b.get('parameter_hash'):rejected['parameter_change']+=1;continue
        if a.get('speed_source')!=b.get('speed_source'):rejected['feedback_source_change']+=1;continue
        vals=[a.get(k) for k in ('t','speed','target','lateral','heading_error_deg')]+[b.get(k) for k in ('t','speed','target','lateral','heading_error_deg')]
        if not finite(*vals):rejected['missing_or_nonfinite']+=1;continue
        dt=b['t']-a['t']
        if not .01<=dt<=.5:rejected['time_gap']+=1;continue
        idx=a.get('index')
        if not isinstance(idx,int) or not 0<=idx<len(route):rejected['invalid_route_index']+=1;continue
        curvature=route[idx][4];kind='straight' if abs(curvature)<.08 else ('left' if curvature>0 else 'right')
        # Trapezoidal error energy; abnormal large errors are NOT trimmed away.
        e=np.array([[a['lateral'],math.radians(a['heading_error_deg']),a['target']-a['speed']],
                    [b['lateral'],math.radians(b['heading_error_deg']),b['target']-b['speed']]])
        item=(dt,np.mean(e*e,axis=0),(a['target']+b['target'])/2,(a['speed']+b['speed'])/2,
              a.get('steering'),a.get('odom_yaw_rate'),a.get('reference_yaw_rate'))
        groups['all'].append(item);groups[kind].append(item)
    def summarize(items):
        if not items:return None
        w=np.array([x[0] for x in items]);mse=np.average(np.array([x[1] for x in items]),axis=0,weights=w)
        target=float(np.average([x[2] for x in items],weights=w));speed=float(np.average([x[3] for x in items],weights=w))
        score=float(np.sum(mse/np.array([.15,.25,.30])**2*np.array([1,.5,.25])))
        return dict(intervals=len(items),seconds=float(w.sum()),lateral_rmse_m=float(math.sqrt(mse[0])),
            heading_rmse_deg=float(math.degrees(math.sqrt(mse[1]))),speed_rmse_mps=float(math.sqrt(mse[2])),
            mean_target_mps=target,mean_feedback_mps=speed,score=score)
    coverage=max((r.get('index',0) for r in records if isinstance(r.get('index'),int)),default=0)/max(1,len(route)-1)
    return dict(segments={k:summarize(v) for k,v in groups.items()},coverage_fraction=min(1.,coverage),
        raw_intervals=total,rejected_intervals=dict(rejected),rejection_policy='Exclude nontracking/gaps/invalid fields; no error-magnitude trimming')

def run_quality(r,m):
    reasons=[]
    if r.get('annotation',{}).get('validity') in ('invalid','contact','intervention'):reasons.append('marked_invalid_contact_or_intervention')
    if r.get('outcome')!='finished':reasons.append('not_finished')
    if r.get('parameter_changes') or len(r.get('parameters',[]))!=1:reasons.append('parameters_changed_or_missing')
    if not r.get('release'):reasons.append('unknown_controller_release')
    if not r.get('map_hash') or not r.get('route_hash'):reasons.append('unknown_map_or_route')
    if r.get('_manual_turn_enabled'):reasons.append('manual_turn_compensation_active')
    if not m['segments']['all'] or m['segments']['all']['seconds']<8:reasons.append('less_than_8s_tracking')
    if m['coverage_fraction']<.90:reasons.append('route_coverage_below_90pct')
    if r.get('invalid_rows',0):reasons.append('malformed_log_rows')
    return reasons

def values(r):return r.get('parameters',[{}])[-1].get('values',{}) if r.get('parameters') else {}

def active_keys(parameters):
    active=set(FIT_KEYS)
    if parameters.get('tracking_method')!='pid':active-={'lateral_p_gain','heading_p_gain'}
    else:active-={'prediction_s','heading_gain'}
    if parameters.get('tracking_method')=='pure_pursuit':active-={'prediction_s','heading_gain'}
    if parameters.get('tracking_method')=='rpp':active-={'heading_gain'}
    if not parameters.get('gyro_enabled',0):active-={'gyro_kp','gyro_filter_tau','gyro_max_correction'}
    return active

def compatible(r,base):
    reasons=[]
    for key in ('route_hash','map_hash','release'):
        if r.get(key)!=base.get(key):reasons.append('different_'+key)
    p,q=values(r),values(base)
    for key in set(p)|set(q):
        if key not in active_keys(q) and p.get(key)!=q.get(key):reasons.append('changed_fixed_parameter:'+key)
    src=lambda x:sorted(set(v.get('speed_source','unknown') for v in x.get('records',[]) if v.get('driving')))
    if src(r)!=src(base):reasons.append('different_feedback_source')
    return reasons

def ridge_fit(X,y,lam=.01):
    A=np.column_stack([np.ones(len(X)),X]);pen=np.eye(A.shape[1])*lam;pen[0,0]=0
    return np.linalg.solve(A.T@A+pen,A.T@y)

def fit_response(X,y):
    X=np.asarray(X,float);y=np.asarray(y,float);n,p=X.shape
    if n<max(POLICY['minimum_runs'],POLICY['runs_per_variable']*p):return dict(identified=False,reason='too_few_comparable_runs',n=n,p=p)
    Z=X-X.mean(axis=0);singular=np.linalg.svd(Z,compute_uv=False)
    rank=int(np.linalg.matrix_rank(Z));condition=float(singular[0]/singular[-1]) if len(singular) and singular[-1]>1e-12 else None
    if rank<p or condition is None or condition>POLICY['max_condition']:
        return dict(identified=False,reason='parameters_changed_together_or_poor_excitation',rank=rank,condition=condition,n=n,p=p)
    coef=ridge_fit(X,y);pred=[];null=[]
    for i in range(n):
        mask=np.arange(n)!=i
        pred.append(float(np.r_[1,X[i]]@ridge_fit(X[mask],y[mask])))
        null.append(float(np.mean(y[mask])))
    mae=float(np.mean(abs(y-pred)));baseline=float(np.mean(abs(y-null)))
    improvement=1-mae/baseline if baseline>1e-9 else None
    rng=np.random.default_rng(POLICY['seed']);boot=[]
    for _ in range(POLICY['bootstrap_draws']):
        ids=rng.integers(0,n,n)
        if np.linalg.matrix_rank(X[ids]-X[ids].mean(axis=0))<p:continue
        boot.append(ridge_fit(X[ids],y[ids]))
    boot=np.asarray(boot)
    if len(boot)<100:return dict(identified=False,reason='bootstrap_insufficient_independent_variation',n=n,p=p)
    lower,upper=np.percentile(boot[:,1:],[5,95],axis=0)
    probability=np.maximum(np.mean(boot[:,1:]>0,axis=0),np.mean(boot[:,1:]<0,axis=0))
    return dict(identified=True,n=n,p=p,coefficients=coef.tolist(),condition=condition,
        loo_mae=mae,loo_baseline_mae=baseline,loo_improvement=improvement,
        loo_predictions=pred,observed_scores=y.tolist(),slope_interval90=np.array([lower,upper]).T.tolist(),
        slope_sign_probability=probability.tolist(),bootstrap_runs=len(boot),
        predictive=improvement is not None and improvement>=POLICY['validation_min_improvement'],
        validation='Leave-one-run-out; no sample-wise random split; bootstrap resamples entire runs')

def experiment(base_values,latest_ok):
    if not latest_ok:return dict(status='baseline_needed',instruction='先用当前生效参数完整跑一轮；保留速度，完成后自动更新模型。短日志仍显示诊断，不拿截短误差冒充改善。',candidates=[])
    key='lateral_p_gain' if base_values.get('tracking_method')=='pid' else 'lookahead'
    delta=min(SCALES[key],max(.01,abs(base_values[key])*.03))
    candidates=[]
    for sign,label in [(-1,'B−'),(1,'B+')]:
        value=round(base_values[key]+sign*delta,3)
        candidate=dict(base_values,**{key:value})
        try:validate(candidate)
        except ValueError:continue
        candidates.append(dict(label=label,key=key,before=base_values[key],after=value))
    return dict(status='controlled_experiment',instruction='建议顺序 A→B−→A→B+，A为本轮基准。只改这一项，速度及其他参数不变；这些是辨识试验，不是已证明更好的参数。',candidates=candidates)

def recommend(base,history):
    current=values(base);latest_metrics=sample_metrics(base);latest_reasons=run_quality(base,latest_metrics)
    accepted=[];excluded=[];all_rows=sorted([r for r in history if r['id']<=base['id']],key=lambda x:x['id'])
    for r in all_rows:
        metrics=sample_metrics(r);reasons=run_quality(r,metrics)+compatible(r,base)
        if reasons:excluded.append(dict(id=r['id'],reasons=reasons))
        else:accepted.append((r,metrics))
    old=accepted[:-POLICY['history_limit']];accepted=accepted[-POLICY['history_limit']:]
    excluded.extend(dict(id=r['id'],reasons=['outside_rolling_window']) for r,_ in old)
    out=dict(schema=1,model_version=MODEL_VERSION,created=time.time(),base_run=base['id'],base_values=current,
        base_release=base.get('release'),base_route=base.get('route_hash'),latest_metrics=latest_metrics,
        latest_quality_reasons=latest_reasons,policy=POLICY,status='insufficient_evidence',suggestions=[],
        samples=[dict(id=r['id'],score=m['segments']['all']['score'],values=values(r),
                      raw_sha256=r.get('raw_sha256'),annotation=r.get('annotation'),seconds=m['segments']['all']['seconds']) for r,m in accepted],
        excluded=excluded,assumption='按用户约定：未标注轮次暂按无接触/无干预处理；不是人工确认。已标注接触、干预、作废的轮次排除。',
        limitations=['拟合日志中的闭环误差，不是真实位置或舵机力矩模型。','系数为局部观测关联，非因果证明；新路线/版本须重新积累。',
                    '速度、制动、定位逻辑、舵机PWM端点不自动改变。','不会从单轮误差方向直接推断该增加或降低右转倍率。'])
    out['experiment']=experiment(current,not latest_reasons)
    if latest_reasons:out['reason']='上一轮不满足完整对照条件，只输出分段诊断。';return out
    active=active_keys(current)
    varying=[k for k in FIT_KEYS if k in active and len({values(r).get(k) for r,_ in accepted})>1]
    if not varying or len(varying)>POLICY['maximum_variables']:
        out['reason']='没有独立参数变化，或同时变化的参数太多，无法可靠辨识。';return out
    X=np.array([[(values(r)[k]-current[k])/SCALES[k] for k in varying] for r,_ in accepted]);y=np.array([m['segments']['all']['score'] for _,m in accepted])
    fit=fit_response(X,y);out['fit']=dict(fit,keys=varying,normalization_steps=[SCALES[k] for k in varying])
    if not fit['identified'] or not fit.get('predictive'):
        out['reason']='样本数量、参数独立性或留一轮验证未达标；暂不输出确定增减方向。';return out
    for j,k in enumerate(varying):
        lo,hi=fit['slope_interval90'][j];slope=fit['coefficients'][j+1]
        if lo<=0<=hi or fit['slope_sign_probability'][j]<POLICY['slope_sign_probability']:continue
        step=min(SCALES[k],max(SPECS[k].get('step',.01),abs(current[k])*.05))
        target=current[k]-math.copysign(step,slope)
        observed=[values(r)[k] for r,_ in accepted];target=float(np.clip(target,min(observed),max(observed)))
        target=round(target,3)
        if target==current[k]:continue
        delta=np.zeros(len(varying));delta[j]=(target-current[k])/SCALES[k]
        # Do not infer a combination never locally supported by the experiments.
        if np.min(np.linalg.norm(X-delta,axis=1))>1.5:continue
        candidate=dict(current,**{k:target})
        try:validate(candidate)
        except ValueError:continue
        improvement=-slope*delta[j]
        if improvement<=2*fit['loo_mae']:continue
        out['suggestions'].append(dict(key=k,label=SPECS[k]['label'],before=current[k],after=target,
            predicted_score_reduction=improvement,slope_90=[lo,hi],sign_probability=fit['slope_sign_probability'][j],
            evidence='同条件轮次局部回归；留一轮预测误差与整轮bootstrap通过；仍需下一轮验证'))
    out['suggestions']=sorted(out['suggestions'],key=lambda x:-x['predicted_score_reduction'])[:1]
    if out['suggestions']:out.update(status='candidate',reason='给出一个有对照证据的下一轮候选；不会自动下发。')
    else:out.update(status='no_supported_step',reason='拟合有预测能力，但当前点附近没有超过模型不确定性的可靠单项改动。')
    return out

def build(data,run_id=None,focus='auto'):
    data=Path(data);files=sorted((data/'runs').glob('*/report.json'))
    if not files:raise ValueError('暂无归档日志')
    if run_id is None:run_id=files[-1].parent.name
    selected=next((f for f in files if f.parent.name==run_id),None)
    if selected is None:raise ValueError('未找到目标轮次')
    history=[];audit=[]
    for f in files:
        if f.parent.name>run_id:continue
        r=json.loads(f.read_text(encoding='utf-8'));raw=f.parent/'control.jsonl'
        raw_blob=raw.read_bytes() if raw.exists() else None
        raw_hash=hashlib.sha256(raw_blob).hexdigest() if raw_blob is not None else None
        if raw_hash!=r.get('raw_sha256') or raw_hash is None:
            if f==selected:raise ValueError('原始日志与报告校验不一致，请重新归档此轮')
            audit.append(dict(id=f.parent.name,reasons=['raw_log_hash_mismatch']));continue
        manifest=f.parent/'manifest.json'
        if manifest.exists():
            r['_controller_config']=json.loads(manifest.read_text(encoding='utf-8')).get('config',{})
        # Fixed-stop locations can change while the geometric route SHA stays
        # identical. Keep those experiments separate from tuning effects.
        diagnostics = {}
        for line in raw_blob.splitlines():
            try:record=json.loads(line)
            except ValueError:continue
            settings=(record.get('fixed_stops') or {}).get('settings') if isinstance(record,dict) else None
            if settings:r['_mission_settings']=settings
            if isinstance(record,dict) and record.get('monotonic_stamp') is not None:
                tr=record.get('tracking') or {}
                if (tr.get('turn_compensation') or {}).get('manual_enabled'):r['_manual_turn_enabled']=True
                if tr.get('tracking_input') or record.get('gyro') or tr.get('gyro'):
                    diagnostics[record['monotonic_stamp']]=(tr.get('tracking_input'),record.get('gyro') or tr.get('gyro'))
        if diagnostics:
            from analysis import analyze
            fresh=analyze(f.parent)
            r['records']=fresh['records']
        history.append(r)
    base=next(r for r in history if r['id']==run_id);result=recommend(base,history);result['excluded']+=audit
    if base.get('_manual_turn_enabled') or any(values(base).get('turn_'+side+'_enabled',0) for side in ('left','right')):
        result['suggestions']=[]
        result['reason']='已启用定点转向倍率，原全局倍率拟合不适用；请按左右大弯区间进行实测对比。'
        result['experiment']=dict(status='manual_zone_comparison',instruction=result['reason'],candidates=[])
        result['local']=dict(mode='manual_zone_comparison',reason=result['reason'],suggestion=None,comparisons=[])
    elif focus=='auto':
        from comprehensive_fit import suggest
        result['local']=suggest(base,history)
    else:
        from scenario_fit import suggest
        result['local']=suggest(base,history,focus)
    result['focus']=focus
    result['base_package']=base.get('source')
    result['base_map']=base.get('map_hash')
    result['model_version']='round-comprehensive-controls-v7'
    if result['local'].get('mode') in ('scenario_search','comprehensive_search'):
        result['experiment']['instruction']='完整回归证据不足不妨碍小步试验；以上方综合方案为主，一次应用一项。'
    result['input_fingerprint']=hashlib.sha256(json.dumps([(r['id'],r['raw_sha256'],r.get('annotation')) for r in history],sort_keys=True).encode()).hexdigest()
    return result

def save(data,result):
    folder=Path(data)/'recommendations';folder.mkdir(exist_ok=True)
    f=folder/(result['base_run']+'.json');tmp=f.with_suffix('.tmp-'+str(time.time_ns()))
    tmp.write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8');tmp.replace(f)
    return f

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser();p.add_argument('--data',type=Path,default=Path(__file__).parent/'data');p.add_argument('--run');a=p.parse_args()
    r=build(a.data,a.run);print(save(a.data,r));print(r['reason'])
