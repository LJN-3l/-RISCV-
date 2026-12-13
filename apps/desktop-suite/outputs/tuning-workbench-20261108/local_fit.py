"""Partial-run coordinate search on a common route-distance window.

Exploration is explicitly not a fitted optimum. No simulated trajectory,
hidden intervention cut-off, or error-amplitude trimming is used.
"""
import math
import numpy as np
from tuning_schema import SCHEMA,validate
SPECS={s['key']:s for s in SCHEMA}

def parameters(r):return r.get('parameters',[{}])[-1].get('values',{}) if r.get('parameters') else {}

def quality(r):
    if r.get('annotation',{}).get('validity') in ('invalid','contact','intervention'):return 'marked_invalid_contact_or_intervention'
    if r.get('parameter_changes') or len(r.get('parameters',[]))!=1:return 'parameters_changed_or_missing'
    if not r.get('release') or not r.get('route_hash') or not r.get('map_hash'):return 'unknown_context'
    return None

def turn_windows(r):
    path=np.asarray(r.get('route',[]),float)
    if path.ndim!=2 or len(path)<2 or path.shape[1]<5:return []
    s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(path[:,:2],axis=0),axis=1))]
    kinds=np.where(abs(path[:,4])<.08,0,np.sign(path[:,4])).astype(int)
    edges=np.r_[0,np.flatnonzero(np.diff(kinds))+1,len(path)]
    result=[]
    for a,b in zip(edges[:-1],edges[1:]):
        if kinds[a]==0 or s[b-1]-s[a]<.6:continue
        rows=[]
        for row in r.get('records',[]):
            i=row.get('index')
            if not row.get('driving') or not isinstance(i,int) or not a<=i<b:continue
            vals=[row.get(k) for k in ('t','lateral','heading_error_deg','speed','target','steering')]
            if not all(isinstance(v,(int,float)) and math.isfinite(v) for v in vals):continue
            rows.append(dict(row,s=float(s[i]),curvature=float(path[i,4])))
        if len(rows)<5:continue
        # The model describes only a continuous visited fragment of this turn.
        blocks=[];current=[]
        for row in rows:
            if current and (row['t']-current[-1]['t']>.6 or row['s']<current[-1]['s']-.025):
                blocks.append(current);current=[]
            current.append(row)
        blocks.append(current)
        for rows in blocks:
            if len(rows)<5 or rows[-1]['t']-rows[0]['t']<.7 or rows[-1]['s']-rows[0]['s']<.6:continue
            lat=np.array([x['lateral'] for x in rows]);heading=np.array([x['heading_error_deg'] for x in rows])
            result.append(dict(start_index=int(a),end_index=int(b-1),direction='left' if kinds[a]>0 else 'right',
                side=int(kinds[a]),rows=rows,start_m=rows[0]['s'],end_m=rows[-1]['s'],
                lateral_rmse_m=float(np.sqrt(np.mean(lat**2))),max_lateral_m=float(max(abs(lat))),
                mean_signed_lateral_m=float(np.mean(lat)),heading_min_deg=float(min(heading)),heading_max_deg=float(max(heading))))
    return result

def samples_on_grid(window,x):
    rows=window['rows'];s=np.array([r['s'] for r in rows]);unique=np.unique(s)
    if len(unique)<5 or x[0]<unique[0]-1e-8 or x[-1]>unique[-1]+1e-8:return None
    # No extrapolation or interpolation across long unobserved stretches.
    i=np.clip(np.searchsorted(unique,x,side='right')-1,0,len(unique)-2)
    if np.max(unique[i+1]-unique[i])>.6:return None
    arrays=[]
    for key in ('lateral','heading_error_deg','speed','target'):
        y=np.array([np.mean([r[key] for r in rows if r['s']==v]) for v in unique])
        arrays.append(np.interp(x,unique,y))
    lat,heading,speed,target=arrays
    losses=(lat/.15)**2+.5*(np.radians(heading)/.25)**2+.25*((target-speed)/.30)**2
    return dict(score=float(np.mean(losses)),lateral_rmse_m=float(np.sqrt(np.mean(lat*lat))),
        mean_speed=float(np.mean(speed)),mean_target=float(np.mean(target)),losses=losses.tolist())

def compare_windows(old,new):
    lo=max(old['start_m'],new['start_m']);hi=min(old['end_m'],new['end_m'])
    if hi-lo<.6:return None
    x=np.arange(math.ceil(lo/.1)*.1,hi+.000001,.1)
    if len(x)<6:return None
    a=samples_on_grid(old,x);b=samples_on_grid(new,x)
    if a is None or b is None:return None
    return dict(start_m=float(x[0]),end_m=float(x[-1]),bins=len(x),old=a,new=b,
        relative_change=float((b['score']-a['score'])/max(a['score'],1e-9)),
        recent_reached_less=new['end_m']<old['end_m']-.4,
        comparable_speed=abs(a['mean_speed']-b['mean_speed'])<=max(.2,.15*abs(a['mean_speed'])) and
            abs(a['mean_target']-b['mean_target'])<=.2)

def bounded_change(values,key,direction,fraction=.03):
    before=values[key];spec=SPECS[key];step=max(.001,abs(before)*fraction)
    after=before+direction*step
    after=max(spec['min'],after)
    if spec.get('max') is not None:after=min(spec['max'],after)
    after=round(after,3)
    if before==after:return None
    try:validate(dict(values,**{key:after}))
    except ValueError:return None
    return dict(key=key,label=spec['label'],before=before,after=after,
        change_fraction=float((after-before)/before) if before else None,delta=after-before)

def suggest(base,history):
    out=dict(mode='local_coordinate_search',status='insufficient_local_data',suggestion=None,
        comparisons=[],excluded=[],policy='Same turn and common 0.1m route-distance bins; unfinished runs allowed; speed unchanged',
        confidence='exploratory',predicted_improvement=None)
    error=quality(base)
    if error:out['reason']=error;return out
    windows=turn_windows(base)
    if not windows:out['reason']='需要至少5个有效转弯样本，连续覆盖0.6米和0.7秒；不要求完赛。';return out
    w=max(windows,key=lambda x:x['lateral_rmse_m']);p=parameters(base)
    out['window']={k:v for k,v in w.items() if k!='rows'}
    side=w['side'];rows=w['rows'];lat=np.array([r['lateral']*side for r in rows]);hd=np.array([r['heading_error_deg']*side for r in rows])
    opposite=sum(r['steering']*side<-.02 for r in rows);peak=int(np.argmax(hd))
    overshoot=float(np.mean(lat))>.05 and float(max(hd))>3
    understeer=float(np.mean(lat))<-.05 and float(np.median(hd))<-3
    # NumPy comparison returns np.bool_ on the heading-reversal branch.
    # Public model fields must remain native JSON scalars, including False.
    oscillation=bool(overshoot and (opposite>0 or (peak<len(hd)-1 and min(hd[peak:])<-3)))
    out['diagnosis']=dict(inward_offset=overshoot,outward_lag=understeer,correction_oscillation=oscillation,
        opposite_steering_samples=opposite,samples=len(rows),mean_inward_offset_m=float(np.mean(lat)),
        note='符号均已按弯向归一：正横偏为弯内侧；正航向为比参考多转。此判断依赖日志定位，不证明机械原因。')
    # A single changed parameter on the same segment supplies a finite-difference
    # direction. If several parameters changed, show data but do not attribute it.
    for r in sorted([r for r in history if r['id']<base['id']],key=lambda r:r['id'],reverse=True):
        reason=quality(r)
        if reason:out['excluded'].append(dict(id=r['id'],reason=reason));continue
        if any(r.get(k)!=base.get(k) for k in ('route_hash','map_hash','release')):continue
        matches=[x for x in turn_windows(r) if x['start_index']==w['start_index'] and x['end_index']==w['end_index']]
        if not matches:continue
        paired=[compare_windows(x,w) for x in matches];paired=[x for x in paired if x]
        if not paired:continue
        pair=max(paired,key=lambda x:x['bins']);q=parameters(r);changed=sorted(k for k in set(p)|set(q) if p.get(k)!=q.get(k))
        old_sources={x.get('speed_source') for z in matches for x in z['rows']}
        new_sources={x.get('speed_source') for x in rows}
        pair['comparable_feedback']=len(old_sources)==1 and old_sources==new_sources and None not in old_sources
        pair.update(id=r['id'],changed_parameters=changed);out['comparisons'].append(pair)
        allowed={'lookahead','heading_gain','lateral_p_gain','heading_p_gain','steering_left_scale','steering_right_scale','prediction_s','steering_rate'}
        if len(changed)!=1 or changed[0] not in allowed or not pair['comparable_speed'] or not pair['comparable_feedback']:continue
        key=changed[0]
        if p['tracking_method']=='pid' and key in ('heading_gain','prediction_s'):continue
        if p['tracking_method']!='pid' and key in ('lateral_p_gain','heading_p_gain'):continue
        if p['tracking_method']=='pure_pursuit' and key in ('heading_gain','prediction_s'):continue
        if abs(p[key]-q[key])<1e-9:continue
        pair['finite_difference_slope']=(pair['new']['score']-pair['old']['score'])/(p[key]-q[key])
        change=pair['relative_change']
        if change>.10:
            # Revert towards the prior value, bounded to 5%; partial rollback
            # avoids unexpectedly large jumps after manual experiments.
            step=min(abs(p[key]-q[key]),max(.001,abs(p[key])*.05))
            s=bounded_change(p,key,math.copysign(1,q[key]-p[key]),step/max(abs(p[key]),.001))
            basis='同一段评分升高超过10%；向上一版回退一步。结束更早本身不证明参数变差。'
        elif change<-.10:
            s=bounded_change(p,key,math.copysign(1,p[key]-q[key]),.02)
            basis='同一段评分下降超过10%；沿已改善方向再试2%，仍需下一轮验证。'
        else:
            out.update(status='hold',reason='同一段单项对照评分变化不足10%，暂保持参数再观察，不强行继续加步。')
            return out
        if s:
            out.update(status='local_candidate',confidence='single_pair_observation',suggestion=dict(s,basis=basis),
                reason='已有单项参数对照，采用局部有限差分/坐标搜索；不要求完整完赛。')
            return out
    # First-step heuristic uses observed signed errors, NOT an invented Jacobian.
    if w['lateral_rmse_m']<.06 and max(abs(hd))<5:
        out.update(status='hold',reason='已覆盖片段误差较小，暂保持；不强行改参。');return out
    key=('steering_left_scale' if side>0 else 'steering_right_scale')
    if oscillation:
        key='heading_p_gain' if p.get('tracking_method')=='pid' else 'lookahead'
        direction=-1 if key=='heading_p_gain' else 1
        basis='弯内偏移并出现反向纠偏：先试小幅增强阻尼/平滑，观察摆动是否减轻；不是已拟合出的最优值。'
    elif overshoot:
        direction=-1;basis='持续偏向弯内且航向多转：先把该侧倍率减小3%做单项试验。'
    elif understeer:
        direction=1;basis='持续偏向弯外且航向落后：先把该侧倍率增加3%做单项试验；指令饱和时可能无效。'
    else:
        key='lookahead' if p.get('tracking_method')!='pid' else 'lateral_p_gain';direction=1
        basis='误差符号不足以确认转向不足或过度：进行单项小步探索，比较相同路段；不宣称确定改善。'
    s=bounded_change(p,key,direction)
    if s is None:out.update(status='hold',reason='该方向已到现有参数边界，不能用此参数继续探索。');return out
    out.update(status='exploration_candidate',suggestion=dict(s,basis=basis),
        reason='局部片段足够诊断；先给3%单项探索候选，下一轮同段比较后决定继续、回退或减小步长。')
    return out
