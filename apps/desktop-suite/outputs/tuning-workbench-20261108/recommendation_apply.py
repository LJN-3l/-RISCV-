"""Prepare a single-parameter patch against the current next-launch settings."""
from tuning_schema import validate,extract,digest
from local_fit import bounded_change

def preview(result,info,host):
    s=result.get('local',{}).get('suggestion')
    if not s or not info or 'request_stamp' not in info or not info.get('hook_installed'):return None
    tuning=info.get('tuning') or {}
    if tuning.get('error'):raise ValueError('车载参数请求有错误，请先读取并核对参数')
    current=validate(tuning.get('effective_values') or tuning.get('values') or extract(info['config']))
    if current['tracking_method']!=result['base_values']['tracking_method']:return None
    key=s['key']
    # Absolute experimental steps must not grow on a different current value.
    # A scenario hypothesis describes the recorded settings, not an arbitrary
    # new controller/route; require that baseline before one-click deployment.
    if result.get('local',{}).get('mode') in ('scenario_search','comprehensive_search'):
        same_assets=(info.get('route_hash') is not None and info.get('route_hash')==result.get('base_route')
                     and info.get('map_hash')==result.get('base_map'))
        if info['release']!=result['base_release'] or (info['package']!=result.get('base_package') and not same_assets):return None
        if any(current.get(k)!=v for k,v in result['base_values'].items()):return None
    fraction=abs(s['delta'])/max(abs(current[key]),.001) if s.get('step_mode')=='absolute' else abs(s['change_fraction']) if s.get('change_fraction') is not None else abs(s['delta'])/max(abs(current[key]),.001)
    if s.get('step_mode')=='exact':
        # Carry the reviewed numeric value through verbatim. Re-rounding here
        # can turn a 0.0005 experiment into a different vehicle request.
        after=s['after']
        values=validate(dict(current,**{key:after}))
        step=dict(key=key,label=s['label'],before=current[key],after=after,
            delta=after-current[key],change_fraction=(after-current[key])/current[key] if current[key] else None)
    else:
        step=bounded_change(current,key,1 if s['delta']>0 else -1,fraction)
    if step is None:return None
    values=validate(dict(current,**{key:step['after']}))
    same_release=info['release']==result['base_release']
    # Manifest asset SHA is the actual planned path identity when available.
    same_parameters=all(current.get(k)==v for k,v in result['base_values'].items())
    identity=dict(host=host,release=info['release'],package=info['package'],request_stamp=info['request_stamp'],
        current_hash=digest(current),result_hash=digest(result['local']),input_fingerprint=result['input_fingerprint'],
        model=result['model_version'],run=result['base_run'],change=step)
    return dict(**identity,token=digest(identity),values=values,
        transfer=not(same_release and same_parameters and (info['package']==result.get('base_package') or
            (info.get('route_hash') is not None and info.get('route_hash')==result.get('base_route') and info.get('map_hash')==result.get('base_map')))),
        note='按当前车载参数只改一项；原轮次与当前版本或参数不一致时，仅迁移为探索方向，不视为新版本的已验证效果。')
