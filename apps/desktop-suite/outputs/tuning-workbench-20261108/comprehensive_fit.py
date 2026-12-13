"""One-coordinate trust-region experiments across all observed route phases.

The grid checks real command resolution; it does not simulate future positions.
Historical finite differences are associations. Boundary deterioration can
request an exploratory rollback even when an average distance score improves.
"""
import math
import numpy as np
from tuning_schema import SCHEMA, validate
from local_fit import parameters, quality
from phase_fit import compatible, event_time, phase_metrics
import scenario_fit as sf
import actuator_replay as ar

SPECS = {s['key']: s for s in SCHEMA}
STEPS = dict(lookahead=.03, prediction_s=.02, heading_gain=.02,
             speed_lookahead_gain=.01, steering_left_scale=.03, steering_right_scale=.05,
             lateral_p_gain=.05, heading_p_gain=.02, steering_rate=.1, gyro_kp=.02,
             gyro_filter_tau=.01, gyro_max_correction=.005, speed_kp=1., speed_ki=.2,
             acceleration=.02, deceleration=.02, forward_pwm=1, forward_min=1,
             startup_pwm=1, startup_boost_s=.02)
EVIDENCE_ONLY = ar.MOTOR_KEYS | frozenset(('gyro_filter_tau', 'gyro_max_correction'))


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def gyro_metrics(rows):
    """Observed angular-rate residuals, never a predicted tracking score."""
    rows = [x for x in rows if x.get('driving') and finite(x.get('t'))
            and finite(x.get('target')) and x['target'] > 0
            and finite(x.get('speed')) and x['speed'] >= .25]
    logged = [x for x in rows if isinstance(x.get('gyro'), dict)]
    valid = [x for x in logged if x['gyro'].get('active') and x['gyro'].get('valid')
             and all(finite(x['gyro'].get(k)) for k in ('filtered', 'reference', 'error', 'correction'))
             and abs(x['gyro']['error']-(x['gyro']['reference']-x['gyro']['filtered'])) < .03]
    out = dict(motion_samples=len(rows), logged_samples=len(logged), valid_samples=len(valid),
        valid_fraction=float(len(valid)/len(rows)) if rows else None,
        invalid_fraction=float(1-len(valid)/len(rows)) if rows else None,
        error_rmse_rad_s=None, error_bias_rad_s=None, raw_rmse_rad_s=None, filtered_rmse_rad_s=None,
        reference_rmse_rad_s=None, correction_rmse_rad=None, saturated_fraction=None,
        aligned_error_rad_s=None, alternating_fraction=None, stable_pairs=0,
        seconds=0., direction=0, identifiable=False, reason='缺少有效运动中的陀螺仪闭环日志。')
    reasons = {}
    valid_ids = {id(x) for x in valid}
    for row in rows:
        g = row.get('gyro') if isinstance(row.get('gyro'), dict) else {}
        if id(row) not in valid_ids:
            if not g:reason = 'missing_log'
            elif g.get('active') and g.get('valid'):
                reason = 'nonfinite_or_inconsistent_residual'
            else:reason = str(g.get('reason') or 'invalid_or_inactive')
            reasons[reason] = reasons.get(reason, 0)+1
    out['invalid_reasons'] = reasons
    if not valid:
        return out
    # Weight only consecutive nearby observations, never bridge sensor outages.
    weights = np.zeros(len(valid)); duration = 0.
    row_order = {id(x): i for i, x in enumerate(rows)}
    for i in range(1, len(valid)):
        dt = valid[i]['t']-valid[i-1]['t']
        if 0 < dt <= .6 and row_order[id(valid[i])]-row_order[id(valid[i-1])] == 1:
            weights[i-1] += dt/2; weights[i] += dt/2; duration += dt
    if weights.sum() == 0:weights[:] = 1.
    g = [x['gyro'] for x in valid]
    errors = np.array([x['error'] for x in g]); refs = np.array([x['reference'] for x in g])
    def rms(k):
        good = np.array([finite(x.get(k)) for x in g])
        return float(np.sqrt(np.average(np.array([x.get(k, 0.) if finite(x.get(k)) else 0. for x in g])[good]**2,
            weights=weights[good]))) if good.any() and weights[good].sum() else None
    turning = abs(refs) >= .15
    aligned = errors[turning]*np.sign(refs[turning])
    signed_mean = float(np.average(aligned, weights=weights[turning])) if turning.any() and weights[turning].sum() else None
    consistent = float(np.average(np.sign(aligned), weights=weights[turning])) if turning.any() and weights[turning].sum() else 0.
    stable = [(a, b) for a, b in zip(valid[:-1], valid[1:]) if 0 < b['t']-a['t'] <= .6
              and row_order[id(b)]-row_order[id(a)] == 1
              and abs(b['gyro']['reference']-a['gyro']['reference']) <= .12
              and min(abs(a['gyro']['error']), abs(b['gyro']['error'])) >= .08]
    alternating = float(np.mean([a['gyro']['error']*b['gyro']['error'] < 0 for a, b in stable])) if stable else None
    saturation = float(np.average([bool(x.get('saturated')) for x in g], weights=weights))
    out.update(error_rmse_rad_s=rms('error'), error_bias_rad_s=float(np.average(errors, weights=weights)),
        raw_rmse_rad_s=rms('raw'), filtered_rmse_rad_s=rms('filtered'), reference_rmse_rad_s=rms('reference'),
        correction_rmse_rad=rms('correction'), saturated_fraction=saturation, aligned_error_rad_s=signed_mean,
        alternating_fraction=alternating, stable_pairs=len(stable), seconds=float(duration))
    if len(valid) < 12 or duration < .7 or out['valid_fraction'] < .8:
        out['reason'] = '有效运动样本少于12、有效覆盖不足0.7秒或有效比例不足80%，不拟合陀螺仪增益。'
    elif len(stable) >= 8 and alternating is not None and alternating >= .6:
        out.update(identifiable=True, direction=-1, reason='参考角速度稳定时残差显著正负交替，先减小陀螺仪比例增益作对照；不是稳定性证明。')
    elif signed_mean is not None and abs(signed_mean) >= .12 and abs(consistent) >= .65:
        direction = 1 if signed_mean > 0 else -1
        if direction > 0 and saturation >= .5:
            out['reason'] = '存在持续欠转，但至少一半修正样本已饱和；继续加增益不能增加这些样本的输出。'
        else:
            out.update(identifiable=True, direction=direction,
                reason='沿参考转向存在持续欠转残差，试增大比例增益。' if direction > 0 else '沿参考转向存在持续过转残差，试减小比例增益。')
    else:
        out['reason'] = '角速度残差未呈现可辨识的持续欠转、过转或稳定参考下交替，不从误差符号猜增益。'
    return out


def gyro_diagnostics(r, sections=None):
    p = parameters(r); enabled = bool(p.get('gyro_enabled', 0))
    stop = event_time(r, 'fixed_light_brake')
    rows = [x for x in sf.usable(r) if stop is None or x['t'] < stop]
    overall = gyro_metrics(rows)
    stages = {name: gyro_metrics(w['rows']) for name, w in (sections if sections is not None else segments(r)).items()}
    directions = {m['direction'] for m in stages.values() if m['identifiable']}
    direction = overall['direction'] if overall['identifiable'] else 0
    reason = overall['reason']
    if len(directions) > 1:
        direction = 0; reason = '不同路段的陀螺仪增益方向冲突，暂不汇总为同一增益改动。'
    elif directions and not direction:
        direction = next(iter(directions)); reason = next(m['reason'] for m in stages.values() if m['identifiable'])
    if not enabled:direction = 0; reason = '本轮未启用陀螺仪闭环，旧版日志不作为新闭环效果。'
    return dict(enabled=enabled, overall=overall, phases=stages, direction=direction, reason=reason,
        note='只统计制动前、目标速度为正且实测速度至少0.25m/s的运动日志。角速度残差改善不等于路径改善；仍以横偏、航向与制动入口核验。')


def candidate(p, key, delta):
    spec = SPECS[key]
    if not delta:return None
    if spec.get('integer'):
        after = int(p[key])+int(math.copysign(max(1, round(abs(delta))), delta))
    else:after = round(p[key]+delta, 4)
    after = max(spec['min'], after)
    if spec.get('max') is not None:
        after = min(spec['max'], after)
    if after == p[key]:
        return None
    try:
        validate(dict(p, **{key: after}))
    except ValueError:
        return None
    return dict(key=key, label=spec['label'], before=p[key], after=after,
        delta=after-p[key], change_fraction=(after-p[key])/p[key] if p[key] else None, step_mode='exact')


def boundary(r):
    t = event_time(r, 'fixed_light_brake')
    if t is None:
        return None
    # This is still a measured state although the controller sets target=0.
    nearby = [x for x in r['records'] if t-1e-6 <= x.get('t', -1) <= t+.35
              and all(isinstance(x.get(k), (float, int)) and math.isfinite(x[k])
                      for k in ('lateral', 'heading_error_deg', 'speed'))]
    if not nearby:
        return None
    x = min(nearby, key=lambda x: x['t'])
    return dict(t=x['t'], event_t=t, lateral_m=x['lateral'], heading_deg=x['heading_error_deg'],
        speed_mps=x['speed'], score=float((x['lateral']/.15)**2+.5*(math.radians(x['heading_error_deg'])/.25)**2),
        note='制动触发后的首个相邻实测状态，包含零目标速度行；不作为寻迹/制动控制增益样本。')


def compatible_context(a, b):
    if not compatible(a, b):
        return False
    # Same route files can have different fixed stop locations and geometry
    # calibration; do not attribute those changes to a controller coordinate.
    if a.get('_mission_settings') != b.get('_mission_settings'):
        return False
    p, q = parameters(a), parameters(b)
    defaults = {k: SPECS[k].get('default') for k in ('gyro_enabled', 'forward_max', 'steering_right_pwm')}
    if sf.bounds(a, p)[1] != sf.bounds(b, q)[1]:
        return False
    if any(p.get(k, v) != q.get(k, v) for k, v in defaults.items()):
        return False
    keys = ('wheelbase','steering_limit','control_hz')
    if not all(a.get('_controller_config', {}).get(k) == b.get('_controller_config', {}).get(k) for k in keys):return False
    return all(a.get('_controller_config', {}).get(k, v) == b.get('_controller_config', {}).get(k, v)
               for k, v in dict(gyro_timeout=.15, motor_neutral=1500, end_tolerance=.12).items())


def segments(r):
    path, distances, turns = sf.geometry(r)
    if path is None:
        return {}
    brake = event_time(r, 'fixed_light_brake')
    rows = [x for x in sf.usable(r) if 0 <= x['index'] < len(path) and (brake is None or x['t'] < brake)]
    out = {}
    if turns:
        first = turns[0]
        w = sf.make_window(r, [x for x in rows if distances[x['index']] < distances[first['a']]-.1], first, distances)
        if w:out['起步直道'] = w
    for n, turn in enumerate(turns):
        start, end = distances[turn['a']], distances[turn['b']]
        title = f"第{n+1}弯（{'左' if turn['side'] > 0 else '右'}）"
        specs = [(title+'入口', start-1., start+.6), (title+'弯内', start+.6, end-.4),
                 (title+'出口', end-.4, min(distances[-1], end+.8))]
        for name, lo, hi in specs:
            w = sf.make_window(r, [x for x in rows if lo <= distances[x['index']] <= hi], turn, distances)
            if w:out[name] = w
    traffic = sf.window_for(r, 'traffic')
    if traffic:out['红绿灯前纠偏'] = traffic
    return {name: w for name, w in out.items() if len(w['rows']) >= 3 and
            w['rows'][-1]['t']-w['rows'][0]['t'] >= .35 and w['end_m']-w['start_m'] >= .25}


def compare_runs(old, new, old_segments=None, new_segments=None):
    old_segments = old_segments if old_segments is not None else segments(old)
    new_segments = new_segments if new_segments is not None else segments(new)
    phases = []; omitted = []
    p, q = parameters(old), parameters(new)
    changed = [k for k in set(p)|set(q) if p.get(k) != q.get(k)]
    motor_trial = len(changed) == 1 and changed[0] in ar.MOTOR_KEYS and all(p.get(k) == q.get(k) for k in ('straight_speed','turn_speed'))
    for name in sorted(set(old_segments)|set(new_segments)):
        if name not in old_segments or name not in new_segments:
            omitted.append(name); continue
        pair = sf.compare_windows(old_segments[name], new_segments[name])
        if pair is None or (not motor_trial and not pair['comparable_speed']):
            omitted.append(name); continue
        grid = np.linspace(pair['start_m'], pair['end_m'], pair['bins'])
        def path_score(w):
            distances = np.array([x['s'] for x in w['rows']]); unique = np.unique(distances)
            def interpolate(key):
                return np.interp(grid, unique, [np.mean([x[key] for x in w['rows'] if x['s'] == s]) for s in unique])
            return float(np.mean((interpolate('lateral')/.15)**2+.5*(np.radians(interpolate('heading_error_deg'))/.25)**2))
        pa, pb = path_score(old_segments[name]), path_score(new_segments[name])
        phases.append(dict(phase=name, old_score=pair['old']['score'], score=pair['new']['score'],
            delta=pair['relative_change'], common_m=[pair['start_m'], pair['end_m']], bins=pair['bins'],
            old_mean_speed=pair['old']['mean_speed'], mean_speed=pair['new']['mean_speed'],
            old_path_score=pa,path_score=pb,path_delta=(pb-pa)/max(pa,.1),
            response_comparison='same_target_settings_motor_response' if motor_trial else 'matched_measured_speed'))
        lo, hi = pair['start_m'], pair['end_m']
        ga = gyro_metrics([x for x in old_segments[name]['rows'] if lo <= x['s'] <= hi])
        gb = gyro_metrics([x for x in new_segments[name]['rows'] if lo <= x['s'] <= hi])
        if ga['logged_samples'] or gb['logged_samples']:
            phases[-1]['gyro'] = dict(old=ga, current=gb,
                residual_change=(gb['error_rmse_rad_s']-ga['error_rmse_rad_s'])/max(ga['error_rmse_rad_s'], .05)
                    if ga['error_rmse_rad_s'] is not None and gb['error_rmse_rad_s'] is not None else None,
                note='共同路线距离的实测角速度残差对照，未加入路径评分。')
    a, b = boundary(old), boundary(new)
    if a is not None and b is not None:
        phases.append(dict(phase='制动入口状态', old_score=a['score'], score=b['score'],
            delta=(b['score']-a['score'])/max(a['score'], .1), old_state=a, state=b))
    elif a is not None or b is not None:
        omitted.append('制动入口状态')
    # Score is an observed balanced review, not a predicted finish probability.
    changes = [float(np.clip(x['delta'], -2, 2)) for x in phases]
    aggregate = float(.5*np.mean(changes)+.5*max(changes)) if changes else None
    return dict(id=old['id'], phases=phases, missing_phases=omitted, aggregate_change=aggregate,
        coverage_warning=bool(omitted), boundary_old=a, boundary_new=b)


def active_keys(p):
    keys = ['lookahead', 'speed_lookahead_gain', 'steering_left_scale', 'steering_right_scale', 'steering_rate']
    if p['tracking_method'] == 'predictive_pp':keys += ['prediction_s', 'heading_gain']
    if p['tracking_method'] == 'rpp':keys += ['prediction_s']
    if p['tracking_method'] == 'pid':keys += ['lateral_p_gain', 'heading_p_gain']; keys.remove('lookahead'); keys.remove('speed_lookahead_gain')
    if p.get('gyro_enabled', 0):keys.extend(('gyro_kp','gyro_filter_tau','gyro_max_correction'))
    keys.extend(sorted(ar.MOTOR_KEYS))
    return keys


def evidence_direction(review, p, key, noise=.1):
    """Evidence-only coordinates cannot be chosen from output sensitivity alone."""
    if not review or review['missing_phases'] or review['aggregate_change'] is None:
        return 0, '缺少同一参数的共同阶段完整对照；不从单轮误差猜电机或滤波参数。'
    stages = review['phases']
    threshold = max(.12, noise)
    if any(x.get('path_delta', x['delta']) > threshold for x in stages):
        return 0, '至少一个共同路段或停车入口变差，暂停该执行器/滤波方向。'
    if any(x.get('mean_speed', 0) < x.get('old_mean_speed', 0)-max(.05,.03*abs(x.get('old_mean_speed', 0))) for x in stages):
        return 0, '共同路段实测速度下降超过max(0.05m/s,基准3%)的噪声容忍量；不把减慢后的低误差当成改善。'
    if review['aggregate_change'] >= -threshold:
        return 0, '共同阶段综合改善尚未超过12%与同参数重复波动的较大值，不仅凭PWM或残差变化下发。'
    diff = p[key]-review['old_values'][key]
    return (1 if diff > 0 else -1), '同项实测对照的路径与入口未明显退步，实测速度未下降超过max(0.05m/s,基准3%)的噪声容忍量；沿观测改善方向试小步，非效果保证。'


def parameter_consideration(p, ranked=(), comparisons=(), selected=None, blocked=None):
    active = set(active_keys(p)) if p and 'tracking_method' in p else set()
    out = []
    for spec in SCHEMA:
        key = spec['key']; candidates = [x for x in ranked if x['key'] == key]
        value = p.get(key, spec.get('default'))
        if key in ('straight_speed','turn_speed'):
            status, reason = 'user_fixed', '用户要求保持直线与弯道目标速度；参与所有候选核验，但不自动改变。'
        elif key in ('forward_max','steering_right_pwm','steering_left_pwm'):
            status, reason = 'manual_hardware', '硬件PWM端点需要人工标定，综合模型纳入饱和核验而不自动移动端点。'
        elif key in ('tracking_method','gyro_enabled'):
            status, reason = 'architecture_fixed', '算法/闭环开关属于控制架构，本次参数搜索保持当前选择。'
        elif key.startswith('rpp_') and p.get('tracking_method')=='rpp':
            status, reason = 'manual_regulation', 'RPP调速参数已生效；先收集新算法实测对照，旧PP数据不能证明该值最优。可手动调整并保存。'
        elif key not in active:
            status, reason = 'inactive', '当前算法分支或陀螺仪开关未启用此参数，修改不会作用于本轮控制。'
        elif blocked:
            status, reason = 'waiting_logs', str(blocked)
        elif not candidates:
            status, reason = 'constrained', '当前取值与关联约束下没有合法且不同的候选步长。'
        elif all(not x.get('reconstruction_available', any(y.get('reconstructed_fraction', 0) >= .8 for y in x['phase_scores'])) for x in candidates):
            status, reason = 'waiting_logs', '缺少足够有效的一拍控制状态，或重建覆盖不足；不虚构输出变化。'
        elif all(x.get('pwm_effect', 0) == 0 for x in candidates):
            status, reason = 'output_insensitive', '已搜索合法候选，但当前实测状态下输出未改变一个PWM单位。'
        elif not any(x.get('eligible') for x in candidates):
            status, reason = 'waiting_evidence', next((x['reason'] for x in candidates if x.get('reason')), '重建精度或有效样本不足。')
        elif key in EVIDENCE_ONLY and not any(x.get('rank_score', -1) > 5 for x in candidates):
            status, reason = 'waiting_evidence', next((x['reason'] for x in candidates if x.get('reason')), '需要同项实测对照。')
        else:
            status, reason = 'searched', '已综合搜索并核对路段、入口和实际输出分辨率；本轮最多选择一项。'
        out.append(dict(key=key,label=spec['label'],value=value,status=status,reason=reason,
                        candidate_count=len(candidates), selected=bool(selected and selected['key'] == key)))
    return out


def inspect_commands(r, sections, proposals):
    p = parameters(r); phase_cache = []; count = 0
    for name, w in sections.items():
        baseline = np.array([sf.command(r, x, p) for x in w['rows']])
        actual = np.array([x['steering'] for x in w['rows']])
        phase_cache.append((name, w, baseline, actual))
    out = []
    for proposal in proposals:
        phase_scores = []; eligible = False; effects = []; fractions = []
        for name, w, baseline, actual in phase_cache:
            q = dict(p, **{proposal['key']: proposal['after']})
            if proposal['key'] in ar.MOTOR_KEYS:
                motor = ar.compare_outputs(r, w['rows'], p, q, proposal['key'])
                phase_scores.append(dict(phase=name, score=None, delta=None, command_effect_rad=0.,
                    baseline_mae_rad=None, **motor))
                eligible = eligible or motor['eligible']; effects.append(0.); fractions.append(motor['changed_fraction'])
                count += 2*len(w['rows']); continue
            changed = np.array([sf.command(r, x, q) for x in w['rows']])
            good = np.isfinite(baseline) & np.isfinite(changed) & np.isfinite(actual)
            coverage = float(np.mean(good))
            error = float(np.mean(abs(baseline[good]-actual[good]))) if good.any() else None
            delta = changed[good]-baseline[good]
            # A small floating point delta below one PWM unit is not precision.
            units = abs(np.rint(changed[good]*1300)-np.rint(baseline[good]*1300))
            fraction = float(np.sum(units >= 1)/len(changed)) if len(changed) else 0.
            effect = float(np.mean(abs(delta))) if len(delta) else 0.
            phase_scores.append(dict(phase=name, score=None, delta=None, command_effect_rad=effect,
                pwm_effect=float(np.mean(units)) if len(units) else 0., changed_fraction=fraction,
                baseline_mae_rad=error, reconstructed_fraction=coverage,
                missing_command_samples=int(len(good)-np.sum(good))))
            if proposal['key'] in ar.TARGET_KEYS:
                phase_scores[-1]['motor_side_effect'] = ar.compare_outputs(r, w['rows'], p, q, proposal['key'])
            if error is not None and error < .04 and coverage >= .8 and fraction >= .15:
                eligible = True
            effects.append(effect); fractions.append(fraction); count += len(changed)
        out.append(dict(**proposal, eligible=eligible, phase_scores=phase_scores,
            output_kind='motor_pwm' if proposal['key'] in ar.MOTOR_KEYS else 'steering_pwm',
            reconstruction_available=any(x['reconstructed_fraction'] >= .8 for x in phase_scores),
            command_effect_rad=float(np.mean(effects)) if effects else 0.,
            pwm_effect=float(np.mean([x['pwm_effect'] for x in phase_scores])) if phase_scores else 0.,
            changed_fraction=float(np.mean(fractions)) if fractions else 0., rank_score=0.,
            reason='固定实测状态的指令分辨率筛选，不是性能提升预测。'))
    return out, count


def suggest(base, history):
    # Preserve the useful diagnostic cards; selecting a candidate is automatic.
    cohort = [r for r in history if compatible_context(base, r)]
    out = sf.suggest(base, cohort, 'auto')
    out.update(mode='comprehensive_search', selected_focus='auto', suggestion=None,
        focus='综合核对所有已覆盖路段与制动入口，每轮给一个下一轮方案。', comparisons=[], sensitivity=[])
    p = parameters(base)
    if not p or quality(base):
        out['parameter_consideration'] = parameter_consideration(p, blocked=quality(base) or '缺少本轮参数')
        return out
    sections = segments(base); keys = active_keys(p)
    gyro = gyro_diagnostics(base, sections)
    out['gyro'] = gyro
    _, _, right = sf.bounds(base, p)
    moving = [x for x in sf.usable(base) if x['steering'] < -.02]
    fraction = float(np.mean([x['steering'] <= -right+.003 for x in moving])) if moving else 0.
    out['hardware'] = dict(right_pwm=p.get('steering_right_pwm', 1050), right_limit_rad=right,
        right_scale=p['steering_right_scale'], saturated_fraction=fraction,
        note='倍率可以继续增加，但到PWM端点的样本不会再增加输出。数学指令角不等于实测轮角；进一步机械行程需实测标定。')
    comparisons = []
    for old in sorted(cohort, key=lambda r: r['id'], reverse=True):
        if old['id'] >= base['id']:continue
        q = parameters(old); changed = [k for k in set(p)|set(q) if p.get(k) != q.get(k)]
        if len(changed) > 1:continue
        review = compare_runs(old, base, new_segments=sections)
        if review['phases']:
            review.update(changed_parameters=changed, old_values=q)
            comparisons.append(review)
    repeats = [c for c in comparisons if not c['changed_parameters']]
    noise = max([abs(c['aggregate_change']) for c in repeats if c['aggregate_change'] is not None], default=.10)
    trial = next((c for c in comparisons if len(c['changed_parameters']) == 1 and c['changed_parameters'][0] in keys), None)
    priority = None; trial_status = 'explore'; trial_note = '尚无足够单项对照，以有明确假设的可分辨指令变化作下一轮试验。'
    if trial:
        key = trial['changed_parameters'][0]; previous = trial['old_values'][key]
        step = abs(p[key]-previous); direction = math.copysign(1, p[key]-previous)
        a, b = trial['boundary_old'], trial['boundary_new']
        boundary_worse = bool(a and b and ((abs(b['heading_deg']) > abs(a['heading_deg'])+8 and abs(b['heading_deg']) > 12)
                           or (abs(b['lateral_m']) > abs(a['lateral_m'])+.08 and abs(b['lateral_m']) > .12)))
        delta = trial['aggregate_change']
        if boundary_worse or (delta is not None and delta > max(.12, noise)):
            priority = candidate(p, key, -direction*step/2)
            trial_status = 'rollback_half'
            trial_note = '上次单项改变后，制动入口或最差路段明显退步；向上一实测值回退半步。单对照不证明因果，下一轮核验。'
        elif delta is not None and delta < -max(.12, noise) and not trial['missing_phases']:
            priority = candidate(p, key, direction*step/2)
            trial_status = 'continue_half'
            trial_note = '各共同阶段综合改善且无缺失阶段，沿该方向试半步；仍需实车验证。'
        else:
            trial_status = 'uncertain'
            trial_note = '已有单项对照的差异不足以排除运行波动，或阶段覆盖不足；缩小步长/选择新的可辨识方向，不把小数位当作准确度。'
    proposals = []; seen = set()
    def add(c):
        if c and (c['key'], c['after']) not in seen:
            proposals.append(c); seen.add((c['key'], c['after']))
    add(priority)
    for key in keys:
        # Halve experimentally used steps; otherwise start with schema-specific
        # modest scales. Candidate resolution goes down to four decimals only
        # if those changes survive output quantization.
        experiments = [c for c in comparisons if c['changed_parameters'] == [key]]
        radius = min(STEPS[key], abs(p[key]-experiments[0]['old_values'][key])/2) if experiments else STEPS[key]
        for divisor in (1, 2, 4, 8):
            for sign in (-1, 1):add(candidate(p, key, sign*radius/divisor))
    ranked, evaluations = inspect_commands(base, sections, proposals)
    hints = [x.get('suggestion') for x in out.get('scenarios', []) if x.get('suggestion')]
    for c in ranked:
        if not c['eligible']:
            c['rank_score'] = -1.; c['reason'] = '输出变化小于可用PWM分辨率，或基准指令重建不可靠。'; continue
        enough_gyro = (gyro['overall']['valid_samples'] >= 12 and gyro['overall']['seconds'] >= .7
                       and (gyro['overall']['valid_fraction'] or 0) >= .8)
        if c['key'].startswith('gyro_') and not enough_gyro:
            c['eligible'] = False; c['rank_score'] = -1.; c['reason'] = gyro['reason']; continue
        evidence = next((d for d in comparisons if d['changed_parameters'] == [c['key']]), None)
        if c['key'] in EVIDENCE_ONLY:
            direction, reason = evidence_direction(evidence, p, c['key'], noise)
            if not direction or c['delta']*direction <= 0:
                c['eligible'] = False; c['rank_score'] = -1.
                c['reason'] = reason if not direction else '与同项实测改善方向相反，未选择此执行器/滤波候选。'
                continue
        if priority and c['key'] == priority['key'] and c['after'] == priority['after']:
            c['rank_score'] = 1000.; c['reason'] = trial_note; continue
        if evidence and evidence['aggregate_change'] is not None:
            previous_delta = p[c['key']]-evidence['old_values'][c['key']]
            associated = evidence['aggregate_change']*c['delta']/previous_delta
            c['rank_score'] = 30.-20.*associated
            c['reason'] = '使用同项历史观测方向排序；不是下一轮误差预测。'
            for phase in c['phase_scores']:
                m = next((x for x in evidence['phases'] if x['phase'] == phase['phase']), None)
                if m:phase.update(score=m['score'], delta=m['delta'])
        else:
            c['rank_score'] = 5.
        if c['key'] == 'gyro_kp':
            if not evidence and not gyro['direction']:
                c['eligible'] = False; c['rank_score'] = -1.; c['reason'] = gyro['reason']; continue
            if not evidence and c['delta']*gyro['direction'] <= 0:
                c['rank_score'] = -1.; c['reason'] = '与有效运动日志的残差方向假设相反，不作为首次陀螺仪增益试验。'; continue
            if not evidence and gyro['direction']:
                # A first gain trial uses a visible modest step, not invented
                # fourth-decimal precision from a single trajectory.
                c['rank_score'] = 24.-8.*abs(abs(c['delta'])-.02)/.02
                c['reason'] = gyro['reason']+' 首次仅试0.02量级，经过PWM分辨率核验，下一轮必须同时核验路径与制动入口。'
            elif evidence and evidence['aggregate_change'] is not None and evidence['aggregate_change'] <= 0:
                observed = [x['gyro']['residual_change'] for x in evidence['phases'] if x.get('gyro')
                            and x['gyro']['residual_change'] is not None
                            and min(x['gyro']['old']['valid_fraction'] or 0., x['gyro']['current']['valid_fraction'] or 0.) >= .8]
                if observed:
                    association = float(np.mean(observed))*c['delta']/(p[c['key']]-evidence['old_values'][c['key']])
                    c['rank_score'] -= 3.*float(np.clip(association, -1., 1.))
                    c['reason'] += ' 路径评分未变差时，再用同段角速度残差对照作为次级排序；不替代路径改善证据。'
        hint = next((h for h in hints if h['key'] == c['key'] and h['delta']*c['delta'] > 0), None)
        if hint:
            c['rank_score'] += 10.; c['reason'] += ' 同时符合当前故障段的方向假设。'
        # Large command swings are not evidence of better tracking.
        c['rank_score'] -= 2*abs(c['delta'])/max(STEPS[c['key']], 1e-9)
    ranked.sort(key=lambda c: (-c['rank_score'], abs(c['delta']), c['key'], c['after']))
    selected = next((c for c in ranked if c['eligible'] and c['rank_score'] > 5), None)
    if selected:
        out['suggestion'] = {k: selected[k] for k in ('key','label','before','after','delta','change_fraction','step_mode')}
        out['suggestion']['basis'] = selected['reason']+' 综合候选仍是待验证试验，不能保证完赛或全局最优。'
    out['parameter_consideration'] = parameter_consideration(p, ranked, comparisons, selected)
    # Explicitly preserve the arrival state and wait/rolling brake distinction.
    current_boundary = boundary(base)
    issues = list(out.get('issues', []))
    if gyro['enabled']:
        issues.append('陀螺仪闭环：'+gyro['reason'])
    if trial and trial['boundary_old'] and current_boundary:
        issues.append(f"制动入口航向误差：{trial['boundary_old']['heading_deg']:.2f}° → {current_boundary['heading_deg']:.2f}°；横偏 {trial['boundary_old']['lateral_m']:.3f} → {current_boundary['lateral_m']:.3f}m。入口单列，不能被平均改善抵消。")
    # A fresh diagnostic block excludes post-brake driving from fitting.
    t = event_time(base,'fixed_light_brake'); stop = event_time(base,'fixed_wait_green')
    brake_metrics = phase_metrics([x for x in base['records'] if t is not None and stop is not None and t <= x['t'] <= stop+1e-6])
    if brake_metrics and abs(brake_metrics['yaw_change_deg'] or 0) > 5:
        issues.append(f"制动期间日志航向变化{brake_metrics['yaw_change_deg']:.1f}°；当前优化只改寻迹参数，制动方向衔接问题仍需单独处理。")
    out.update(issues=list(dict.fromkeys(issues)), status='exploration_candidate' if selected else 'diagnostic',
        reason='已综合检查已覆盖路段、制动入口与参数输出分辨率，只给一个下一轮候选。' if selected else '当前可辨识候选不足；保留本参数再采一轮，不能制造无作用的小数改动。')
    out['optimization'] = dict(evaluated_candidates=len(ranked), command_evaluations=evaluations,
        parameters_considered=[SPECS[k]['label'] for k in keys], context_runs=len(cohort), phase_names=list(sections),
        selected_basis=out['suggestion']['basis'] if selected else out['reason'],
        precision_note='候选步长逐步减半，最多保留4位小数；仅保留至少一部分样本能改变1个PWM单位的方案。小数位不代表机械或定位精度。',
        trial_status=trial_status, trial_note=trial_note, ranking=ranked[:16], previous_run=trial['id'] if trial else None,
        objective_note='共同距离按阶段计算横偏/航向/速度评分；综合采用均值与最差阶段各半。停车入口另列并优先审查明显退步；未覆盖阶段记缺失，不算零误差。排名是试验优先级，非预测改善量。',
        measured_comparisons=[{k:v for k,v in c.items() if k!='old_values'} for c in comparisons],
        boundary=current_boundary, brake=brake_metrics, repeat_noise=noise,
        gyro=gyro,
        parameter_consideration=out['parameter_consideration'],
        missing_data_note='恢复后的停滞片段不拟合舵机增益；没有实际舵角/外部定位真值，不能靠离线搜索保证能完赛。')
    out['experiment_state'] = dict(status=trial_status, reason=trial_note)
    out['validation_plan'] = ['点击一键应用后下一轮启动生效；速度与其他参数保留。',
        '新日志归档后自动评价上次单项试验，再给继续半步、回退半步或新方向。',
        '未观测路段、制动阶段及机械极限单独列出；若误差已低于数据分辨能力，应重复验证而非继续增加小数位。']
    return out
