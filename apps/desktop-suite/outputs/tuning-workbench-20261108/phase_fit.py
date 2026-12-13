"""Event-focused observations, not a vehicle simulator or a causal steering model.

Only pre-brake tracking enters response fitting. Braking/waiting/resume are
reported separately, retaining all errors. Whole runs are validation units.
"""
import math
import numpy as np
from local_fit import quality, parameters, turn_windows, compare_windows, samples_on_grid, bounded_change, suggest as fallback


def event_time(r, name):
    return next((e['t'] for e in r.get('events', []) if e.get('event') == name), None)


def traffic_window(r):
    brake = event_time(r, 'fixed_light_brake')
    if brake is None:
        return None
    windows = [w for w in turn_windows(r) if w['rows'][-1]['t'] < brake]
    if not windows:
        return None
    return max(windows, key=lambda w: w['rows'][-1]['t'])


def compatible(a, b):
    if quality(b) or b['id'] > a['id']:
        return False
    if any(a.get(k) != b.get(k) for k in ('route_hash', 'map_hash', 'release')):
        return False
    p, q = parameters(a), parameters(b)
    if any(p.get(k) != q.get(k) for k in ('tracking_method', 'straight_speed', 'turn_speed')):
        return False
    # Optional inner-loop experiments must not borrow a different feedback
    # architecture/filter/authority as if it were the same controller context.
    from tuning_schema import SCHEMA
    gyro_defaults={s['key']:s['default'] for s in SCHEMA if s['key']=='gyro_enabled'}
    if any(p.get(k,v)!=q.get(k,v) for k,v in gyro_defaults.items()):return False
    def sources(r):
        return {x.get('speed_source') for x in r['records'] if x.get('driving')}
    src = sources(a)
    return len(src) == 1 and None not in src and src == sources(b)


def phase_metrics(rows):
    if not rows:
        return None
    # Sample spans, not row counts, weight irregular status records.
    t = np.array([r['t'] for r in rows]); weights = np.diff(t)
    weights = np.r_[weights / 2, 0] + np.r_[0, weights / 2] if len(t) > 1 else np.ones(1)
    if weights.sum() <= 0:
        weights = np.ones(len(rows))
    def rmse(key):
        v = np.array([r.get(key, float('nan')) for r in rows], dtype=float)
        ok = np.isfinite(v)
        return float(np.sqrt(np.average(v[ok] ** 2, weights=weights[ok]))) if ok.any() and weights[ok].sum() > 0 else None
    poses = [x['pose'] for x in rows if isinstance(x.get('pose'), (list,tuple)) and len(x['pose'])==3
             and all(isinstance(v,(int,float)) and math.isfinite(v) for v in x['pose'])]
    yaw = np.unwrap([p[2] for p in poses]) if poses else []
    return dict(samples=len(rows), seconds=float(t[-1]-t[0]), lateral_rmse_m=rmse('lateral'),
        heading_rmse_deg=rmse('heading_error_deg'), speed_rmse_mps=rmse('speed_error'),
        heading_start_deg=rows[0].get('heading_error_deg'), heading_end_deg=rows[-1].get('heading_error_deg'),
        yaw_change_deg=float(np.degrees(yaw[-1]-yaw[0])) if len(yaw) else None,
        neutral_steering_fraction=float(np.mean([abs(r.get('steering', 1)) < .001 for r in rows])))


def phases(r, w):
    brake = event_time(r, 'fixed_light_brake'); wait = event_time(r, 'fixed_wait_green')
    resume = next((e['t'] for e in r.get('events', []) if e.get('phase') == 'PASSED' and e['t'] > brake), None)
    rows = r['records']; end = rows[-1]['t'] + 1e-6
    def subset(lo, hi, driving=False):
        return [x for x in rows if lo <= x['t'] < hi and (not driving or x.get('driving'))]
    curve_end = w['rows'][-1]['t']
    return dict(turn=phase_metrics(w['rows']),
        exit=phase_metrics([x for x in subset(curve_end, brake, True) if x.get('index', -1) > w['end_index']]),
        brake=phase_metrics(subset(brake, (wait+1e-6) if wait is not None else end)),
        wait=phase_metrics(subset(wait, resume if resume is not None else end)) if wait is not None else None,
        resume=phase_metrics(subset(resume, end)) if resume is not None else None)


def lag_profile(runs):
    """Descriptive LOSO delay scan; selection shares folds, not an external test.

    Measured odometry yaw derivative includes estimator latency. Gains are
    nuisance regression coefficients and must not be used as servo calibration.
    Every delay uses exactly the same observations. No post-brake samples.
    """
    delays = np.arange(0, .601, .05); groups = []
    for r in runs:
        brake = event_time(r, 'fixed_light_brake')
        if brake is None:
            continue
        rows = [x for x in r['records'] if x.get('driving') and x['t'] < brake]
        if len(rows) < 10:
            continue
        ts = np.array([x['t'] for x in rows]); observations = []
        for x in rows:
            y = x.get('odom_yaw_rate')
            if x['t'] < brake-3 or y is None or not math.isfinite(y):
                continue
            predictors = []
            for d in delays:
                j = int(np.searchsorted(ts, x['t']-d+1e-9, side='right')-1)
                if j < 0 or x['t']-d-ts[j] > .3:
                    break
                u = x['speed'] * math.tan(rows[j]['steering']) / .305
                predictors.append([max(0., u), min(0., u), 1.])
            if len(predictors) == len(delays):
                observations.append((predictors, y))
        if len(observations) >= 8:
            groups.append((r['id'], np.asarray([x[0] for x in observations]), np.asarray([x[1] for x in observations])))
    out = dict(status='insufficient', runs=[g[0] for g in groups], samples=sum(len(g[2]) for g in groups), profile=[],
        note='制动前最后3秒的指令与里程计角速度关联；按整轮留出。延迟包含反馈滤波/采样影响，不等于硬件纯延迟；选延迟与评分共用验证折，尚无独立验证。')
    if len(groups) < 3:
        return out
    for di, delay in enumerate(delays):
        errors = []; means = []
        for gi, (_, x, y) in enumerate(groups):
            train_x = np.concatenate([g[1][:, di] for j, g in enumerate(groups) if j != gi])
            train_y = np.concatenate([g[2] for j, g in enumerate(groups) if j != gi])
            coef = np.linalg.lstsq(train_x, train_y, rcond=None)[0]
            errors.append(float(np.mean((y-x[:, di] @ coef)**2)))
            means.append(float(np.mean((y-train_y.mean())**2)))
        out['profile'].append(dict(delay_s=round(float(delay), 2), rmse_rad_s=float(np.sqrt(np.mean(errors))),
            per_run_rmse=[float(math.sqrt(e)) for e in errors]))
    best = min(out['profile'], key=lambda x: x['rmse_rad_s'])
    near = [x['delay_s'] for x in out['profile'] if x['rmse_rad_s'] <= best['rmse_rad_s'] * 1.05]
    out.update(status='observed', best_delay_s=best['delay_s'], near_best_range_s=[min(near), max(near)],
        rmse_rad_s=best['rmse_rad_s'], zero_delay_rmse_rad_s=out['profile'][0]['rmse_rad_s'],
        mean_baseline_rmse_rad_s=float(np.sqrt(np.mean(means))),
        improvement_vs_zero=float(1-best['rmse_rad_s']/max(out['profile'][0]['rmse_rad_s'], 1e-9)))
    return out


def repeated_parameter_evidence(base, cohort, window):
    """Replicated single-coordinate comparisons on one common spatial grid.

    Two standard errors is an engineering screen, not a calibrated significance
    test. Require repeated exit measurements too; a better bend alone cannot
    justify continuing if exit tracking got worse.
    """
    p = parameters(base); candidates = []
    allowed = {'lookahead', 'steering_left_scale', 'steering_right_scale', 'steering_rate'}
    if p.get('tracking_method') == 'predictive_pp':
        allowed |= {'prediction_s', 'heading_gain'}
    if p.get('tracking_method') == 'pid':
        allowed |= {'lateral_p_gain', 'heading_p_gain'}
    groups = {}
    for r in cohort:
        q = parameters(r); changed = tuple(k for k in set(p) | set(q) if p.get(k) != q.get(k))
        if len(changed) > 1 or (changed and changed[0] not in allowed):
            continue
        w = traffic_window(r)
        if not w or (w['start_index'], w['end_index']) != (window['start_index'], window['end_index']):
            continue
        key = (changed[0], q[changed[0]]) if changed else ('current', None)
        groups.setdefault(key, []).append((r, w))
    current = groups.get(('current', None), [])
    if len(current) < 2:
        return candidates
    for (key, value), previous in groups.items():
        if key == 'current' or len(previous) < 2:
            continue
        all_rows = current + previous
        lo = max(w['start_m'] for _, w in all_rows); hi = min(w['end_m'] for _, w in all_rows)
        if hi-lo < .6:
            continue
        grid = np.arange(math.ceil(lo/.1)*.1, hi+1e-6, .1)
        sampled = [samples_on_grid(w, grid) for _, w in all_rows]
        if any(x is None for x in sampled):
            continue
        speeds = [x['mean_speed'] for x in sampled]
        if max(speeds)-min(speeds) > max(.2, .15*abs(np.mean(speeds))):
            continue
        scores = [x['score'] for x in sampled]; n = len(current)
        now, old = np.asarray(scores[:n]), np.asarray(scores[n:])
        difference = float(now.mean()-old.mean())
        margin = float(2*np.sqrt(now.var(ddof=1)/len(now)+old.var(ddof=1)/len(old)))
        exits = [phases(r, w)['exit'] for r, w in all_rows]
        exit_ok = all(x and x['samples'] >= 3 and x['seconds'] >= .3 for x in exits)
        exit_differences = {}
        if exit_ok:
            for metric in ('lateral_rmse_m', 'heading_rmse_deg'):
                vals = np.asarray([x[metric] for x in exits]); a, b = vals[:n], vals[n:]
                exit_differences[metric] = dict(difference=float(a.mean()-b.mean()),
                    margin=float(2*np.sqrt(a.var(ddof=1)/len(a)+b.var(ddof=1)/len(b))))
        exit_worse = any(x['difference'] > max(x['margin'], 1e-9) for x in exit_differences.values())
        decision = 'hold'
        if exit_ok and difference < -max(margin, 1e-9) and not exit_worse:
            decision = 'continue'
        elif exit_ok and difference > max(margin, 1e-9) and all(x['difference'] >= 0 for x in exit_differences.values()):
            decision = 'rollback'
        candidates.append(dict(key=key, previous=value, current=p[key], current_runs=[r['id'] for r, _ in current],
            previous_runs=[r['id'] for r, _ in previous], start_m=float(grid[0]), end_m=float(grid[-1]),
            score_difference=difference, screening_margin=margin, exit=exit_differences, decision=decision,
            note='两组各至少两轮；2倍均值差标准误只作探索筛选，非显著性证明。出弯指标退步或不足时不继续加步。'))
    return candidates


def suggest(base, history):
    w = traffic_window(base)
    if quality(base) or w is None:
        return fallback(base, history)
    p = parameters(base)
    cohort = [r for r in history if compatible(base, r)]
    out = dict(mode='traffic_phase_search', status='hold', suggestion=None, comparisons=[], excluded=[],
        confidence='diagnostic', predicted_improvement=None,
        window={k: v for k, v in w.items() if k != 'rows'}, diagnosis=dict(samples=len(w['rows'])),
        focus='自动聚焦红绿灯停车前最后一个已行驶弯道，同时检查出弯、制动、等待与恢复。',
        phases=phases(base, w), phase_history=[], response=lag_profile(cohort))
    for r in sorted(cohort, key=lambda r: r['id'], reverse=True):
        old = traffic_window(r)
        if old is None or (old['start_index'], old['end_index']) != (w['start_index'], w['end_index']):
            continue
        out['phase_history'].append(dict(id=r['id'], phases=phases(r, old), parameters=parameters(r)))
        if r['id'] == base['id']:
            continue
        pair = compare_windows(old, w)
        if pair:
            changed = sorted(k for k in set(p) | set(parameters(r)) if p.get(k) != parameters(r).get(k))
            pair.update(id=r['id'], changed_parameters=changed, comparable_feedback=True)
            out['comparisons'].append(pair)
    repeats = [c for c in out['comparisons'] if not c['changed_parameters'] and c['comparable_speed']]
    out['repeatability'] = dict(pairs=len(repeats), run_ids=[c['id'] for c in repeats],
        max_observed_relative_change=max([abs(c['relative_change']) for c in repeats], default=None),
        note='相同参数的同段实测差异；少量重复只能显示波动，不能当成置信区间或因果证据。')
    # Do not extend a multiplier change solely because one curved fragment
    # improved: the exit and braking may worsen. No fixed 10% continue gate.
    changed_keys = sorted({k for c in out['comparisons'] for k in c['changed_parameters']})
    out['identifiability'] = dict(observed_changed_keys=changed_keys,
        untested_keys=[k for k in ('prediction_s', 'heading_gain', 'lookahead', 'steering_right_scale') if k not in changed_keys])
    out['replicated_comparisons'] = repeated_parameter_evidence(base, cohort, w)
    out['reason'] = '已按故障阶段重新对照；现有样本不足以分离参数效果与轮间波动，不把单次评分变化当成继续加倍率的依据。'
    response = out['response']; brake = out['phases']['brake']
    out['brake_tracking_gap'] = bool(brake and brake['neutral_steering_fraction'] > .9 and abs(brake['yaw_change_deg'] or 0) > 5)
    out['structural_note'] = ('制动段转向指令基本归零，但航向仍明显变化。寻迹参数只作用于停车前；调整它不能恢复制动段的方向闭环。' if out['brake_tracking_gap'] else '制动与等待只做诊断，不加入寻迹参数拟合。')
    # A bounded identification experiment, never a claimed fitted optimum.
    # Do not repeatedly increase an unvalidated prediction horizon.
    if (p.get('tracking_method') == 'predictive_pp' and response['status'] == 'observed'
            and response['improvement_vs_zero'] > .2 and response['near_best_range_s'][0] > p['prediction_s']+.02
            and 'prediction_s' not in changed_keys and p['prediction_s'] < .10
            and w['lateral_rmse_m'] > .06):
        step = min(.02, .10-p['prediction_s'])
        s = bounded_change(p, 'prediction_s', 1, step/max(abs(p['prediction_s']), .001))
        if s:
            out.update(status='exploration_candidate', confidence='unvalidated_experiment', suggestion=dict(s,
                basis='先仅增加0.02秒预测时间，检验出弯纠偏是否过晚。延迟扫描不能直接换算最优预测时间；此候选尚未验证，制动段失去方向闭环仍需单独处理。'),
                reason='误差仍明显且多轮响应关联显示滞后：提供一个有明确假设的小步辨识试验，避免因固定10%门槛永久停调。')
    for c in sorted(out['replicated_comparisons'], key=lambda c: max(c['previous_runs']), reverse=True):
        if c['decision'] == 'hold':
            continue
        key = c['key']; direction = math.copysign(1, p[key]-c['previous'])
        if c['decision'] == 'rollback':
            direction *= -1
        fraction = min(.02, abs(p[key]-c['previous'])/max(abs(p[key]), .001))
        s = bounded_change(p, key, direction, fraction)
        if s:
            out.update(status='local_candidate', confidence='replicated_observation', suggestion=dict(s,
                basis=('重复单项对照的同段评分差超过轮间波动筛选幅度，且出弯未显示退步；继续最多2%。' if c['decision'] == 'continue' else '重复单项对照的弯道与出弯均未改善，向旧值回退最多2%。')+'仍是观测关联，需下一轮验证。'),
                reason='已使用重复轮次、共同距离和出弯指标计算单项候选。')
            break
    out['validation_plan'] = ['保持速度、左右倍率及其他参数不变，仅试这一项。',
        '比较同一弯道共同距离的横偏/航向，以及出弯进入制动时的误差；不同阶段不合成一个平均分掩盖退步。',
        '新参数重复至少两轮，并与旧参数重复轮对照；不足时显示不确定，不自动连续加步。',
        '制动期间航向变化单独列出，不把制动失败归因成寻迹参数改善或恶化。']
    return out
