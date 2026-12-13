"""Scenario-specific, auditable next-run experiments, never trajectory rollout.

Measured states remain fixed when inspecting command sensitivity. No predicted
position, lap time, or improvement is manufactured from these calculations.
"""
import math
import numpy as np
from local_fit import parameters, quality, bounded_change
from phase_fit import compatible, phase_metrics, event_time

FOCUSES = ('auto', 'traffic', 'turn')


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def geometry(r):
    path = np.asarray(r.get('route', []), float)
    if path.ndim != 2 or len(path) < 2 or path.shape[1] < 5:
        return None, None, []
    s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1))]
    kinds = np.where(abs(path[:, 4]) < .08, 0, np.sign(path[:, 4])).astype(int)
    edges = np.r_[0, np.flatnonzero(np.diff(kinds))+1, len(path)]
    turns = [dict(a=int(a), b=int(b-1), side=int(kinds[a])) for a, b in zip(edges[:-1], edges[1:])
             if kinds[a] and s[b-1]-s[a] >= .6]
    return path, s, turns


def usable(r):
    keys = ('t', 'lateral', 'heading_error_deg', 'steering', 'speed', 'target')
    return [x for x in r.get('records', []) if x.get('driving') and isinstance(x.get('index'), int)
            and isinstance(x.get('pose'), (list, tuple)) and len(x['pose']) == 3
            and all(isinstance(v, (int,float)) and math.isfinite(v) for v in x['pose'])
            and all(isinstance(x.get(k), (float, int)) and math.isfinite(x[k]) for k in keys)]


def make_window(r, rows, turn, s):
    if not rows:
        return None
    # Preserve a continuous latest fragment, never bridge a stop or regression.
    start = 0
    for i in range(1, len(rows)):
        if rows[i]['t']-rows[i-1]['t'] > .6 or rows[i]['index'] < rows[i-1]['index']:
            start = i
    rows = [dict(x, s=float(s[x['index']])) for x in rows[start:]]
    lat = np.array([x['lateral'] for x in rows]); hd = [x['heading_error_deg'] for x in rows]
    return dict(rows=rows, start_index=turn['a'], end_index=turn['b'], side=turn['side'],
        direction='left' if turn['side'] > 0 else 'right', start_m=rows[0]['s'], end_m=rows[-1]['s'],
        lateral_rmse_m=float(np.sqrt(np.mean(lat**2))), max_lateral_m=float(max(abs(lat))),
        heading_min_deg=float(min(hd)), heading_max_deg=float(max(hd)))


def window_for(r, focus):
    path, s, turns = geometry(r); rows = usable(r)
    if path is None or not rows:
        return None
    rows = [x for x in rows if 0 <= x['index'] < len(path)]
    if not rows:
        return None
    if focus == 'traffic':
        brake = event_time(r, 'fixed_light_brake')
        if brake is None:
            return None
        rows = [x for x in rows if x['t'] < brake]
        if not rows:
            return None
        reached = [t for t in turns if t['a'] <= rows[-1]['index']]
        if not reached:
            return None
        turn = reached[-1]
        # Last second includes the transition, not only a long arc's average.
        chosen = [x for x in rows if x['t'] >= brake-1.1 and x['index'] >= turn['a']]
    else:
        brake = event_time(r, 'fixed_light_brake')
        if brake is not None:
            rows = [x for x in rows if x['t'] < brake]
        if not rows:
            return None
        reached = [t for t in turns if t['a'] <= rows[-1]['index']]
        if not reached:
            return None
        turn = reached[-1]
        # Include the entry even if only one sample actually reaches the arc.
        chosen = [x for x in rows if s[x['index']] >= s[turn['a']]-1.0
                  and s[x['index']] <= min(s[turn['b']], s[rows[-1]['index']])]
    return make_window(r, chosen, turn, s)


def bounds(r, p):
    cfg = r.get('_controller_config', {})
    left = float(cfg.get('steering_limit', 400/1300))
    if 'steering_left_pwm' in p:
        left = (p['steering_left_pwm']-1500)/1300
    return float(cfg.get('wheelbase', .305)), left, (1500-p.get('steering_right_pwm', 1050))/1300


def reconstructed_gyro_filtered(row, values):
    """Re-evaluate one filter update at its logged prior state, not a rollout."""
    gyro=row.get('gyro') or {}; measured=gyro.get('filtered')
    tau=values.get('gyro_filter_tau',.06)
    if tau == gyro.get('filter_tau',.06):return measured
    if 'filter_updated' not in gyro:return None
    if not gyro['filter_updated']:return measured
    raw=gyro.get('raw'); previous=gyro.get('filter_previous')
    if not isinstance(raw,(int,float)) or not math.isfinite(raw):return None
    if previous is None:return raw
    dt=gyro.get('filter_dt')
    if not isinstance(previous,(int,float)) or not math.isfinite(previous):return None
    if not isinstance(dt,(int,float)) or not math.isfinite(dt) or dt <= 0:return None
    alpha=1. if tau <= 0 else -math.expm1(-dt/tau)
    return previous+alpha*(raw-previous)


def command(r, row, values):
    """Fixed measured state calculation, never a trajectory rollout.

    New logs carry the exact previous control state; legacy logs use observed
    steering as a proxy. Never reconstruct an enabled gyro loop without its
    logged input and sensor state.
    """
    path = np.asarray(r['route']); s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1))]
    inputs = row.get('tracking_input') or {}
    gyro = row.get('gyro') or {}
    if values.get('gyro_enabled', 0) and (not inputs or not gyro):return float('nan')
    pose = np.array(inputs.get('pose', row['pose']), float)
    steer = inputs.get('previous_steer', row['steering']); wb, left, right = bounds(r, values)
    speed = inputs.get('measured_speed', row['speed'])
    idx = max(0, min(inputs.get('input_index', row['index']), len(path)-1))
    if inputs:idx += int(np.argmin(np.linalg.norm(path[idx:idx+80, :2]-pose[:2], axis=1)))
    if values['tracking_method'] == 'predictive_pp':
        scale = values['steering_right_scale'] if steer < 0 else values['steering_left_scale']
        k = math.tan(steer/scale)/wb; d = max(0., speed)*values['prediction_s']; x, y, a = pose; b = a+d*k
        pose = np.array([x+d*math.cos(a), y+d*math.sin(a), a] if abs(k) < 1e-9 else
                        [x+(math.sin(b)-math.sin(a))/k, y+(math.cos(a)-math.cos(b))/k, wrap(b)])
    if values['tracking_method']=='rpp' and ((row.get('regulation') or {}).get('prediction',{}).get('model')=='measured_yaw_v1' or r.get('_rpp_measured_prediction')):
        from rpp import measured_prediction
        sample=dict(gyro);sample['filtered']=reconstructed_gyro_filtered(row,values)
        pose,_=measured_prediction(pose,speed,sample,values['prediction_s'],values.get('gyro_enabled',0))
    i = idx+int(np.argmin(np.linalg.norm(path[idx:idx+80, :2]-pose[:2], axis=1)))
    ld = values['lookahead']+values['speed_lookahead_gain']*max(0., speed)
    j = min(len(path)-1, int(np.searchsorted(s, s[i]+ld)))
    dx, dy = path[j, :2]-pose[:2]; lateral = -math.sin(pose[2])*dx+math.cos(pose[2])*dy
    if values['tracking_method'] == 'pid':
        dx, dy = path[i, :2]-pose[:2]; e = -math.sin(pose[2])*dx+math.cos(pose[2])*dy
        raw = math.atan(wb*path[i, 4])+values['heading_p_gain']*wrap(path[i, 2]-pose[2])+values['lateral_p_gain']*e
    else:
        raw = math.atan2(2*wb*lateral, max(.04, dx*dx+dy*dy))
        if values['tracking_method'] == 'predictive_pp':
            raw += values['heading_gain']*wrap(path[i, 2]-pose[2])
    if values['tracking_method'] == 'rpp':
        from rpp import carrot
        _, curvature, _ = carrot(path, s, i, pose, ld)
        raw = math.atan(wb*curvature)
    scaled = raw*(values['steering_right_scale'] if raw < 0 else values['steering_left_scale'])
    limited = float(np.clip(scaled, -right, left))
    hz = r.get('_controller_config', {}).get('control_hz', 30.)
    dt = inputs.get('dt', 1/hz)
    limited = float(np.clip(limited, steer-values['steering_rate']*dt, steer+values['steering_rate']*dt))
    if values.get('gyro_enabled', 0) and gyro.get('active') and gyro.get('valid') and speed >= .25:
        measured = reconstructed_gyro_filtered(row, values)
        if not isinstance(measured,(int,float)) or not math.isfinite(measured):return float('nan')
        scale = values['steering_right_scale'] if limited < 0 else values['steering_left_scale']
        reference = max(0.,speed)*math.tan(limited/scale)/wb
        correction = values['gyro_kp']*scale*wb/max(speed,.3)*(reference-measured)
        correction = float(np.clip(correction,-values['gyro_max_correction'],values['gyro_max_correction']))
        limited = float(np.clip(limited+correction,-right,left))
        limited = float(np.clip(limited,steer-values['steering_rate']*dt,steer+values['steering_rate']*dt))
    return limited


def sensitivity(r, w, candidates):
    p = parameters(r); rows = [x for x in w['rows'] if x.get('pose') is not None]
    if len(rows) < 3:
        return []
    baseline = np.array([command(r, x, p) for x in rows]); actual = np.array([x['steering'] for x in rows])
    if not np.isfinite(baseline).all():return []
    mae = float(np.mean(abs(baseline-actual))); out = []
    for proposal in candidates:
        if proposal is None:
            continue
        q = dict(p, **{proposal['key']: proposal['after']})
        changed = np.array([command(r, x, q) for x in rows]); delta = changed-baseline
        if not np.isfinite(changed).all():continue
        eligible = bool(mae < .04 and np.max(abs(delta)) >= .001)
        out.append(dict(**proposal, mean_command_delta_rad=float(np.mean(delta)),
            mean_absolute_delta_rad=float(np.mean(abs(delta))), max_absolute_delta_rad=float(np.max(abs(delta))),
            changed_fraction=float(np.mean(abs(delta) >= .001)), baseline_mae_rad=mae, eligible=eligible,
            t=[x['t'] for x in rows], baseline_command_rad=baseline.tolist(), candidate_command_rad=changed.tolist(),
            reason=('同状态指令确实变化；变化量小于重建误差，方向仍待实测。' if np.mean(abs(delta)) < mae else '同状态指令确实变化；不能据此预测下一轮轨迹。') if eligible else '重建误差过大或输出几乎不变，暂不提供该项一键候选。'))
    return out


def grid_score(w, grid):
    rows = w['rows']; distances = np.array([x['s'] for x in rows]); unique = np.unique(distances)
    if len(unique) < 3 or grid[0] < unique[0]-1e-8 or grid[-1] > unique[-1]+1e-8:
        return None
    intervals = np.clip(np.searchsorted(unique, grid, side='right')-1, 0, len(unique)-2)
    if np.max(unique[intervals+1]-unique[intervals]) > .6:
        return None
    def interp(key):
        vals = [np.mean([r[key] for r in rows if r['s'] == d]) for d in unique]
        return np.interp(grid, unique, vals)
    lat, heading, speed, target = [interp(k) for k in ('lateral', 'heading_error_deg', 'speed', 'target')]
    loss = (lat/.15)**2+.5*(np.radians(heading)/.25)**2+.25*((target-speed)/.30)**2
    return dict(score=float(loss.mean()), losses=loss.tolist(), mean_speed=float(speed.mean()),
                mean_target=float(target.mean()), lateral_rmse_m=float(np.sqrt(np.mean(lat**2))))


def compare_windows(old, new):
    lo = max(old['start_m'], new['start_m']); hi = min(old['end_m'], new['end_m'])
    if hi-lo < .25:
        return None
    grid = np.arange(math.ceil(lo/.1)*.1, hi+1e-6, .1)
    if len(grid) < 3:
        return None
    a, b = grid_score(old, grid), grid_score(new, grid)
    if a is None or b is None:
        return None
    return dict(start_m=float(grid[0]), end_m=float(grid[-1]), bins=len(grid), old=a, new=b,
        relative_change=float((b['score']-a['score'])/max(a['score'], 1e-9)),
        comparable_speed=abs(a['mean_speed']-b['mean_speed']) <= max(.2, .15*abs(a['mean_speed']))
                         and abs(a['mean_target']-b['mean_target']) <= .2)


def describe(r, w, focus, base_id):
    p = parameters(r); _, left, right = bounds(r, p); rows = w['rows']; metrics = phase_metrics(rows)
    saturated = [abs(x['steering']) >= (right if x['steering'] < 0 else left)-.003 for x in rows]
    metrics.update(start_m=w['start_m'], end_m=w['end_m'], peak_lateral_m=w['max_lateral_m'],
        steering_saturation_fraction=float(np.mean(saturated)))
    issues = []; proposals = []; preferred = None
    enough = len(rows) >= 3 and rows[-1]['t']-rows[0]['t'] >= .35 and w['end_m']-w['start_m'] >= .25
    ptype = p.get('tracking_method'); side = w['side']
    severe = w['max_lateral_m'] > .10 or max(abs(x['heading_error_deg']) for x in rows) > 8
    if focus == 'traffic':
        brake = event_time(r, 'fixed_light_brake'); wait = event_time(r, 'fixed_wait_green')
        braking = [x for x in r['records'] if x['t'] >= brake and (wait is None or x['t'] <= wait+1e-6)]
        bm = phase_metrics(braking)
        if bm and abs(bm['yaw_change_deg'] or 0) > 5 and bm['neutral_steering_fraction'] > .9:
            issues.append(f"制动期间指令归中，日志航向仍变化{bm['yaw_change_deg']:.1f}°；寻迹调参不能修复制动阶段的方向闭环。")
        metrics['brake'] = bm
        if ptype == 'predictive_pp':
            # Damping hypothesis: account for the ongoing corrective turn sooner.
            preferred = 'prediction_s'
            proposals.append(bounded_change(p, 'prediction_s', 1, .02/max(p['prediction_s'], .001)))
            proposals.append(bounded_change(p, 'heading_gain', -1, .02/max(p['heading_gain'], .001)))
        else:
            preferred = 'lookahead' if ptype in ('pure_pursuit','rpp') else 'heading_p_gain'
            proposals.append(bounded_change(p, preferred, 1 if ptype in ('pure_pursuit','rpp') else -1, .03))
        basis = '出弯纠偏后仍继续转动：试验提前预测正在发生的转向，检查是否减轻迟来的反向纠偏；不把估计延迟直接当预测时间。'
    else:
        # A heading correction can oppose the upcoming turn while correcting
        # heading legitimately. Test the balance, do not label it a sign bug.
        conflict = [x for x in rows if x['steering']*side < -.02 and x['lateral']*side < -.08
                    and x['heading_error_deg']*side > 5]
        metrics['entry_conflict_samples'] = len(conflict)
        if conflict and ptype in ('predictive_pp', 'pid'):
            preferred = 'heading_gain' if ptype == 'predictive_pp' else 'heading_p_gain'
            proposals.append(bounded_change(p, preferred, -1, .02/max(p[preferred], .001)))
            basis = '入弯前横偏在弯外，但航向纠偏与接下来弯向相反；小幅降低航向项，试验是否能更早建立入弯指令。不是判定转向符号错误。'
        else:
            preferred = 'lookahead' if ptype != 'pid' else 'lateral_p_gain'
            proposals.append(bounded_change(p, preferred, -1 if ptype != 'pid' else 1, .03))
            basis = '弯道存在明显横偏；单项试验缩短前视（横向P算法则增加横向项），检查弯道贴合与摆动是否改善。'
        proposals.append(bounded_change(p, 'lookahead', 1, .03))
        scale = 'steering_right_scale' if side < 0 else 'steering_left_scale'
        proposals.append(bounded_change(p, scale, 1, .03))
        if saturated[-1]:
            issues.append('末样本已到转向输出上限；继续增加该侧倍率无法增加该时刻输出，应检查入弯前的状态和指令建立时机。')
    sens = sensitivity(r, w, proposals) if enough else []
    selected = next((x for x in sens if x['key'] == preferred and x['eligible']), None)
    suggestion = None
    if enough and severe and selected:
        suggestion = {k: selected[k] for k in ('key', 'label', 'before', 'after', 'change_fraction', 'delta')}
        suggestion['basis'] = basis+' 同状态计算仅检查指令变化，未预测实际改善。'
        suggestion['step_mode'] = 'absolute'
    reason = ('可对该问题执行一项有明确假设的辨识试验。' if suggestion else
              '误差已较小，保持当前参数。' if not severe else
              '已定位问题，但有效片段/指令重建不足；需从该弯前约1米开始保留连续日志，不能给虚构的最优参数。')
    return dict(id=focus, title='红绿灯前出弯与停车' if focus == 'traffic' else '最后一个弯道及入弯',
        source_run=r['id'], current_run=r['id'] == base_id, status='experiment' if suggestion else 'diagnostic',
        reason=reason, metrics=metrics, suggestion=suggestion, issues=issues, sensitivity=sens,
        window={k: v for k, v in w.items() if k != 'rows'}, diagnosis=dict(samples=len(rows)))


def experiment_history(base, source, w, focus, cohort, proposal):
    out = dict(status='first_probe', reason='没有能确认该参数优劣的独立对照；候选是单项试验，不是回归最优值。')
    comparisons = []; windows = {}
    p = parameters(source)
    for old in sorted(cohort, key=lambda x: x['id'], reverse=True):
        if old['id'] >= source['id']:
            continue
        previous = window_for(old, focus)
        if previous is None or previous['start_index'] != w['start_index']:
            continue
        pair = compare_windows(previous, w)
        if not pair:
            continue
        windows[old['id']] = previous
        q = parameters(old); changed = sorted(k for k in set(p)|set(q) if p.get(k) != q.get(k))
        pair.update(id=old['id'], changed_parameters=changed, comparable_feedback=True)
        comparisons.append(pair)
    if proposal:
        key = proposal['key']
        tested = [c for c in comparisons if c['changed_parameters'] == [key] and c['comparable_speed']]
        if tested:
            c = tested[0]
            out.update(status='needs_repeat', compared_run=c['id'], relative_change=c['relative_change'],
                current_score=c['new']['score'], previous_score=c['old']['score'],
                reason='这项参数已试过；先重复当前值核验同段表现，避免未经验证连续加码。可选择另一问题查看独立候选。')
            original = proposal; proposal = None
            old_run = next(r for r in cohort if r['id'] == c['id']); old_values = parameters(old_run)
            current_group = [(r, window_for(r, focus)) for r in cohort if r['id'] <= source['id'] and parameters(r) == p]
            old_group = [(r, window_for(r, focus)) for r in cohort if r['id'] <= source['id'] and parameters(r) == old_values]
            current_group = [(r, x) for r, x in current_group if x and x['start_index'] == w['start_index']]
            old_group = [(r, x) for r, x in old_group if x and x['start_index'] == w['start_index']]
            out['current_repeats'] = len(current_group); out['previous_repeats'] = len(old_group)
            if len(current_group) >= 2 and len(old_group) >= 2:
                both = current_group+old_group
                lo = max(x['start_m'] for _, x in both); hi = min(x['end_m'] for _, x in both)
                grid = np.arange(math.ceil(lo/.1)*.1, hi+1e-6, .1)
                scores = [grid_score(x, grid) for _, x in both] if hi-lo >= .25 and len(grid) >= 3 else []
                if scores and all(x is not None for x in scores):
                    speeds = [x['mean_speed'] for x in scores]; targets = [x['mean_target'] for x in scores]
                    if max(speeds)-min(speeds) <= max(.2, .15*abs(np.mean(speeds))) and max(targets)-min(targets) <= .2:
                        n = len(current_group); a = np.array([x['score'] for x in scores[:n]]); b = np.array([x['score'] for x in scores[n:]])
                        difference = float(a.mean()-b.mean()); margin = float(2*np.sqrt(a.var(ddof=1)/len(a)+b.var(ddof=1)/len(b)))
                        out.update(score_difference=difference, noise_screen=margin, common_m=[float(grid[0]), float(grid[-1])],
                            reason='重复轮次采用共同距离评分与2倍均值差标准误筛选；这是探索依据，非因果证明。')
                        if abs(difference) > max(margin, .03*float(b.mean()), 1e-9):
                            direction = math.copysign(1, p[key]-old_values[key]) * (-1 if difference > 0 else 1)
                            step = min(abs(original['delta'])/2, abs(p[key]-old_values[key]))
                            next_step = bounded_change(p, key, direction, step/max(abs(p[key]), .001))
                            if next_step:
                                proposal = dict(next_step, step_mode='absolute', basis=out['reason']+('向旧值回退半步。' if difference > 0 else '沿改善方向试半步。'))
                                out['status'] = 'rollback' if difference > 0 else 'continue'
                        else:
                            out['status'] = 'inconclusive'
                            out['reason'] = '重复后的差异仍未超过轮间波动；停止叠加该参数，保留另一问题的独立候选，或补充其他参数对照。'
        elif comparisons:
            out.update(status='new_coordinate', reason='已有对照未证明当前参数方向有效；本次针对故障机制换一项试验，保留速度。')
    return out, comparisons, proposal


def suggest(base, history, focus='auto'):
    if focus not in FOCUSES:
        raise ValueError('未知调参场景')
    out = dict(mode='scenario_search', status='diagnostic', confidence='unvalidated_experiment',
        suggestion=None, scenarios=[], comparisons=[], issues=[], sensitivity=[],
        predicted_improvement=None, selected_focus='turn', focus='按实际故障位置选择一项试验；两类问题分别保留。',
        experiment_state=dict(status='insufficient', reason='暂无可用片段'),
        validation_plan=['一次只应用所选问题的一项候选；另一个问题的候选不同时下发。',
                         '保留速度，用相同路线与参数重复记录该片段；分别比较入弯、出弯和制动，不能用平均分掩盖某段退步。',
                         '指令敏感度不是车辆轨迹仿真；制动归中与硬件转向上限可能需要单独处理。'])
    if quality(base):
        out['reason'] = quality(base); return out
    cohort = [r for r in history if compatible(base, r)]
    contexts = {}
    for kind in ('turn', 'traffic'):
        source = base; w = window_for(source, kind)
        if w is None and kind == 'traffic':
            source = next((r for r in sorted(cohort, key=lambda x: x['id'], reverse=True)
                           if window_for(r, kind) is not None), None)
            if source:
                w = window_for(source, kind)
        if w is None:
            out['scenarios'].append(dict(id=kind, title='红绿灯前出弯与停车' if kind == 'traffic' else '最后一个弯道及入弯',
                source_run=base['id'], current_run=True, status='not_reached', metrics={},
                reason='本轮尚未覆盖此阶段，暂无相同地图/路线/版本/速度的历史片段。'))
            continue
        card = describe(source, w, kind, base['id'])
        trial, pairs, candidate = experiment_history(base, source, w, kind, cohort, card['suggestion'])
        if candidate:
            checked = sensitivity(source, w, [candidate])
            if not checked or not checked[0]['eligible']:
                candidate = None
                card['reason'] = '本次试验方向在固定实测状态下几乎不改变输出，或重建误差过大；不下发无作用的候选。'
            elif trial['status'] in ('continue','rollback'):
                card['sensitivity'] = checked
                card['reason'] = trial['reason']
        elif trial['status'] in ('needs_repeat', 'inconclusive'):
            card['reason'] = trial['reason']
        if parameters(source) != parameters(base):
            candidate = None
            card['reason'] = '保留历史问题诊断；历史片段参数与本轮不同，不能叠加旧候选。'
        card['suggestion'] = candidate; card['status'] = 'experiment' if candidate else 'diagnostic'
        card['experiment_state'] = trial
        out['scenarios'].append(card); contexts[kind] = (card, pairs)
    chosen = focus if focus != 'auto' else ('traffic' if event_time(base, 'fixed_light_brake') is not None else 'turn')
    out['selected_focus'] = chosen
    if chosen not in contexts:
        out['reason'] = '所选阶段暂无有效数据；另一张问题卡保留已有诊断。'; return out
    card, pairs = contexts[chosen]
    out.update({k: card[k] for k in ('suggestion', 'issues', 'sensitivity', 'window', 'diagnosis', 'experiment_state')})
    out['comparisons'] = pairs; out['source_run'] = card['source_run']
    out['reason'] = card['reason'] if card['suggestion'] or card['experiment_state']['status'] != 'needs_repeat' else card['experiment_state']['reason']
    out['status'] = 'exploration_candidate' if card['suggestion'] else 'diagnostic'
    return out
