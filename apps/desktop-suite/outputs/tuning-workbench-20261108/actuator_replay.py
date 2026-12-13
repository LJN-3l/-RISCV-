"""Exact single-observation target/PWM reconstruction, without trajectory rollout.

The candidate reuses the recorded previous state. No candidate integral,
position, speed, or filter state is propagated into subsequent observations.
"""
import math
import numpy as np


MOTOR_KEYS = frozenset(('speed_kp', 'speed_ki', 'acceleration', 'deceleration',
    'forward_pwm', 'forward_min', 'startup_pwm', 'startup_boost_s'))
TARGET_KEYS = frozenset(('acceleration', 'deceleration', 'lookahead',
    'speed_lookahead_gain', 'prediction_s', 'steering_left_scale', 'steering_right_scale'))


def number(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def target_speed(run, row, values):
    """Rebuild Tracker's speed target from its actual pre-step state."""
    inp = row.get('tracking_input')
    required = ('pose', 'previous_steer', 'input_index', 'dt', 'measured_speed', 'previous_target_speed')
    if not isinstance(inp, dict) or not all(k in inp for k in required):return None
    if not all(number(inp[k]) for k in required if k != 'pose'):return None
    if inp['dt'] <= 0 or int(inp['input_index']) != inp['input_index']:return None
    if not isinstance(inp['pose'], (list, tuple)) or len(inp['pose']) != 3 or not all(map(number, inp['pose'])):return None
    try:path = np.asarray(run.get('route'), float)
    except (TypeError, ValueError):return None
    if path.ndim != 2 or len(path) < 2 or path.shape[1] < 5 or not np.isfinite(path).all():return None
    idx = int(inp['input_index'])
    if idx < 0 or idx >= len(path):return None
    cfg = run.get('_controller_config') or {}
    wb = cfg.get('wheelbase', .305)
    if not number(wb) or wb <= 0:return None
    pose = np.array(inp['pose'], float)
    distances = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1))]
    idx += int(np.argmin(np.linalg.norm(path[idx:idx+80, :2]-pose[:2], axis=1)))
    remaining = float(distances[-1]-distances[idx])
    if remaining < .18 and math.dist(pose[:2], path[-1, :2]) < cfg.get('end_tolerance', .12):return 0.
    speed = inp['measured_speed']; steer = inp['previous_steer']
    if values['tracking_method'] == 'predictive_pp':
        scale = values['steering_right_scale'] if steer < 0 else values['steering_left_scale']
        k = math.tan(steer/scale)/wb; d = max(0., speed)*values['prediction_s']
        x, y, a = pose; b = a+d*k
        pose = np.array([x+d*math.cos(a), y+d*math.sin(a), a] if abs(k) < 1e-9 else
                        [x+(math.sin(b)-math.sin(a))/k, y+(math.cos(a)-math.cos(b))/k,
                         math.atan2(math.sin(b), math.cos(b))])
    if values['tracking_method']=='rpp' and ((row.get('regulation') or {}).get('prediction',{}).get('model')=='measured_yaw_v1' or run.get('_rpp_measured_prediction')):
        from rpp import measured_prediction
        from scenario_fit import reconstructed_gyro_filtered
        sample=dict(row.get('gyro') or {});sample['filtered']=reconstructed_gyro_filtered(row,values)
        pose,_=measured_prediction(pose,speed,sample,values['prediction_s'],values.get('gyro_enabled',0))
    i = idx+int(np.argmin(np.linalg.norm(path[idx:idx+80, :2]-pose[:2], axis=1)))
    ld = values['lookahead']+values['speed_lookahead_gain']*max(0., speed)
    j = min(len(path)-1, int(np.searchsorted(distances, distances[i]+ld)))
    preview = path[i:min(len(path), j+15), 4]
    target = values['turn_speed'] if np.max(abs(preview)) > .35 else values['straight_speed']
    if values['tracking_method'] == 'rpp':
        from rpp import carrot, regulated_target
        from types import SimpleNamespace
        _, curvature, _ = carrot(path, distances, i, pose, ld)
        config = SimpleNamespace(**dict(rpp_lateral_accel=1.5, rpp_min_speed=.7, rpp_preview_distance=2., **{k:v for k,v in values.items() if not k.startswith('rpp_')}))
        for k in ('rpp_lateral_accel','rpp_min_speed','rpp_preview_distance'):
            setattr(config, k, values.get(k, getattr(config,k)))
        target, _ = regulated_target(path, distances, i, curvature, speed, remaining, config)
    target = min(target, math.sqrt(2*values['deceleration']*max(0., remaining-.03)))
    return max(0., float(np.clip(target, inp['previous_target_speed']-values['deceleration']*inp['dt'],
                                inp['previous_target_speed']+values['acceleration']*inp['dt'])))


def replay(run, row, values, *, recompute_target=False):
    """Rebuild one ForwardPWM.step, refusing missing or contradictory inputs."""
    def missing(reason):return dict(available=False, reason=reason, target=None, pwm=None, raw=None)
    data = row.get('speed_control')
    if not isinstance(data, dict) or not isinstance(data.get('input'), dict):return missing('missing_speed_control_input')
    inp = data['input']
    required = ('target', 'speed', 'now', 'dt', 'integral_before', 'started_before', 'was_moving_before')
    if not all(k in inp for k in required):return missing('incomplete_speed_control_input')
    if not all(number(inp[k]) for k in ('target', 'speed', 'now', 'dt', 'integral_before')):return missing('nonfinite_speed_control_input')
    if inp['dt'] <= 0 or not isinstance(inp['was_moving_before'], bool):return missing('invalid_speed_control_state')
    if inp['started_before'] is not None and not number(inp['started_before']):return missing('invalid_start_time')
    target = inp['target']
    if recompute_target:
        original = run.get('parameters', [{}])[-1].get('values', {})
        baseline = target_speed(run, row, original)
        target = target_speed(run, row, values)
        if baseline is None or target is None:return missing('missing_target_reconstruction_input')
        if abs(baseline-inp['target']) > 1e-6:return missing('tracker_target_differs_from_motor_input')
    neutral = (run.get('_controller_config') or {}).get('motor_neutral', 1500)
    if not number(neutral):return missing('invalid_neutral_pwm')
    if target <= 0:
        return dict(available=True, reason='neutral', target=target, pwm=int(neutral), raw=float(neutral), integral_after=0., saturated=False)
    speed = inp['speed']; started = inp['now'] if inp['started_before'] is None else inp['started_before']
    moving = inp['was_moving_before'] or speed > .06
    error = target-speed
    integral = float(np.clip(inp['integral_before']+error*inp['dt'], -1., 1.))
    raw = values['forward_pwm']+values['speed_kp']*error+values['speed_ki']*integral
    if speed > target+.04:
        integral = min(0., integral); raw = min(raw, values['forward_min']-1)
    if not moving and inp['now']-started < values['startup_boost_s']:
        raw = max(raw, values['startup_pwm'])
    pwm = int(np.clip(raw, neutral, values['forward_max']))
    return dict(available=True, reason='reconstructed', target=float(target), pwm=pwm, raw=float(raw),
        integral_after=integral, saturated=bool(raw < neutral or raw > values['forward_max']))


def compare_outputs(run, rows, base, values, key):
    """Output resolution only; every score of driving quality stays separate."""
    observed = []; originals = []; changed = []; targets = []; reasons = {}
    for row in rows:
        a = replay(run, row, base, recompute_target=key in TARGET_KEYS)
        b = replay(run, row, values, recompute_target=key in TARGET_KEYS)
        actual = (row.get('speed_control') or {}).get('output')
        if not a['available'] or not b['available'] or not number(actual):
            reason = a['reason'] if not a['available'] else b['reason'] if not b['available'] else 'missing_observed_pwm'
            reasons[reason] = reasons.get(reason, 0)+1; continue
        observed.append(actual); originals.append(a['pwm']); changed.append(b['pwm'])
        targets.append(abs(b['target']-a['target']))
    total = len(rows); n = len(originals)
    error = float(np.mean(np.abs(np.array(originals)-observed))) if n else None
    effects = np.abs(np.array(changed)-originals) if n else np.array([])
    coverage = n/total if total else 0.
    changed_fraction = float(np.sum(effects >= 1)/total) if total else 0.
    return dict(available_samples=n, missing_command_samples=total-n, missing_reasons=reasons,
        reconstructed_fraction=float(coverage), baseline_mae_pwm=error,
        pwm_effect=float(np.mean(effects)) if n else 0., changed_fraction=changed_fraction,
        target_effect_mps=float(np.mean(targets)) if n else None,
        eligible=bool(n >= 3 and coverage >= .8 and error is not None and error <= 1. and changed_fraction >= .15))
