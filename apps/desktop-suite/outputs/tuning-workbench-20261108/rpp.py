"""Lightweight regulated pure pursuit; no ROS, online planning or state.

Uses an interpolated, speed-dependent carrot and a lateral-acceleration speed
limit with a forward braking envelope. This is not the Nav2 plugin; obstacle
and mission-stop handling remain with the existing mapped-route controller.
"""
import math
import numpy as np


def carrot(path, distances, index, pose, lookahead):
    location = min(float(distances[-1]), float(distances[index])+lookahead)
    j = min(len(path)-1, int(np.searchsorted(distances, location)))
    if j == 0:
        point = path[0, :2]
    else:
        span = distances[j]-distances[j-1]
        fraction = 1. if span <= 1e-12 else (location-distances[j-1])/span
        point = path[j-1, :2]+fraction*(path[j, :2]-path[j-1, :2])
    dx, dy = point-pose[:2]
    lateral = -math.sin(pose[2])*dx+math.cos(pose[2])*dy
    curvature = 2*lateral/max(.04, dx*dx+dy*dy)
    return j, float(curvature), point.tolist()


def regulated_target(path, distances, index, curvature, speed, remaining, cfg):
    """Desired speed before the existing acceleration/deceleration ramp.

    v_curve = sqrt(a_lateral / |curvature|).
    v_now <= sqrt(v_curve_ahead**2 + 2*a_deceleration*distance).
    The floor applies only to curve regulation, never endpoint stopping.
    Deceleration is a commanded target slope, NOT guaranteed physical braking.
    """
    nominal = cfg.turn_speed if abs(path[index, 4]) > .35 else cfg.straight_speed
    current_cap = max(cfg.rpp_min_speed,
                      math.sqrt(cfg.rpp_lateral_accel/max(abs(curvature), 1e-9)))
    target = min(nominal, current_cap)
    horizon = max(cfg.rpp_preview_distance,
                  max(0., speed)**2/(2*cfg.deceleration))
    stop = min(len(path), int(np.searchsorted(distances, distances[index]+horizon))+1)
    section = path[index:stop]
    caps = np.where(abs(section[:, 4]) > .35, cfg.turn_speed, cfg.straight_speed)
    curve_caps = np.maximum(cfg.rpp_min_speed,
        np.sqrt(cfg.rpp_lateral_accel/np.maximum(abs(section[:, 4]), 1e-9)))
    caps = np.minimum(caps, curve_caps)
    ahead = np.sqrt(caps*caps+2*cfg.deceleration*(distances[index:stop]-distances[index]))
    n = int(np.argmin(ahead))
    preview_cap = float(ahead[n])
    target = min(target, preview_cap)
    endpoint_cap = math.sqrt(2*cfg.deceleration*max(0., remaining-.03))
    target = min(target, endpoint_cap)
    return float(target), dict(curvature=float(curvature), nominal=float(nominal),
        curvature_cap=float(current_cap), preview_cap=preview_cap,
        limiting_distance=float(distances[index+n]-distances[index]),
        preview_distance=float(horizon), endpoint_cap=float(endpoint_cap),
        regulated_target=float(target), lateral_accel_limit=cfg.rpp_lateral_accel,
        policy='interpolated_pp_lateral_acceleration_braking_envelope_v1')


def measured_prediction(pose, speed, sample, seconds, enabled=True):
    """Short constant measured yaw-rate extrapolation; no steering-gain model.

    Use only a valid filtered IMU sample during forward motion. No route index,
    odometry or map transform is modified. Returning to seconds=0 disables it.
    """
    p = np.array(pose, dtype=float, copy=True)
    info = dict(model='measured_yaw_v1', active=False, requested_s=float(seconds),
                seconds=0., yaw_rate=None, reason='disabled')
    if not enabled or seconds <= 0:return p, info
    info['reason']='invalid_or_low_speed'
    rate=(sample or {}).get('filtered')
    if (not (sample or {}).get('valid') or rate is None or not math.isfinite(rate)
            or not math.isfinite(speed) or speed < .25):return p, info
    tau=min(.3,float(seconds));x,y,a=p;delta=rate*tau
    if abs(rate)<1e-6:
        p[:2]+=[speed*tau*math.cos(a),speed*tau*math.sin(a)]
    else:
        p[:2]+=[speed/rate*(math.sin(a+delta)-math.sin(a)),
                speed/rate*(math.cos(a)-math.cos(a+delta))]
    p[2]=math.atan2(math.sin(a+delta),math.cos(a+delta))
    info.update(active=True,seconds=tau,yaw_rate=float(rate),reason='active')
    return p,info
