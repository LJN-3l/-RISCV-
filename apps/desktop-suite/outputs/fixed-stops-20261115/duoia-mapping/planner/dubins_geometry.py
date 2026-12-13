"""Dubins analytic expansions for the lattice search (not a point shortcut).

Inspired by Nav2 Smac's analytic expansion design. The six Dubins words are
constructed from their circle geometry and checked with the same rectangle
footprint as the lattice. Reverse words have a constant gear; gear changes
remain explicit lattice cusps. This is not a full Reeds-Shepp solver.
"""
import math
import numpy as np


def words(start, goal, radius):
    """Yield (length, signed curvatures, positive lengths) in travel frame."""
    dx, dy = goal[0]-start[0], goal[1]-start[1]
    d = math.hypot(dx, dy)/radius
    theta = math.atan2(dy, dx)
    mod = lambda a: a % (2*math.pi)
    a, b = mod(start[2]-theta), mod(goal[2]-theta)
    sa, sb, ca, cb = math.sin(a), math.sin(b), math.cos(a), math.cos(b)
    cab = math.cos(a-b)
    candidates = []
    p2 = 2+d*d-2*cab+2*d*(sa-sb)
    if p2 >= -1e-10:
        t = math.atan2(cb-ca, d+sa-sb)
        candidates.append(((1,0,1), (mod(-a+t), math.sqrt(max(0,p2)), mod(b-t))))
    p2 = 2+d*d-2*cab+2*d*(-sa+sb)
    if p2 >= -1e-10:
        t = math.atan2(ca-cb, d-sa+sb)
        candidates.append(((-1,0,-1), (mod(a-t), math.sqrt(max(0,p2)), mod(-b+t))))
    p2 = -2+d*d+2*cab+2*d*(sa+sb)
    if p2 >= -1e-10:
        p = math.sqrt(max(0,p2)); t = math.atan2(-ca-cb,d+sa+sb)-math.atan2(-2,p)
        candidates.append(((1,0,-1), (mod(-a+t),p,mod(-b+t))))
    p2 = d*d-2+2*cab-2*d*(sa+sb)
    if p2 >= -1e-10:
        p = math.sqrt(max(0,p2)); t = math.atan2(ca+cb,d-sa-sb)-math.atan2(2,p)
        candidates.append(((-1,0,1), (mod(a-t),p,mod(b-t))))
    v = (6-d*d+2*cab+2*d*(sa-sb))/8
    if abs(v) <= 1:
        p = mod(2*math.pi-math.acos(v));t=mod(a-math.atan2(ca-cb,d-sa+sb)+p/2)
        candidates.append(((-1,1,-1),(t,p,mod(a-b-t+p))))
    v = (6-d*d+2*cab+2*d*(-sa+sb))/8
    if abs(v) <= 1:
        p = mod(2*math.pi-math.acos(v));t=mod(-a-math.atan2(ca-cb,d+sa-sb)+p/2)
        candidates.append(((1,-1,1),(t,p,mod(b-a-t+p))))
    return sorted((sum(lengths)*radius,tuple(k/radius for k in curves),
                   tuple(s*radius for s in lengths)) for curves,lengths in candidates)


def connect(grid, start, goal, radius=1.1, reverse=False, max_length=6., goal_gear=None):
    from geometry import integrate, wrap
    options=[]
    for sign in ([1,-1] if reverse else [1]):
        if goal_gear is not None and sign!=int(goal_gear):continue
        a=np.asarray(start,dtype=float).copy();b=np.asarray(goal,dtype=float).copy()
        if sign<0:a[2]+=math.pi;b[2]+=math.pi
        for length,curves,lengths in words(a,b,radius):
            if length<=max_length:
                options.append((length*(1 if sign>0 else 2.2),sign,curves,lengths))
    feasible=[]
    for cost,sign,curves,lengths in sorted(options):
        pose=tuple(start);parts=[(*pose,sign,sign*curves[0])]
        for curve,length in zip(curves,lengths):
            if length<1e-9:continue
            parts.extend((*integrate(pose,sign*s,sign*curve),sign,sign*curve)
                         for s in np.linspace(0,length,max(1,math.ceil(length/grid.cfg.path_spacing))+1)[1:])
            pose=parts[-1][:3]
        route=np.asarray(parts)
        if len(route)<2:continue
        # Reject numerical/geometry errors, never force-snap the last sample.
        if math.dist(route[-1,:2],goal[:2])>1e-6 or abs(wrap(route[-1,2]-goal[2]))>1e-6:continue
        if grid.clear(route):
            gaps=np.array([grid.gap(p) for p in route[::4]])
            wall_penalty=grid.cfg.clearance_cost*float(np.mean(np.maximum(0.,grid.cfg.preferred_clearance-gaps)))
            feasible.append((cost*(1+wall_penalty),route))
    return min(feasible,key=lambda x:x[0])[1] if feasible else None
