"""World-frame palm twist -> limited joint velocities. Simulation studies only."""
import numpy as np
from model import ArmFrame, ik, solve_xyz, DOWN

SIDES = ('right', 'left')
SCALE = np.array([1., 1., 1., .2, .2, .2])
VCAP = .20       # experiment cap, rad/s, below every V2 model velocity limit
ACAP = 2.0       # reference slew bound, rad/s^2
PAD = .035       # reserved joint travel, rad
FRAMES = {s: ArmFrame(s) for s in SIDES}


def ready(side, limits):
    a = FRAMES[side]
    p = np.array([.2, 151.35 if a.left else -152.348, 223.4 if a.left else 224.4]) / 1000.
    q = solve_xyz(a.solver(p), DOWN, a.reflect_limits(np.asarray(limits)))
    if q is None:
        raise ValueError('No ready pose')
    return a.signs*q


def jacobian(side, q):
    a = FRAMES[side]
    j = ik.kinematics(0, a.signs*q)[2]
    # Under a reflection the angular velocity is an axial vector.
    return np.vstack((a.S @ j[:3], (-a.S if a.left else a.S) @ j[3:])) * a.signs


def velocity(side, q, twist, limits, previous, horizon, dt):
    q, twist, previous = map(np.asarray, (q, twist, previous))
    if (q.shape != (7,) or twist.shape != (6,) or previous.shape != (7,) or
            not np.isfinite(np.r_[q, twist, previous, dt]).all() or
            not 0 < dt <= .16 or horizon not in (.1, .12)):
        raise ValueError('invalid velocity sample')
    if np.linalg.norm(twist[:3]) > .01 or np.linalg.norm(twist[3:]) > .04:
        raise ValueError('outside simulation twist envelope')
    lo, hi = np.asarray(limits).T
    if np.any(q < lo+PAD) or np.any(q > hi-PAD):
        raise ValueError('joint position margin')
    j = jacobian(side, q)
    jw = SCALE[:, None]*j
    sv = np.linalg.svd(jw, compute_uv=False)
    if sv[-1] < .005 or sv[0]/sv[-1] > 120:
        raise ValueError('rank or condition')
    damping = .0005 + .015 * max(0., 1.-sv[-1]/.035)**2
    u = SCALE*twist
    raw = jw.T @ np.linalg.solve(jw @ jw.T + damping**2*np.eye(6), u)
    residual = np.linalg.norm(jw@raw-u)
    if not np.isfinite(raw).all() or residual > .12*max(np.linalg.norm(u), 1.e-9):
        raise ValueError('DLS residual')
    # Direction-preserving scaling. If slew and position intervals conflict,
    # reject both arms instead of continuing a previous nonzero velocity.
    low = np.maximum.reduce([(lo+PAD-q)/horizon, previous-ACAP*dt, np.full(7,-VCAP)])
    high = np.minimum.reduce([(hi-PAD-q)/horizon, previous+ACAP*dt, np.full(7,VCAP)])
    bound = np.where(raw > 0, high, low)
    scale = min(1., np.min(np.divide(bound, raw, out=np.ones(7), where=abs(raw)>1.e-12)))
    v = raw*scale
    if scale < .05 or np.any(v < low-1.e-9) or np.any(v > high+1.e-9):
        raise ValueError('velocity or acceleration bound')
    return v, dict(sigma=float(sv[-1]), condition=float(sv[0]/sv[-1]), damping=damping,
                   scale=float(scale), raw=raw.tolist(), limited=v.tolist(),
                   residual=(j@v-twist).tolist())
