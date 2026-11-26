"""Smooth joint curves through timed samples (path buffer upload).

The baked samples are ~0.1 s apart; joined by straight lines and sent every
10 ms, the arm's speed turned a corner at every sample (the controller's cubic
spline goes through every point it gets, so it kept the corners). Here each
moving stretch between holds is one C2 cubic spline (continuous speed and
acceleration), at rest where it meets a hold and at the path's ends; holds
(repeated joints, dwells) stay exactly flat, so the spline can't carry speed
through them.
"""

import numpy as np

HOLD_EPS = 1e-4          # rad: knots closer than this are the same pose
OVERSHOOT_RAD = np.radians(0.5)   # a joint may pass its stretch's knots by at most this


def _pieces(q, t):
    """[(start, end)] knot index ranges: moving stretches and holds."""
    n = len(q)
    same = [bool(np.max(np.abs(q[k + 1] - q[k])) < HOLD_EPS) for k in range(n - 1)]
    out = []
    k = 0
    while k < n - 1:
        j = k
        while j < n - 1 and same[j] == same[k]:
            j += 1
        out.append((k, j, same[k]))
        k = j
    return out


def resample(traj, times, out_times):
    """Joints at out_times (list of 6-lists) from knots traj at times."""
    from scipy.interpolate import CubicSpline
    q = np.asarray(traj, dtype=float).reshape(len(traj), -1)
    t = np.asarray(times, dtype=float).reshape(-1)
    ot = np.asarray(out_times, dtype=float).reshape(-1)
    out = np.empty((len(ot), q.shape[1]), dtype=float)
    out[:] = q[-1]
    if len(q) < 2:
        out[:] = q[0]
        return out.tolist()
    out[ot <= t[0]] = q[0]
    for a, b, hold in _pieces(q, t):
        m = (ot >= t[a]) & (ot <= t[b])
        if not np.any(m):
            continue
        if hold or b - a < 1:
            out[m] = q[a]
            continue
        ts, qs = t[a:b + 1], q[a:b + 1]
        if b - a == 1:
            # One hop: a smoothstep (at rest at both ends, like a clamped spline).
            u = (ot[m] - ts[0]) / max(1e-9, ts[1] - ts[0])
            s = u * u * (3.0 - 2.0 * u)
            out[m] = qs[0] + np.outer(s, qs[1] - qs[0])
            continue
        sp = CubicSpline(ts, qs, axis=0, bc_type="clamped")
        v = sp(ot[m])
        lo = qs.min(axis=0) - OVERSHOOT_RAD
        hi = qs.max(axis=0) + OVERSHOOT_RAD
        out[m] = np.clip(v, lo, hi)
    return out.tolist()
