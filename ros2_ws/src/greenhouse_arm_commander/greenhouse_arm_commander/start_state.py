"""Start state for MoveGroup requests (Phase 3 fix, live run p3a_try9).

The stow pose holds the lift ~0.4 mm below its lower limit (arm PID steady-state error under gravity in MuJoCo). MoveIt's
fix_start_state_bounds adapter accepts that for OMPL, but the ompl_chomp pipeline's CHOMP stage rejects it ("Start state violates joint
limits"), so every transit failed. Same rule as MoveIt's adapter: a start state outside the limits by at most `tol` is clamped onto the
limit; a larger excursion is a real fault and is refused (START_STATE_INVALID)."""
import numpy as np


def clamp_start_state(q, limits, tol):
    """q (n,), limits (n, 2) [lower, upper]. Returns (q_clamped, max_excess). max_excess > tol means: refuse, do not plan.
    max_excess is 0.0 when q is inside the limits."""
    q = np.asarray(q, dtype=float)
    lo, hi = np.asarray(limits, dtype=float)[:, 0], np.asarray(limits, dtype=float)[:, 1]
    excess = np.maximum(np.maximum(lo - q, q - hi), 0.0)
    worst = float(excess.max()) if excess.size else 0.0
    if worst > tol:
        return q.copy(), worst
    return np.clip(q, lo, hi), worst


def urdf_position_limits(urdf_xml):
    """{joint: (lower, upper)} of every revolute/prismatic joint with a <limit> in the URDF."""
    import xml.etree.ElementTree as ET
    out = {}
    for j in ET.fromstring(urdf_xml).findall("joint"):
        lim = j.find("limit")
        if j.get("type") in ("revolute", "prismatic") and lim is not None and lim.get("lower") is not None and lim.get("upper") is not None:
            out[j.get("name")] = (float(lim.get("lower")), float(lim.get("upper")))
    return out


def clamped_other_joints(js, limits, exclude, tol):
    """Joints NOT in `exclude` (the arm joints, set by the request) that are outside their limits by at most `tol`, clamped onto the limit.
    MoveIt takes these joints from the live state, and CHOMP's start check covers the WHOLE robot state (live run p3a_try10: the right
    blade read -1e-9 rad below 0 and every transit was refused). Larger excursions are left as they are (MoveIt reports them).
    Returns (names, positions)."""
    names, pos = [], []
    for n, q in sorted(js.items()):
        if n in exclude or n not in limits:
            continue
        lo, hi = limits[n]
        if (q < lo and lo - q <= tol) or (q > hi and q - hi <= tol):
            names.append(n)
            pos.append(min(max(q, lo), hi))
    return names, pos
