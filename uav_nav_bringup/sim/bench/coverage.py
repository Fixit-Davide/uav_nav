"""Inspection coverage of a flown path (bench.py, for worlds that list parts to "inspect").

The structure's faces are sampled every STEP metres. A sample counts as inspected when the drone
was, at some point of its path, within MAX_RANGE of it, at most MAX_ANGLE off the face's normal,
with nothing in between (any static obstacle, the structure itself included): what a gimbal
camera that can point anywhere would have had in view, close enough and square enough to see
cracks. Not counted: samples on the ground, inside or against another obstacle (a column's top
under its cap beam), or at or above inspect_below (the deck's top, above the planner's ceiling).

Boxes may be turned about z; cylinders block the view as the box around them.
"""
import math

import numpy as np

STEP = 0.25
MAX_RANGE = 3.0
MIN_RANGE = 0.5
MAX_ANGLE = math.radians(60.0)
NUDGE = 0.02


def _rot(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _box(s):
    if s['type'] == 'box':
        return np.array(s['center'], float), s.get('yaw', 0.0), np.array(s['size'], float)
    r = s['radius']
    return np.array(s['center'], float), 0.0, np.array([2 * r, 2 * r, s['height']])


def face_samples(s):
    """Points (n, 3) and outward normals (n, 3) on the faces of a box static."""
    c, yaw, size = _box(s)
    R = _rot(yaw)
    pts, nrm = [], []
    for axis in range(3):
        u, v = [a for a in range(3) if a != axis]
        nu = max(1, int(round(size[u] / STEP)))
        nv = max(1, int(round(size[v] / STEP)))
        gu = (np.arange(nu) + 0.5) / nu * size[u] - size[u] / 2
        gv = (np.arange(nv) + 0.5) / nv * size[v] - size[v] / 2
        U, V = np.meshgrid(gu, gv, indexing='ij')
        for sign in (-1.0, 1.0):
            local = np.zeros((U.size, 3))
            local[:, u], local[:, v] = U.ravel(), V.ravel()
            local[:, axis] = sign * size[axis] / 2
            n = np.zeros(3)
            n[axis] = sign
            pts.append(local @ R.T + c)
            nrm.append(np.tile(R @ n, (U.size, 1)))
    return np.vstack(pts), np.vstack(nrm)


def inside_box(p, s, margin):
    """Mask of points p (n, 3) inside box static s grown by margin."""
    c, yaw, size = _box(s)
    local = (p - c) @ _rot(yaw)
    return np.all(np.abs(local) <= size / 2 + margin, axis=1)


def segment_hits_box(a, b, s):
    """Mask: the segments a[i] -> b[i] pass through box static s (slab test)."""
    c, yaw, size = _box(s)
    R = _rot(yaw)
    la, lb = (a - c) @ R, (b - c) @ R
    d = lb - la
    half = size / 2
    with np.errstate(divide='ignore', invalid='ignore'):
        t1 = (-half - la) / d
        t2 = (half - la) / d
    lo = np.where(d == 0, np.where(np.abs(la) <= half, -np.inf, np.inf), np.minimum(t1, t2))
    hi = np.where(d == 0, np.where(np.abs(la) <= half, np.inf, -np.inf), np.maximum(t1, t2))
    t_in = np.maximum(lo.max(axis=1), 0.0)
    t_out = np.minimum(hi.min(axis=1), 1.0)
    return t_in < t_out


def score(statics, inspect, path, inspect_below=None):
    """Coverage of the parts named in inspect from the path's positions (m, 3).

    Returns {'coverage', 'by_part': {group: share}, 'samples', 'view_m': median of each seen
    sample's closest view}."""
    names = set(inspect)
    pts, nrm, part = [], [], []
    for s in statics:
        if s['name'] not in names:
            continue
        p, n = face_samples(s)
        keep = p[:, 2] > 0.05
        if inspect_below is not None:
            keep &= ~((p[:, 2] >= inspect_below) & (n[:, 2] > 0.5))
        out = p + n * NUDGE
        for o in statics:
            if o is not s:
                keep &= ~inside_box(out, o, NUDGE)
        pts.append(p[keep])
        nrm.append(n[keep])
        part += [s['name']] * int(keep.sum())
    if not pts:
        return None
    P, N = np.vstack(pts), np.vstack(nrm)
    origin = P + N * NUDGE
    best = np.full(len(P), np.inf)
    path = np.asarray(path, float).reshape(-1, 3)
    for q in path:
        v = q - origin
        d = np.linalg.norm(v, axis=1)
        cos = np.einsum('ij,ij->i', v, N) / np.maximum(d, 1e-9)
        cand = np.nonzero((d <= MAX_RANGE) & (d >= MIN_RANGE) & (cos >= math.cos(MAX_ANGLE))
                          & (d < best))[0]
        if not len(cand):
            continue
        a = origin[cand]
        b = np.tile(q, (len(cand), 1))
        blocked = np.zeros(len(cand), bool)
        for o in statics:
            blocked |= segment_hits_box(a, b, o)
        seen = cand[~blocked]
        best[seen] = d[seen]
    seen = np.isfinite(best)
    groups = {}
    for name, ok in zip(part, seen):
        g = group(name)
        n, k = groups.get(g, (0, 0))
        groups[g] = (n + 1, k + int(ok))
    return {'coverage': round(float(seen.mean()), 3),
            'by_part': {g: round(k / n, 3) for g, (n, k) in sorted(groups.items())},
            'samples': int(len(P)),
            'view_m': round(float(np.median(best[seen])), 2) if seen.any() else None}


def group(name):
    """bridge_pier_2_col_1 -> columns, bridge_pier_0_cap -> caps, bridge_girder_1 -> girders."""
    if '_col_' in name:
        return 'columns'
    if name.endswith('_cap'):
        return 'caps'
    if 'girder' in name:
        return 'girders'
    if 'deck' in name:
        return 'deck'
    return name


def thin(path, spacing=0.2):
    """Positions at least spacing apart along the path (the scorer's cost is per position)."""
    out = []
    for p in path:
        if not out or math.dist(p, out[-1]) >= spacing:
            out.append(p)
    return out
