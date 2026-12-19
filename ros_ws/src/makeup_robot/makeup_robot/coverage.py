"""Blush coverage: how much color a cheek has gained, and what to do next.

No ROS in here (like look_geometry.py), so the same code runs in the
coverage_monitor node and in offline tests (test/test_coverage.py).

Measuring (one camera image at the camera/look pose):
  1. Each planned blush stroke (3D surface line in base_link, from
     /stroke_markers) is projected into today's color image and widened to the
     brush width -> the painted region. Strokes are grouped by cheek: the one
     nearer MediaPipe landmark 205 is the subject's RIGHT cheek, 425 the LEFT.
  2. Color is compared in CIELAB a* (green <-> red/pink). Blush raises a*.
  3. Lighting changes are cancelled by subtracting the forehead's a*
     (landmark 151, never gets blush): rel = a*(cheek) - a*(forehead).
  4. delta = median rel now - median rel before any blush (the baseline).
     frac  = share of cheek pixels pinker than 90% of the bare cheek was.
             (bare skin ~0.10, fully covered -> 1.0)

Deciding (once per pass, see plan_next_pass):
  * A cheek is done when its delta reaches the target AND the two cheeks are
    within even_tol of each other (the lighter one is brought up to the darker,
    since blush can't be taken off).
  * Extra strokes for a cheek = remaining delta / measured gain per stroke
    (a proportional controller), clamped to 1..max_extra_strokes.
  * Brush loading is inferred: if a pass added almost no color to a cheek,
    the brush is empty -> reload (dab) before the next pass. If it still adds
    nothing after a reload, stop that cheek (pan empty or brush not touching).
"""
import math

import numpy as np

LM_RIGHT_CHEEK, LM_LEFT_CHEEK = 205, 425        # apple of each cheek (subject's right/left)
LM_RIGHT_BONE, LM_LEFT_BONE = 116, 345          # cheekbone (for the fallback region)
LM_FOREHEAD = 151                               # middle of the forehead
SIDES = ('right', 'left')

DEFAULTS = {
    'target_delta': 5.0,          # a* units the cheek should gain (TUNE after a manual swatch)
    'even_tol': 2.0,              # cheeks may differ by this much (a* units)
    'min_gain_per_pass': 0.8,     # less than this in a pass = brush probably empty
    'default_gain_per_stroke': 1.0,   # guess before anything is measured
    'max_extra_strokes': 3,       # per cheek per pass
    'max_passes': 4,              # extra passes after the planned look
    'brush_width_m': 0.02,        # painted width of one stroke
    'dark_L': 10, 'bright_L': 96,     # ignore shadow / glare pixels (L* 0..100)
}


def to_lab(bgr):
    """Float CIELAB (L* 0..100, a*/b* in their real units; no 8-bit rounding)."""
    import cv2
    return cv2.cvtColor(bgr.astype(np.float32) / 255.0, cv2.COLOR_BGR2LAB)


# ---------------------------------------------------------------------------
# Regions
# ---------------------------------------------------------------------------
def project_points(P_base, T_base_color, K):
    """Nx3 base_link points -> (Nx2 pixels, N depths) in the color image."""
    P = np.asarray(P_base, dtype=float).reshape(-1, 3)
    R, t = T_base_color[:3, :3], T_base_color[:3, 3]
    pc = (P - t) @ R              # = R^T (p - t), camera frame
    z = pc[:, 2]
    px = (pc @ np.asarray(K).T)[:, :2] / np.maximum(z[:, None], 1e-6)
    return px, z


def stroke_side(px, landmarks):
    """'right' or 'left' (subject's) cheek for a stroke given in pixels."""
    c = np.nanmean(px, axis=0)
    L = np.asarray(landmarks)
    dr = np.linalg.norm(c - L[LM_RIGHT_CHEEK])
    dl = np.linalg.norm(c - L[LM_LEFT_CHEEK])
    return 'right' if dr <= dl else 'left'


def stroke_masks(strokes_base, T_base_color, K, shape, landmarks, brush_width_m):
    """Painted region of each cheek from the planned strokes.

    strokes_base: list of Nx3 surface lines in base_link (blush strokes only,
    in plan order). Returns ({'right': mask, 'left': mask}, [side per stroke])."""
    import cv2
    h, w = shape[:2]
    masks = {s: np.zeros((h, w), np.uint8) for s in SIDES}
    sides = []
    for line in strokes_base:
        px, z = project_points(line, T_base_color, K)
        ok = z > 0.05
        if ok.sum() < 2:
            sides.append(None)
            continue
        px, z = px[ok], z[ok]
        side = stroke_side(px, landmarks)
        sides.append(side)
        width_px = max(3, int(round(float(K[0][0]) * brush_width_m / float(np.median(z)))))
        cv2.polylines(masks[side], [np.round(px).astype(np.int32)], False, 255, width_px)
    return masks, sides


def fallback_masks(landmarks, shape, start=-0.15, end=0.95, half_width=0.35):
    """Cheek regions straight from landmarks (same sweep line as auto_look),
    for when no planned strokes are available."""
    import cv2
    h, w = shape[:2]
    L = np.asarray(landmarks, dtype=float)
    masks = {}
    for side, (c_id, e_id) in zip(SIDES, ((LM_RIGHT_CHEEK, LM_RIGHT_BONE),
                                          (LM_LEFT_CHEEK, LM_LEFT_BONE))):
        c, e = L[c_id], L[e_id]
        ax = e - c
        n = np.array([-ax[1], ax[0]]) * half_width
        a, b = c + start * ax, c + end * ax
        poly = np.round([a + n, b + n, b - n, a - n]).astype(np.int32)
        m = np.zeros((h, w), np.uint8)
        cv2.fillPoly(m, [poly], 255)
        masks[side] = m
    return masks


def forehead_mask(landmarks, shape):
    """Disc on the middle of the forehead, sized from the face."""
    import cv2
    L = np.asarray(landmarks, dtype=float)
    r = 0.12 * np.linalg.norm(L[LM_RIGHT_CHEEK] - L[LM_LEFT_CHEEK])
    m = np.zeros(shape[:2], np.uint8)
    cv2.circle(m, tuple(int(v) for v in np.round(L[LM_FOREHEAD])), max(3, int(r)), 255, -1)
    return m


# ---------------------------------------------------------------------------
# Measuring
# ---------------------------------------------------------------------------
def region_stats(lab, cheek_masks, fh_mask, cfg=None, baseline=None):
    """Color statistics per cheek. With a baseline (from an earlier call),
    also delta and frac (see module docstring)."""
    cfg = {**DEFAULTS, **(cfg or {})}
    Lc, A = lab[:, :, 0], lab[:, :, 1].astype(np.float32)
    usable = (Lc > cfg['dark_L']) & (Lc < cfg['bright_L'])
    fh = A[(fh_mask > 0) & usable]
    if fh.size < 20:
        raise RuntimeError('forehead not visible (needed as the color reference)')
    fh_med = float(np.median(fh))
    out = {'forehead_a': fh_med}
    for side, m in cheek_masks.items():
        vals = A[(m > 0) & usable] - fh_med
        if vals.size < 50:
            out[side] = None
            continue
        s = {'rel_median': float(np.median(vals)), 'rel_p90': float(np.percentile(vals, 90)),
             'pixels': int(vals.size)}
        if baseline and baseline.get(side):
            b = baseline[side]
            s['delta'] = s['rel_median'] - b['rel_median']
            s['frac'] = float(np.mean(vals > b['rel_p90']))
        out[side] = s
    return out


# ---------------------------------------------------------------------------
# Deciding
# ---------------------------------------------------------------------------
def plan_next_pass(cur, prev, strokes_last, state, cfg=None):
    """Decide the next pass from the latest coverage.

    cur, prev: {'right': delta, 'left': delta} (prev = 0.0 after the baseline;
               a side may be None if it has no strokes / wasn't measured)
    strokes_last: {'right': n, 'left': n} strokes run on each cheek since prev
    state: dict kept by the caller between passes ({} at first); holds the
           low-gain counts and the gain-per-stroke estimates
    Returns {'done': bool, 'reload': bool, 'extra': {side: n},
             'status': {side: text}, 'goal': float}
    """
    cfg = {**DEFAULTS, **(cfg or {})}
    sides = [s for s in SIDES if cur.get(s) is not None]
    low = state.setdefault('low_gain', {s: 0 for s in SIDES})
    gps = state.setdefault('gain_per_stroke', {s: None for s in SIDES})
    stopped = state.setdefault('stopped', set())
    if not sides:
        return {'done': True, 'reload': False, 'extra': {}, 'goal': None,
                'status': {'all': 'no cheek measured'}}

    goal = max(cfg['target_delta'], max(cur[s] for s in sides) - cfg['even_tol'])
    out = {'done': True, 'reload': False, 'extra': {}, 'status': {}, 'goal': goal}
    for s in sides:
        n_last = int(strokes_last.get(s, 0) or 0)
        gain = cur[s] - (prev.get(s) or 0.0)
        if n_last > 0:
            if gain < cfg['min_gain_per_pass']:
                low[s] += 1
            else:
                low[s] = 0
                gps[s] = gain / n_last
        need = goal - cur[s]
        if need <= 0:
            out['status'][s] = f'done (delta {cur[s]:.1f} >= goal {goal:.1f})'
            continue
        if s in stopped:
            out['status'][s] = 'stopped earlier'
            continue
        if low[s] >= 2:
            stopped.add(s)
            out['status'][s] = ('STOPPED: no color added even after reloading '
                                '(blush pan empty, or the brush is not touching)')
            continue
        if low[s] == 1:
            out['reload'] = True
        per = gps[s] or cfg['default_gain_per_stroke']
        n = int(min(cfg['max_extra_strokes'], max(1, math.ceil(need / max(per, 1e-3)))))
        out['extra'][s] = n
        out['done'] = False
        out['status'][s] = (f'needs {need:.1f} more -> {n} stroke(s)'
                            + (' after reloading (last pass added only '
                               f'{gain:.1f})' if low[s] == 1 else ''))
    return out
