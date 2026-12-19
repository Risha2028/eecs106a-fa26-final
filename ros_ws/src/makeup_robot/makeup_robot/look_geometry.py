"""Turn a look drawn on the iPad into brush-tip poses on the real face.

No ROS in here, so the same code runs in the face_geometry node and in
offline tests on recorded bags (see test/test_look_on_bag.py).

Pipeline for one camera snapshot:
  1. MediaPipe Face Mesh finds 468 landmarks in the color image.
  2. Each drawn point was anchored to the reference face (the image shown on the
     iPad) as "triangle of landmarks + barycentric weights". Re-applying those
     weights to today's landmarks moves the drawing with the face.
  3. The depth image is re-projected into the color camera, so every color
     pixel gets a depth -> 3D point in the color optical frame -> base_link.
  4. A plane fit (PCA) over nearby depth points gives the surface normal; the
     brush tip points into the face along it, pressed in by `press_depth`.
"""
import json

import numpy as np
from scipy.spatial import Delaunay

# Default settings per product. press_depth = how far past the surface the tip
# is commanded (the spring-loaded holder absorbs the rest); spacing = distance
# between waypoints along a stroke.
PRODUCT_DEFAULTS = {
    'blush': {'press_depth': 0.003, 'spacing': 0.004, 'approach': 0.04},
    'lipstick': {'press_depth': 0.001, 'spacing': 0.002, 'approach': 0.03},
}


# ---------------------------------------------------------------------------
# Reference face and anchoring
# ---------------------------------------------------------------------------
def load_json(path):
    with open(path, encoding='utf-8') as f:
        return json.load(f)


class LandmarkAnchor:
    """Anchor 2D points to a face by its landmarks (piecewise-affine warp).

    The reference landmarks are triangulated once; a point is stored as the
    triangle it falls in plus barycentric weights. On a new face, the same
    triangle's landmarks and weights give the corresponding pixel.
    """

    def __init__(self, ref_landmarks):
        self.ref = np.asarray(ref_landmarks, dtype=float)
        self.tri = Delaunay(self.ref)

    def anchor(self, points):
        pts = np.asarray(points, dtype=float).reshape(-1, 2)
        simplex = self.tri.find_simplex(pts)
        ok = simplex >= 0
        bary = np.zeros((len(pts), 3))
        if ok.any():
            T = self.tri.transform[simplex[ok]]
            b = np.einsum('nij,nj->ni', T[:, :2, :], pts[ok] - T[:, 2, :])
            bary[ok] = np.column_stack([b, 1 - b.sum(axis=1)])
        return simplex, bary, ok

    def project(self, simplex, bary, ok, landmarks):
        lm = np.asarray(landmarks, dtype=float)
        out = np.full((len(simplex), 2), np.nan)
        verts = self.tri.simplices[simplex[ok]]
        out[ok] = np.einsum('nk,nkd->nd', bary[ok], lm[verts])
        return out


def detect_landmarks(bgr, face_mesh):
    """468x2 pixel landmarks from a BGR image, or None. face_mesh is a
    mediapipe.solutions.face_mesh.FaceMesh instance (created by the caller).

    MediaPipe only finds faces that are roughly upright in the image. A head
    lying on the table can look sideways or upside down to the camera, so if
    the image as-is has no face, it is tried turned 90, 180 and 270 deg, and the
    landmarks are turned back into the original image's pixels."""
    import cv2
    h, w = bgr.shape[:2]
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    turns = [
        (None, lambda x, y: (x, y)),
        (cv2.ROTATE_90_CLOCKWISE, lambda x, y: (y, h - 1 - x)),
        (cv2.ROTATE_180, lambda x, y: (w - 1 - x, h - 1 - y)),
        (cv2.ROTATE_90_COUNTERCLOCKWISE, lambda x, y: (w - 1 - y, x)),
    ]
    # Upright: take it as before. Turned: D10 01:29 the first turned hit (90 deg) put the dark
    # cheek's landmarks near the eye (ITA 37/58 instead of ~15, strokes by the eye); the 00:33 run
    # (found upright) read it right. So try every turn and keep the most upright fit: eye line
    # level and both eyes above the mouth in the turned image.
    best = None
    for code, back in turns:
        img = rgb if code is None else cv2.rotate(rgb, code)
        res = face_mesh.process(img)
        if not res.multi_face_landmarks:
            continue
        ih, iw = img.shape[:2]
        raw = np.array([(p.x * iw, p.y * ih) for p in res.multi_face_landmarks[0].landmark])
        pts = np.array([back(x, y) for x, y in raw])
        turn = {None: 0, cv2.ROTATE_90_CLOCKWISE: 90,
                cv2.ROTATE_180: 180, cv2.ROTATE_90_COUNTERCLOCKWISE: 270}[code]
        if code is None:
            detect_landmarks.last_turn = 0
            return pts
        eye_r, eye_l, mouth = raw[33], raw[263], raw[13]
        tilt = abs(np.degrees(np.arctan2(eye_l[1] - eye_r[1], eye_l[0] - eye_r[0])))
        tilt = min(tilt, 360 - tilt)
        score = -tilt - (90.0 if mouth[1] < max(eye_r[1], eye_l[1]) else 0.0)
        if best is None or score > best[0]:
            best = (score, turn, pts)
    if best is not None:
        detect_landmarks.last_turn = best[1]
        return best[2]
    return None


def auto_look(landmarks, strokes_per_cheek=3, spread=0.16, start=-0.15, end=0.95,
              n_points=12, lips=False, lip_outline_ids=None):
    """Classic blush planned from face landmarks alone (no drawing needed).

    Each cheek gets `strokes_per_cheek` parallel sweeps along the line from the
    apple of the cheek (landmark 205 / 425) up toward the cheekbone (116 / 345).
    `start`/`end` are fractions of that line, `spread` is the gap between sweeps
    as a fraction of its length. Points are in the pixel frame of `landmarks`,
    so pass the reference landmarks to get a look in the same format the iPad sends.
    """
    L = np.asarray(landmarks, dtype=float)
    strokes = []
    for c_id, e_id in ((205, 116), (425, 345)):
        c, e = L[c_id], L[e_id]
        ax = e - c
        perp = np.array([-ax[1], ax[0]]) / np.linalg.norm(ax)
        offsets = np.linspace(-1, 1, strokes_per_cheek) if strokes_per_cheek > 1 else [0.0]
        for o in offsets:
            off = o * spread * np.linalg.norm(ax) * perp
            a, b = c + start * ax + off, c + end * ax + off
            pts = [a + t * (b - a) for t in np.linspace(0, 1, n_points)]
            strokes.append({'product': 'blush', 'points': np.round(pts, 1).tolist()})
    if lips:
        upper = [61, 185, 40, 39, 37, 0, 267, 269, 270, 409, 291]
        upper_in = [78, 191, 80, 81, 82, 13, 312, 311, 310, 415, 308]
        lower = [291, 375, 321, 405, 314, 17, 84, 181, 91, 146, 61]
        lower_in = [308, 324, 318, 402, 317, 14, 87, 178, 88, 95, 78]
        for out_ids, in_ids in ((upper, upper_in), (lower, lower_in)):
            mid = (L[out_ids] + L[in_ids]) / 2      # a line through the middle of each lip
            strokes.append({'product': 'lipstick', 'points': np.round(mid, 1).tolist()})
    return {'version': 1, 'source': 'auto', 'strokes': strokes}


# ---------------------------------------------------------------------------
# Depth
# ---------------------------------------------------------------------------
def register_depth(depth_m, K_depth, K_color, T_color_from_depth, color_shape,
                   z_min=0.1, z_max=1.5):
    """Re-project a depth image into the color camera (z-buffered).

    T_color_from_depth maps points in the depth optical frame into the color
    optical frame. Returns an HxW float32 depth image aligned to color (0 = none).
    """
    H, W = depth_m.shape
    v, u = np.mgrid[0:H, 0:W]
    z = depth_m.ravel()
    ok = (z > z_min) & (z < z_max)
    x = (u.ravel()[ok] - K_depth[0, 2]) * z[ok] / K_depth[0, 0]
    y = (v.ravel()[ok] - K_depth[1, 2]) * z[ok] / K_depth[1, 1]
    P = np.column_stack([x, y, z[ok]]) @ T_color_from_depth[:3, :3].T + T_color_from_depth[:3, 3]
    Hc, Wc = color_shape[:2]
    uc = np.round(K_color[0, 0] * P[:, 0] / P[:, 2] + K_color[0, 2]).astype(int)
    vc = np.round(K_color[1, 1] * P[:, 1] / P[:, 2] + K_color[1, 2]).astype(int)
    inb = (uc >= 0) & (uc < Wc) & (vc >= 0) & (vc < Hc) & (P[:, 2] > 0)
    reg = np.full((Hc, Wc), np.inf, np.float32)
    np.minimum.at(reg, (vc[inb], uc[inb]), P[inb, 2].astype(np.float32))
    reg[np.isinf(reg)] = 0
    return reg


def face_depth(reg, landmarks, ids=(1, 4, 5, 6, 8, 9, 151, 168, 195, 197)):
    vals = []
    for i in ids:
        u, v = int(landmarks[i][0]), int(landmarks[i][1])
        win = reg[max(0, v - 6):v + 7, max(0, u - 6):u + 7]
        vals += list(win[win > 0])
    return float(np.median(vals)) if vals else None


def deproject(px, z, K):
    return np.array([(px[0] - K[0, 2]) * z / K[0, 0], (px[1] - K[1, 2]) * z / K[1, 1], z])


def depth_at(reg, px, z_ref, r=8, tol=0.08):
    """Median depth near pixel px, keeping only values near the face depth
    (so a point at the face's edge can't pick up the wall behind it)."""
    u, v = int(round(px[0])), int(round(px[1]))
    win = reg[max(0, v - r):v + r + 1, max(0, u - r):u + r + 1]
    vals = win[(win > 0) & (np.abs(win - z_ref) < tol)]
    return float(np.median(vals)) if len(vals) >= 5 else None


def surface_patch(reg, px, z, K, radius_m, z_ref, tol=0.08):
    """3D points (color optical frame) within ~radius_m of pixel px."""
    r = max(3, int(radius_m * K[0, 0] / z))
    u, v = int(round(px[0])), int(round(px[1]))
    v0, u0 = max(0, v - r), max(0, u - r)
    win = reg[v0:v + r + 1, u0:u + r + 1]
    vv, uu = np.nonzero((win > 0) & (np.abs(win - z_ref) < tol))
    zz = win[vv, uu]
    pts = np.column_stack([(uu + u0 - K[0, 2]) * zz / K[0, 0],
                           (vv + v0 - K[1, 2]) * zz / K[1, 1], zz])
    c = deproject(px, z, K)
    return pts[np.linalg.norm(pts - c, axis=1) < radius_m]


def resample(points, spacing):
    """Evenly spaced points along a polyline (metric units)."""
    P = np.asarray(points, dtype=float)
    if len(P) < 2:
        return P
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
    s = np.concatenate([[0], np.cumsum(seg)])
    if s[-1] < 1e-9:
        return P[:1]
    n = max(2, int(np.ceil(s[-1] / spacing)) + 1)
    t = np.linspace(0, s[-1], n)
    return np.column_stack([np.interp(t, s, P[:, k]) for k in range(P.shape[1])])


# ---------------------------------------------------------------------------
# Look -> brush-tip poses
# ---------------------------------------------------------------------------
# Blush keep-out (MediaPipe face mesh contours): no blush point closer than keep_out_mm
# to the lips or eyes, so a slightly-off face fit or an iPad drawing can't paint them.
LIPS_OUTER = [61, 146, 91, 181, 84, 17, 314, 405, 321, 375, 291, 409, 270, 269, 267, 0,
              37, 39, 40, 185]
EYE_R = [33, 7, 163, 144, 145, 153, 154, 155, 133, 173, 157, 158, 159, 160, 161, 246]
EYE_L = [362, 382, 381, 380, 374, 373, 390, 249, 263, 466, 388, 387, 386, 385, 384, 398]


def _inside(poly, p):
    """Point-in-polygon (ray casting), poly: Nx2."""
    x, y, inside = p[0], p[1], False
    for (x1, y1), (x2, y2) in zip(poly, np.roll(poly, -1, axis=0)):
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


def keep_out_mask(px, landmarks, margin_px):
    """True for each pixel point that is inside, or within margin_px of, the lips or an eye."""
    L = np.asarray(landmarks, dtype=float)[:, :2]
    bad = np.zeros(len(px), dtype=bool)
    for ids in (LIPS_OUTER, EYE_R, EYE_L):
        poly = L[ids]
        for i, p in enumerate(px):
            if not bad[i] and (_inside(poly, p)
                               or np.min(np.linalg.norm(poly - p, axis=1)) < margin_px):
                bad[i] = True
    return bad


def longest_run(ok):
    """Keep only the longest stretch of consecutive True values (a stroke cut by the
    keep-out stays one piece instead of jumping across the lips or an eye)."""
    ok = np.asarray(ok, dtype=bool)
    best, cur, best_end = 0, 0, -1
    for i, v in enumerate(ok):
        cur = cur + 1 if v else 0
        if cur > best:
            best, best_end = cur, i
    out = np.zeros_like(ok)
    if best:
        out[best_end - best + 1:best_end + 1] = True
    return out


def plan_look(look, reference, landmarks, reg, K_color, T_base_color,
              products=None, normal_radius=0.012, min_points=15, tool_roll_deg=0.0,
              keep_out_mm=15.0, blush_shift_mm=0.0):
    """Plan every stroke of a look on today's face.

    Returns a list of dicts, one per drawn stroke, in drawing order:
      product, tip_Ts (4x4 poses in base_link, z into the face), approach_T,
      retreat_T, surface (Nx3), normals (Nx3), dropped (points that fell off
      the face or had no depth), length_m
    Strokes with fewer than 2 usable points are returned with tip_Ts = [].
    """
    products = {**PRODUCT_DEFAULTS, **(products or {})}
    anchor = LandmarkAnchor(reference['landmarks'])
    z_face = face_depth(reg, landmarks)
    if z_face is None:
        raise RuntimeError('No depth on the face (is the head within 0.1-1.5 m?)')
    R_bc, t_bc = T_base_color[:3, :3], T_base_color[:3, 3]
    cam_origin = t_bc
    spin_ref = R_bc[:, 0]   # camera "image right" in base: keeps the brush spin steady
    roll = np.radians(tool_roll_deg)   # turn the tool about its own axis (180 = camera on the other side)

    plans = []
    for st in look['strokes']:
        prod = st.get('product', 'blush')
        cfg = products.get(prod, products['blush'])
        simplex, bary, ok = anchor.anchor(st['points'])
        px = anchor.project(simplex, bary, ok, landmarks)
        if prod == 'blush' and blush_shift_mm and ok.any():
            # whole stroke toward the nose tip (MediaPipe 1) by blush_shift_mm on the face:
            # less reach out to the temple (D9: wrist bent hard, near the tray / singular poses).
            # A dict {right: mm, left: mm} = per cheek, the face's own right = landmark 205 side.
            c = px[ok].mean(axis=0)
            mm = blush_shift_mm
            if isinstance(mm, dict):
                right = (np.linalg.norm(c - np.asarray(landmarks[205][:2], float))
                         < np.linalg.norm(c - np.asarray(landmarks[425][:2], float)))
                mm = float(mm.get('right' if right else 'left', 0.0))
            d = np.asarray(landmarks[1][:2], dtype=float) - c
            if mm and np.linalg.norm(d) > 1e-6:
                px = px + (K_color[0, 0] * float(mm) / 1000.0 / z_face) * d / np.linalg.norm(d)
        n_in = int(ok.sum())
        if prod == 'blush' and keep_out_mm:
            margin_px = K_color[0, 0] * keep_out_mm / 1000.0 / z_face
            ok = ok & ~keep_out_mask(px, landmarks, margin_px)
            ok = longest_run(ok)   # never bridge a gap: that line would cross the keep-out
        cut_keepout = n_in - int(ok.sum())
        pts3, dropped = [], int((~ok).sum())
        cut_depth = 0
        for p in px[ok]:
            z = depth_at(reg, p, z_face)
            if z is None:
                dropped += 1
                cut_depth += 1
                continue
            pts3.append(R_bc @ deproject(p, z, K_color) + t_bc)
        plan = {'product': prod, 'width_mm': st.get('width_mm'), 'tip_Ts': [],
                'dropped': dropped, 'surface': np.zeros((0, 3)), 'normals': np.zeros((0, 3)),
                'n_points': len(px), 'cut_keepout': cut_keepout, 'cut_depth': cut_depth, 'cut_patch': 0}
        if len(pts3) < 2:
            plans.append(plan)
            continue
        pts3 = resample(pts3, cfg['spacing'])

        surf, nrm = [], []
        for p in pts3:
            pc = np.linalg.solve(R_bc, p - t_bc)                 # back to camera frame
            pxl = K_color @ pc
            patch = surface_patch(reg, pxl[:2] / pxl[2], pc[2], K_color, normal_radius, z_face)
            if len(patch) < min_points:
                plan['cut_patch'] += 1
                continue
            patch = patch @ R_bc.T + t_bc
            c = patch.mean(axis=0)
            n = np.linalg.svd(patch - c, full_matrices=False)[2][2]
            if np.dot(n, cam_origin - c) < 0:
                n = -n
            surf.append(p - np.dot(p - c, n) * n)
            nrm.append(n)
        if len(surf) < 2:
            plan['dropped'] += len(pts3)
            plans.append(plan)
            continue
        surf, nrm = np.array(surf), np.array(nrm)
        # light smoothing of normals along the stroke (depth noise)
        nrm = np.array([nrm[max(0, i - 2):i + 3].mean(axis=0) for i in range(len(nrm))])
        nrm /= np.linalg.norm(nrm, axis=1, keepdims=True)

        tips = []
        for s, n in zip(surf, nrm):
            z_ax = -n
            x_ax = spin_ref - np.dot(spin_ref, z_ax) * z_ax
            x_ax /= np.linalg.norm(x_ax)
            x_ax = np.cos(roll) * x_ax + np.sin(roll) * np.cross(z_ax, x_ax)
            T = np.eye(4)
            T[:3, :3] = np.column_stack([x_ax, np.cross(z_ax, x_ax), z_ax])
            T[:3, 3] = s - cfg['press_depth'] * n
            tips.append(T)
        approach = tips[0].copy()
        approach[:3, 3] = surf[0] + cfg['approach'] * nrm[0]
        retreat = tips[-1].copy()
        retreat[:3, 3] = surf[-1] + cfg['approach'] * nrm[-1]
        plan.update(tip_Ts=tips, approach_T=approach, retreat_T=retreat, surface=surf,
                    normals=nrm, length_m=float(np.sum(np.linalg.norm(np.diff(surf, axis=0), axis=1))))
        plans.append(plan)
    return plans


# MediaPipe face-mesh landmarks used for the head box
LM_NOSE, LM_FOREHEAD, LM_CHIN, LM_RIGHT_EDGE, LM_LEFT_EDGE = 1, 10, 152, 234, 454


def head_box(reg, landmarks, K_color, T_base_color, dims=None, margin=0.02, gap=0.01):
    """Collision box for the back of the head, placed from today's face.

    dims = measured head size in m: {'depth': nose tip to back of head,
    'width': ear to ear, 'height': chin to top of head}. The box starts `gap`
    behind the plane through the two side edges of the face (near the ears), so
    cheeks and lips in front of it stay reachable, and ends `margin` past the
    back of the head. It is `margin` bigger than the head on every other side.
    Axes: x = into the head (horizontal), y = across, z = up.
    Returns dict(center, R, size, guessed) in base_link (guessed = landmarks
    with no depth reading, placed at a typical depth instead), or None if
    there is no depth on the face at all.
    """
    dims = dims or {}
    z_face = face_depth(reg, landmarks)
    if z_face is None:
        return None
    R_bc, t_bc = T_base_color[:3, :3], T_base_color[:3, 3]
    # Depth often misses at the steep sides of the head, so a point without a
    # reading falls back to a typical depth relative to the face (in camera z):
    # the face edges sit a few cm behind the face's middle.
    fallback_dz = {LM_NOSE: -0.02, LM_FOREHEAD: 0.0, LM_CHIN: 0.0,
                   LM_RIGHT_EDGE: 0.05, LM_LEFT_EDGE: 0.05}
    pts, guessed = {}, []
    for i, dz in fallback_dz.items():
        px = landmarks[i][:2]
        z = depth_at(reg, px, z_face, r=12, tol=0.15)
        if z is None:
            z = z_face + dz
            guessed.append(i)
        pts[i] = R_bc @ deproject(px, z, K_color) + t_bc
    nose, top, chin = pts[LM_NOSE], pts[LM_FOREHEAD], pts[LM_CHIN]
    right, left = pts[LM_RIGHT_EDGE], pts[LM_LEFT_EDGE]
    across = left - right
    # Which way the head lies, from chin -> forehead (works upright or face-up on
    # the table). Upright: box kept level, pointing from the camera to the nose
    # (the edge depth is noisy on the steep sides of the head, which tilted the box
    # when it was taken from the edge points). Lying on its back (chin -> forehead
    # mostly horizontal): the face looks straight up, so the box points straight
    # down and its 'up' is the chin -> forehead direction along the table.
    head_up = top - chin
    lying = np.linalg.norm(head_up) > 1e-6 and abs(head_up[2]) < 0.5 * np.linalg.norm(head_up)
    if lying:
        out = np.array([0.0, 0.0, 1.0])
        up = head_up.copy()
        up[2] = 0.0
        up /= np.linalg.norm(up)
    else:
        up = np.array([0.0, 0.0, 1.0])
        out = t_bc - nose
        out[2] = 0.0
        if np.linalg.norm(out) < 1e-6:
            out = np.cross(across, up)
        out /= np.linalg.norm(out)
    into = -out
    edges_mid = 0.5 * (left + right)
    # box front, measured from the nose: behind the face edges, clamped to a
    # sensible 4-10 cm in case the edge depth is off
    front = float(np.clip(np.dot(edges_mid - nose, into), 0.04, 0.10)) + gap
    back = float(dims.get('depth', front + 0.14)) + margin       # back of the head, from the nose
    depth = max(back - front, 0.05)
    width = float(dims.get('width', np.linalg.norm(across))) + 2 * margin
    if 'height' in dims:
        height = float(dims['height']) + 2 * margin
        uc = np.dot(chin, up) + float(dims['height']) / 2
    else:
        height = float(abs(np.dot(top - chin, up))) + 2 * margin + 0.05   # + top of the head
        uc = 0.5 * np.dot(top + chin, up) + 0.025
    center = nose + into * (front + depth / 2)
    center = center + (uc - np.dot(center, up)) * up            # centred chin -> top of head
    R = np.column_stack([into, np.cross(up, into), up])
    return {'center': center, 'R': R, 'size': np.array([depth, width, height]),
            'guessed': guessed}
