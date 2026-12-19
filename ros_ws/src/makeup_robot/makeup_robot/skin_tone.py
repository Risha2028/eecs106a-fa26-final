"""Skin tone from the face, and a blush shade for it.

Samples skin on both cheeks and the forehead (MediaPipe landmarks), converts to CIELAB and
computes the Individual Typology Angle, the standard skin-color measure in dermatology:

    ITA = atan((L* - 50) / b*) * 180 / pi        (L* lightness, b* yellowness)

    > 55 very light | 41..55 light | 28..41 intermediate | 10..28 tan | -30..10 brown | < -30 dark
    (Chardon et al. 1991; Del Bino et al. 2006)

Undertone from the hue angle h = atan2(b*, a*): more yellow (high h) = warm, more red = cool.

Lighting changes L* and b*. With a white reference in view (the white border of an ArUco tag)
the image is white-balanced on it first; without one the result depends on the room light.
Pure numpy/OpenCV, no ROS: offline test in test/test_skin_tone.py.
"""
import math

import numpy as np

# Landmark rings (MediaPipe face mesh, 468 points) around skin-only patches
PATCHES = {
    'right_cheek': [205, 50, 117, 118, 101, 36],      # face's own right: apple of the cheek
    'left_cheek': [425, 280, 346, 347, 330, 266],
    'forehead': [109, 10, 338, 337, 151, 108],
}

ITA_CLASSES = [            # (lower bound, name), highest first
    (55.0, 'very light'),
    (41.0, 'light'),
    (28.0, 'intermediate'),
    (10.0, 'tan'),
    (-30.0, 'brown'),
    (-1e9, 'dark'),
]

# Default shade per class and undertone (overridable in face_offsets.yaml: skin_tone.shades)
DEFAULT_SHADES = {
    'very light': {'cool': 'soft pink', 'warm': 'light peach'},
    'light': {'cool': 'rose pink', 'warm': 'peach'},
    'intermediate': {'cool': 'rose', 'warm': 'coral'},
    'tan': {'cool': 'mauve rose', 'warm': 'warm coral'},
    'brown': {'cool': 'berry', 'warm': 'terracotta'},
    'dark': {'cool': 'deep berry', 'warm': 'deep orange'},
}


def ita_class(ita):
    for lo, name in ITA_CLASSES:
        if ita > lo:
            return name
    return ITA_CLASSES[-1][1]


def white_balance(bgr, white_px, paper_value=235.0):
    """Scale each channel so the reference pixels (N x 3 BGR, white paper) read paper_value in
    every channel: neutral colour AND a fixed brightness, so neither the room light's colour nor
    the camera's exposure changes the result. Returns a float image in 0..1, or None if the
    reference is unusable."""
    ref = np.median(np.asarray(white_px, float).reshape(-1, 3), axis=0)
    if ref.min() < 60:                     # too dark to be white paper: don't trust it
        return None
    gain = paper_value / ref
    if gain.max() / gain.min() > 1.6 or gain.max() > 3.0:                   # a strongly coloured "white": probably not paper
        return None
    return np.clip(bgr.astype(np.float32) * gain / 255.0, 0, 1)


def patch_pixels(img, landmarks, ids):
    """Pixels inside the polygon of landmark ids (N x 3), shrunk 20% toward its centre so the
    sample stays on skin."""
    import cv2
    pts = np.asarray(landmarks, float)[ids]
    c = pts.mean(axis=0)
    pts = c + 0.8 * (pts - c)
    mask = np.zeros(img.shape[:2], np.uint8)
    cv2.fillPoly(mask, [np.round(pts).astype(np.int32)], 1)
    return img[mask > 0]


def lab_of(pixels01):
    """CIELAB (L* 0..100, a*, b*) of float BGR pixels in 0..1."""
    import cv2
    px = np.asarray(pixels01, np.float32).reshape(-1, 1, 3)
    return cv2.cvtColor(px, cv2.COLOR_BGR2LAB).reshape(-1, 3)


def estimate(bgr, landmarks, white_px=None, shades=None, warm_hue_deg=55.0, paper_value=235.0):
    """Skin tone of the face in a BGR image (uint8) with 468x2 pixel landmarks.

    Returns a dict: ita, L, a, b, hue, class, undertone, shade, white_balanced, n_pixels,
    per_patch {name: ita}; or None if too few skin pixels were found."""
    img = None
    if white_px is not None and len(white_px):
        img = white_balance(bgr, white_px, paper_value)
    balanced = img is not None
    if img is None:
        img = bgr.astype(np.float32) / 255.0
    labs, per = [], {}
    for name, ids in PATCHES.items():
        px = patch_pixels(img, landmarks, ids)
        if len(px) < 20:
            continue
        lab = lab_of(px)
        # drop shine (very bright) and shadow / hair (very dark) pixels
        lo, hi = np.percentile(lab[:, 0], [10, 90])
        lab = lab[(lab[:, 0] >= lo) & (lab[:, 0] <= hi)]
        if len(lab) < 10:
            continue
        m = np.median(lab, axis=0)
        per[name] = round(_ita(m[0], m[2]), 1)
        labs.append(lab)
    if not labs:
        return None
    lab = np.concatenate(labs)
    L, a, b = (float(v) for v in np.median(lab, axis=0))
    ita = _ita(L, b)
    hue = math.degrees(math.atan2(b, a))
    cls = ita_class(ita)
    undertone = 'warm' if hue >= warm_hue_deg else 'cool'
    table = shades or DEFAULT_SHADES
    shade = table.get(cls, {}).get(undertone) or DEFAULT_SHADES[cls][undertone]
    return {'ita': round(ita, 1), 'L': round(L, 1), 'a': round(a, 1), 'b': round(b, 1),
            'hue': round(hue, 1), 'class': cls, 'undertone': undertone, 'shade': shade,
            'white_balanced': balanced, 'n_pixels': int(len(lab)), 'per_patch': per}


def _ita(L, b):
    return math.degrees(math.atan2(L - 50.0, b if abs(b) > 1e-6 else 1e-6))


def describe(r):
    if r is None:
        return 'SKIN TONE: not enough skin pixels on the cheeks/forehead'
    wb = 'white-balanced on the tag' if r['white_balanced'] else 'NOT white-balanced (room light)'
    parts = ', '.join(f'{k} {v}' for k, v in r['per_patch'].items())
    return (f"SKIN TONE: ITA {r['ita']} deg -> {r['class']}, {r['undertone']} undertone "
            f"(L* {r['L']}, a* {r['a']}, b* {r['b']}; {parts}; {wb}) -> blush shade: {r['shade']}")
