"""Offline check of the force-controlled stroke numbers (robot.yaml force_strokes:).

  python3 test/test_force_strokes.py     (from ros_ws/src/makeup_robot)

Simulated cheek: no force until the bristle tip passes the real face surface, which is
`offset` past the surface the camera saw (Dec 8 21:08: right cheek ~+2 cm, left ~+2.5 cm
because the brush is ~2.3 cm shorter than robot.yaml says), then a spring (bristles + the
spring-loaded holder) plus noise. Checks: contact held near 1.5 N, never past 8 N, gives up
when there is no face, and the PI keeps contact when the cheek curves away mid-stroke.
"""
import os
import random
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
from makeup_robot.force_control import ForcePI   # noqa: E402

cfg = yaml.safe_load(open(os.path.join(HERE, '..', 'config', 'robot.yaml')))['force_strokes']
before, past = cfg['start_before_m'], cfg['max_past_m']
pi_cfg = dict(cfg, max_depth_m=before + past)
READ_S = cfg['settle_s'] + 0.45      # settle + a short straight move + planning, per reading



def run(offset, k, noise, start_off):
    """One stroke: search from start_off (m vs camera surface), then 3 pieces."""
    pi = ForcePI(dict(cfg, max_depth_m=past - start_off))
    surface = offset - start_off              # real face, in search depth (m)
    force = lambda d: max(0.0, (d - surface) * k) + random.gauss(0, noise)  # noqa: E731
    peak, status, n = 0.0, 'search', 0
    while status == 'search' and n < 80:
        f = force(pi.depth)
        peak = max(peak, f)
        _, status = pi.step(f)
        n += 1
    true_f = (pi.depth - surface) * k
    found = start_off + pi.depth              # where contact was held (m vs camera surface)
    # stroke: the cheek curves 4 mm away over 3 pieces; one PI fix after each piece
    touching = 0
    for piece in range(3):
        surface += 0.004 / 3                  # the camera surface is off by up to 4 mm along it
        f = force(pi.depth)
        peak = max(peak, f)
        if f < cfg['contact_n']:              # lost contact: search-sized step back in (job_queue)
            pi.depth = min(pi.depth + cfg['search_step_m'], pi.cfg['max_depth_m'])
        else:
            pi.correct(f)
        touching += (pi.depth - surface) * k > 0.0
    print(f'  face {offset * 1000:+.0f} mm, {k} N/m, start {start_off * 1000:+.0f} mm: {status} after '
          f'{n} readings (~{n * READ_S:.0f} s), true force {true_f:.1f} N, peak {peak:.1f} N, '
          f'touching after {touching}/3 pieces')
    assert status == 'held' and abs(true_f - cfg['target_n']) < 1.2 and peak < 8.0 and touching >= 2
    return n, found


random.seed(2)
first, later = [], []
# noise: the Dec 8 pan log read 0.33-0.51 N before contact (~0.1 N); 0.3-0.6 N here is pessimistic
for offset, k, noise in [(-0.003, 1000, 0.3), (0.018, 1000, 0.3), (0.025, 600, 0.6),
                         (0.025, 2000, 0.3), (0.030, 1200, 0.3)]:
    n1, found = run(offset, k, noise, -before)                                       # first stroke
    n2, _ = run(offset + random.uniform(-0.004, 0.004), k, noise,
                max(-before, found - cfg['reuse_margin_m']))                         # next stroke
    first.append(n1); later.append(n2)

pi = ForcePI(pi_cfg)
status, n = 'search', 0
while status == 'search':
    _, status = pi.step(random.gauss(0, 0.5))
    n += 1
print(f'no face: {status} at {(pi.depth - before) * 1000:+.0f} mm after {n} readings')
assert status == 'no_contact'
print(f'OK: first stroke search {min(first) * READ_S:.0f}-{max(first) * READ_S:.0f} s, '
      f'later strokes {min(later) * READ_S:.0f}-{max(later) * READ_S:.0f} s')
