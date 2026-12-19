"""Offline check of the force PI controller against a simple simulated pan.

  python3 test/test_force_control.py     (from ros_ws/src/makeup_robot)

Simulated pan: no force until the bristles reach the powder (unknown height), then a
spring (bristles bending) of `stiffness` N/m, plus +-noise N. Prints the step log, and
checks that contact is held near the target and that it never goes past 8 N.
"""
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from makeup_robot.force_control import ForcePI   # noqa: E402

random.seed(1)
for contact_at, stiffness, noise in [(0.012, 400.0, 0.5), (0.030, 800.0, 0.8), (0.005, 250.0, 1.0)]:
    pi = ForcePI({})
    force = lambda d: max(0.0, (d - contact_at) * stiffness) + random.gauss(0, noise)
    peak, status, n = 0.0, 'search', 0
    while status == 'search' and n < 60:
        f = force(pi.depth)
        peak = max(peak, f)
        step, status = pi.step(f)
        n += 1
    f_held = (pi.depth - contact_at) * stiffness
    print(f'contact at {contact_at * 1000:.0f} mm, {stiffness:.0f} N/m: {status} after {n} readings, '
          f'depth {pi.depth * 1000:.1f} mm, true force {f_held:.1f} N, peak reading {peak:.1f} N')
    assert status == 'held' and abs(f_held - 3.0) < 2.0 and peak < 8.0
# no pan at all -> gives up
pi = ForcePI({})
status = 'search'
while status == 'search':
    _, status = pi.step(random.gauss(0, 0.5))
print('no pan:', status, f'at {pi.depth * 1000:.0f} mm')
assert status == 'no_contact'
print('OK')
