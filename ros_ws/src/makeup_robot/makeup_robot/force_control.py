"""Force-controlled brush loading on the blush pan (PI control on the wrist force sensor).

No ROS in here, so it can be tested offline (test/test_force_control.py).

The brush starts a little above the pan and is stepped down along its own axis. After
each step the arm holds still briefly and the averaged contact force F is read. A PI
controller turns the force error into the next step:

    e      = F_target - F            (N; positive = not pressing hard enough)
    I     += e
    step   = Kp * e + Ki * I         (m; positive = move further into the pan)
    step   = clamp(step, -max_step, +max_step)

Contact is "held" once |e| <= tol for `settle_count` readings in a row. Then the brush
rubs one small circle at that depth, the force is read again, and one PI correction is
made before the next circle, so pressure stays near the target even if the powder or
pan height varies. The 8 N force guard (Motion) stays on during every move, as a hard
stop above this controller.
"""
from dataclasses import dataclass, field

DEFAULTS = {
    'enabled': True,
    'target_n': 3.0,       # press this hard (N). UR e-series force reading is noisy (~1-2 N)
    'tol_n': 1.0,          # |F - target| within this = holding
    'kp': 0.0004,          # m per N   (in contact)
    'ki': 0.0001,          # m per N per reading (in contact)
    'i_limit': 10.0,       # anti-windup: |sum of errors| capped (N)
    'search_step_m': 0.002,  # free search: fixed step down until the force shows contact
    'contact_n': 1.0,      # a reading above this = bristles touching
    'max_step_m': 0.001,   # largest PI step once in contact (m): stiff pan -> small steps
    'start_above_m': 0.02, # start this far above the expected powder top
    'max_depth_m': 0.05,   # give up if no contact this far below the start
    'settle_s': 0.3,       # hold still this long before reading the force
    'settle_count': 2,     # readings in a row within tol = contact held
}


@dataclass
class ForcePI:
    cfg: dict = field(default_factory=dict)
    integral: float = 0.0
    depth: float = 0.0          # m below the start point (positive = deeper)
    in_tol: int = 0

    def __post_init__(self):
        self.cfg = {**DEFAULTS, **(self.cfg or {})}

    def step(self, force):
        """One control update from a force reading (N, magnitude).
        Returns (step_m, status): status 'search' | 'held' | 'no_contact'."""
        c = self.cfg
        err = c['target_n'] - force
        if force >= c['contact_n']:
            self.touched = True
        # "held" only after a real contact reading: noise near a light target (strokes on the
        # face, 1.5 N) must not count as contact. (Pan: tol range 2-4 N, always above contact_n.)
        touched = getattr(self, 'touched', False)
        self.in_tol = self.in_tol + 1 if (touched and abs(err) <= c['tol_n']) else 0
        if self.in_tol >= int(c['settle_count']):
            return 0.0, 'held'
        if force < c['contact_n'] and not getattr(self, 'touched', False):
            u = c['search_step_m']                      # not touching yet: fixed small steps
        else:
            self.touched = True                         # in contact: PI with small steps
            self.integral = max(-c['i_limit'], min(c['i_limit'], self.integral + err))
            u = c['kp'] * err + c['ki'] * self.integral
            u = max(-c['max_step_m'], min(c['max_step_m'], u))
        if self.depth + u > c['max_depth_m']:
            return 0.0, 'no_contact'
        self.depth = max(0.0, self.depth + u)
        return u, 'search'

    def correct(self, force):
        """One PI correction between rub circles (does not change 'held')."""
        c = self.cfg
        err = c['target_n'] - force
        self.integral = max(-c['i_limit'], min(c['i_limit'], self.integral + err))
        u = c['kp'] * err + c['ki'] * self.integral
        u = max(-c['max_step_m'], min(c['max_step_m'], u))
        u = min(u, c['max_depth_m'] - self.depth)
        self.depth = max(0.0, self.depth + u)
        return u
