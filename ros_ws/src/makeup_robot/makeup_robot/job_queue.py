#!/usr/bin/env python3
"""Job queue ("the brain") for the makeup routine: runs the look drawn on the iPad.

Built on lab 5's UR7e_CubeGrasp: a list of jobs, run one at a time, where each
job's result callback starts the next (execute_jobs). Jobs are tuples:

  ('joints', positions, slowdown)  move to a joint configuration (MoveIt RRT)
  ('wait', seconds)                pause (e.g. let the camera see the tag)
  ('plan_look',)                   ask face_geometry for every stroke of the look
  ('stroke', k)                    approach -> zero F/T -> guarded stroke -> retreat
  ('tool_change', product)         pause until someone swaps the tool, then
                                   `ros2 service call /makeup/continue std_srvs/srv/Trigger`
  ('move_pose', wrist_pose)        move wrist_3_link to a pose (IK + RRT)
  ('cartesian', wrist_poses, guarded)  straight-line path through poses
  ('zero_ft',)                     re-zero the force/torque sensor
  ('dab',)                         dip the brush in the blush
  ('toggle_grip',)                 open/close the gripper

Routine:
  look -> plan the whole look (MediaPipe, no tag) -> for each drawn stroke, in order:
     [tool change if the product changed] [dab if blush] stroke -> look

Run:  ros2 launch makeup_robot makeup_bringup.launch.py
Dry run (plan + show strokes in RViz, never touch the face):
      ros2 launch makeup_robot makeup_bringup.launch.py dry_run:=true
"""
import copy
import json
import os
import time
import math
import random
import types

import numpy as np
import rclpy
from scipy.spatial.transform import Rotation as R
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray
try:
    from ur_dashboard_msgs.msg import SafetyMode
except ImportError:  # driver messages not installed: safety logging is skipped
    SafetyMode = None

SAFETY_NAMES = {1: 'NORMAL', 2: 'REDUCED', 3: 'PROTECTIVE_STOP', 4: 'RECOVERY',
                5: 'SAFEGUARD_STOP', 6: 'SYSTEM_EMERGENCY_STOP', 7: 'ROBOT_EMERGENCY_STOP',
                8: 'VIOLATION', 9: 'FAULT', 10: 'VALIDATE_JOINT_ID', 11: 'UNDEFINED',
                12: 'AUTOMATIC_MODE_SAFEGUARD_STOP', 13: 'THREE_POSITION_ENABLING_STOP'}
from tf2_ros import Buffer, TransformException, TransformListener

from std_srvs.srv import Trigger

from makeup_interfaces.srv import PlanLook
from makeup_robot import coverage as cov
from makeup_robot import force_control as fc
from makeup_robot.common import (JOINT_NAMES, T_from_pose, T_from_transform, load_config,
                                 make_T, pose_from_T, tip_pose_to_wrist_pose)
from makeup_robot.ik import IKPlanner
from makeup_robot.motion import Motion

PLACEHOLDER_JOINTS = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]   # the unmeasured default in robot.yaml
SETTLE_SEC = 1.5   # wait at the look pose so the camera image is fresh and still
MOVE_POSE_ATTEMPTS = 4   # different IK answers to try for a free-space move
DEMO_ATTEMPTS = 20       # demo:=true: random planning gets this many tries before a stop
SEED_JITTER_RAD = 0.3    # how far from the current joints the retry seeds are


PICKUP_DEFAULTS = {
    'enabled': False,
    'grasp_frame': 'tray',           # frame the grasp was taught in (base-anchored)
    'grasp_in_frame': None,          # [x, y, z, qx, qy, qz, qw] of wrist_3_link (tf2_echo) MEASURE
    'approach_m': 0.06,              # start this far above the grasp (along the tray's up axis)
    'lift_m': 0.127,                 # lift straight up after closing (5 in; 4.5 in minimum)
    'grip_wait_s': 1.5,              # let the gripper close/open
    'rub_radius_m': 0.008,           # circles on the blush
    'rub_circles': 3,
    'rub_points': 16,                # points per circle
    'rub_press_m': 0.003,            # bristles pressed this far below the top of the blush
    'rub_approach_m': 0.05,          # come down onto the blush from this far above
    'check_timeout_s': 3.0,          # wait this long for /tray/brush_present
    'check_brush': False,            # camera brush-in-holder checks (need white under the hole)
    'put_back_at_end': True,         # full routine: put the brush back after the strokes
    'putback_clear_m': 0.10,         # put back: arrive this far above the lift pose, then straight down
}

# Force-controlled strokes (force_strokes:=true): find the cheek with the wrist force sensor
# instead of trusting the camera depth + brush length, then hold a light force along the stroke.
# Same PI controller as the blush loading (force_control.py), with face-sized numbers.
FORCE_STROKE_DEFAULTS = {
    'enabled': False,                # launch force_strokes:=true overrides
    'products': ['blush'],           # which products use it (lipstick stays position-only)
    'target_n': 1.5,                 # light touch on the cheek (sensor noise is ~0.5 N)
    'tol_n': 0.7,                    # |F - target| within this = holding
    'contact_n': 1.0,                # a reading above this = bristles touching
    'kp': 0.0004,                    # m per N (in contact)
    'ki': 0.0001,                    # m per N per reading (in contact)
    'i_limit': 10.0,
    'search_step_m': 0.002,          # 2 mm steps toward the face (as on the pan: holder ~1000 N/m)
    'max_step_m': 0.001,             # largest PI depth change once touching
    'start_before_m': 0.03,          # start the search 3 cm in front of the camera's face surface
    'max_past_m': 0.035,             # no contact 3.5 cm past it -> skip this stroke
    'reuse_contact': True,           # a stroke on the SAME cheek starts near the last contact found
    'reuse_margin_m': 0.008,         # ... this far in front of it (never closer than start_before)
    'reuse_radius_m': 0.05,          # same cheek = first tip within this of the last stroke's
    'segments': 6,                   # stroke split into pieces, one force reading + PI fix between
    'settle_s': 0.3,                 # hold still before each force reading
    'settle_count': 2,               # readings in a row within tol = contact held
    # Not the face: force stays above this for `self_contact_count` readings in a row while the
    # brush is held or backing off -> something else is pushing (D9 01:00: the camera pressed on
    # the arm, 3.4-4.0 N while backing off 3.7 mm). Stop that stroke and back off.
    'self_contact_n': 3.0,
    'backoff_n': 3.0,                # mid-stroke force above this -> later pieces 4 mm further out
    # Soft limit DURING a stroke piece (watched continuously, not just between pieces): stop the
    # piece, move the rest of the stroke soft_backoff_m further out, redo the piece from its start.
    # D9 19:32: 1.3 N after piece 2 (step +0.1 mm), then 8 N inside piece 3 -> hard stop.
    # The hard max_contact_force stop stays on. 0 = off.
    'soft_limit_n': 4.0,
    'soft_backoff_m': 0.004,
    'soft_max_per_stroke': 3,        # more soft stops than this in one stroke -> skip that stroke
    'self_contact_count': 3,
}

def traj_travel(traj):
    """Total joint travel of a trajectory (rad, sum over joints of |dq|)."""
    pts = traj.joint_trajectory.points
    return float(sum(abs(b.positions[j] - a.positions[j])
                     for a, b in zip(pts, pts[1:]) for j in range(len(a.positions))))


GOOD_SINGULARITY_MARGIN = 0.7   # |sin| ~45 deg from singular: good enough, stop searching
MIN_SINGULARITY_MARGIN = 0.25   # ~15 deg: below this also try from the camera pose


def singularity_margin(joints):
    """How far a UR pose is from its singular poses, 0 (singular) .. 1 (far).
    Wrist singular: wrist_2 at 0 or 180 deg (wrist_1 and wrist_3 line up; tiny tool
    moves need huge joint spins). Elbow singular: arm straight (elbow at 0 / 180 deg)."""
    return min(abs(math.sin(joints.get('wrist_2_joint', math.pi / 2))),
               abs(math.sin(joints.get('elbow_joint', math.pi / 2))))


class JobQueue(Node):
    def __init__(self):
        super().__init__('makeup_job_queue')
        self.cfg = load_config('robot.yaml')
        self.face_cfg = load_config('face_offsets.yaml')
        self.dry_run = bool(self.declare_parameter('dry_run', False).value)
        # test:=pickup -> only grab the brush (and put it back), no face, no strokes
        self.test_mode = str(self.declare_parameter('test', 'none').value).strip().lower()
        # gripper_pause:=false: the "gripper OPEN?" pause before the grab is skipped because
        # scripts/go.sh already asked in the same terminal before launching. Other pauses
        # (BIG MOVE, tool change) are unchanged.
        # demo:=true: a PREFLIGHT check before anything moves (tray, grab, force sensor, face),
        # and planning failures are retried (DEMO_ATTEMPTS, then from the camera pose) instead of
        # stopping the run. Safety stops (force limit, collisions, robot/controller errors) stay.
        self.demo = str(self.declare_parameter(
            'demo', 'false', ParameterDescriptor(dynamic_typing=True)).value).strip().lower() == 'true'
        self._preflighted = False
        self._look_retries = 0
        # look_once (full routine with pickup): plan the face at the start pose BEFORE the grab, then
        # grab -> load -> strokes -> put back without going back to the start pose in between
        # (D9: three runs died planning the trip back to the tuck next to the computer).
        self.look_once = bool(self.cfg.get('look_once', True))
        self._grab_after_look = False
        self.gripper_pause = str(self.declare_parameter(
            'gripper_pause', 'true', ParameterDescriptor(dynamic_typing=True)).value).strip().lower() != 'false'

        self.joint_state = None
        self.start_joints = None
        self.create_subscription(JointState, '/joint_states', self._joint_state_cb, 1)
        # Why the robot stopped by itself (protective stop, e-stop, program stopped): log
        # every change so the run log says it (D5-R24 stopped with no reason in our log).
        self.safety_mode, self.program_running = None, None
        if SafetyMode is not None:
            self.create_subscription(SafetyMode, '/io_and_status_controller/safety_mode',
                                     self._safety_cb, 10)
        self.create_subscription(Bool, '/io_and_status_controller/robot_program_running',
                                 self._program_cb, 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.ik_planner = IKPlanner()
        self.motion = Motion(self, self.cfg)
        self.plan_cli = self.create_client(PlanLook, '/plan_look')
        self.create_service(Trigger, '/makeup/continue', self._continue_cb)
        # Start gate (team D9 23:26): with the live setup check, wait at the very start until the
        # team presses Enter in the go.sh terminal (= /makeup/continue), then tell setup_check to stop.
        self.wait_for_start = str(self.declare_parameter(
            'wait_for_start', 'false', ParameterDescriptor(dynamic_typing=True)).value).strip().lower() == 'true'
        self._gate_pending = self.wait_for_start
        self.started_pub = self.create_publisher(Bool, '/makeup/routine_started', 1)
        self._paused = False

        self.look_plan = []      # [(product, approach_pose, [tip poses], retreat_pose)]
        self.job_queue = []
        self._current_kind = None
        self.strokes_done = 0
        self.strokes_skipped = 0
        self.head_dist = None        # face distance from the base (stroke points), for warnings
        self._aimed = False
        self._summary_sent = False
        # Planner comparison (presentation): hybrid = straight line first, RRT fallback;
        # rrt_only = always free planning (RRT), as before Dec 5.
        launch_planner = str(self.declare_parameter('planner', 'from_config').value).strip()
        if launch_planner in ('', 'from_config'):
            launch_planner = str(self.cfg.get('planner', 'hybrid'))
        self.planner = launch_planner.strip().lower()
        if self.planner not in ('hybrid', 'rrt_only'):
            self.get_logger().warn(f'Unknown planner "{self.planner}", using hybrid')
            self.planner = 'hybrid'
        self.moves = {'straight': 0, 'rrt': 0, 'joint': 0}
        self.move_travel = 0.0        # rad, total joint travel of moves to/between strokes
        self._exit_blocked = 0        # stroke options refused: no straight lift off the face at the end
        self._travel_refused = 0      # IK answers refused for too much joint travel near the face
        self._last_option = None      # (roll, tilt_x, tilt_y) that worked for the last stroke
        self.max_move_travel = 0.0    # rad, largest single move
        self.big_swings_refused = 0
        # Closed-loop blush (coverage_monitor): measure the cheeks after the planned
        # strokes, add strokes until each cheek reaches the target and they match,
        # and reload the brush only when a pass adds (almost) no color.
        self.cov_cfg = {**cov.DEFAULTS, **(self.cfg.get('coverage') or {})}
        self.cov_on = bool(self.cov_cfg.get('enabled', False))
        self.cov_baseline_cli = self.create_client(Trigger, '/coverage/baseline')
        self.cov_measure_cli = self.create_client(Trigger, '/coverage/measure')
        self.cov_state = {}
        self.cov_prev = {'right': 0.0, 'left': 0.0}
        self.cov_last = {}
        self.cov_strokes_since = {'right': 0, 'left': 0}
        self.cov_passes = 0
        self.cov_result = 'off'
        self.stroke_sides = []
        self.dabs = 0
        # Brush pickup from the tray + loading it on the blush (tray_frame, use_aruco:=true)
        self.pk = {**PICKUP_DEFAULTS, **(self.cfg.get('pickup') or {})}
        pk_arg = str(self.declare_parameter(
            'pickup', 'from_config', ParameterDescriptor(dynamic_typing=True)).value).strip().lower()
        if pk_arg in ('true', 'false'):
            self.pk['enabled'] = pk_arg == 'true'     # launch pickup:=true overrides robot.yaml
        self.pk_on = bool(self.pk.get('enabled', False)) or self.test_mode == 'pickup'
        self.pickup_result = 'off' if not self.pk_on else 'not_run'
        self.brush_present = (None, 0.0)          # (value, node time s)
        self.create_subscription(Bool, '/tray/brush_present', self._brush_cb, 10)
        # per-cheek skin tone from face_geometry (latched) -> blush pan per cheek (shade_by_skin)
        from rclpy.qos import DurabilityPolicy, QoSProfile
        self.skin = None
        self.shade_plan = None        # {first stroke of a cheek: (pan frame, description)}
        self.shades_summary = 'off'
        self.create_subscription(String, '/skin_tone', self._skin_cb,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._poll_timer = None
        self.pickup_marker_pub = self.create_publisher(MarkerArray, '/pickup_markers', 1)
        self.tray_lock_cli = self.create_client(Trigger, '/tray/lock')
        self._pickup_markers = None
        # Re-send every second: a display added in RViz after the preview still gets them.
        self.create_timer(1.0, lambda: self._pickup_markers is not None
                          and self.pickup_marker_pub.publish(self._pickup_markers))
        # Force-controlled strokes (force_strokes:=true): contact search + PI along the stroke
        self.fs_cfg = {**FORCE_STROKE_DEFAULTS, **(self.cfg.get('force_strokes') or {})}
        fs_arg = str(self.declare_parameter(
            'force_strokes', 'from_config', ParameterDescriptor(dynamic_typing=True)).value).strip().lower()
        if fs_arg in ('true', 'false'):
            self.fs_cfg['enabled'] = fs_arg == 'true'
        self.fs_on = bool(self.fs_cfg.get('enabled', False))
        self.fs_soft_stops = 0       # soft force stops inside stroke pieces (backed off, carried on)
        self.fs_contacts = []        # per stroke: contact depth vs the camera's surface (mm) or 'none'
        self.fs_last_contact = None  # (m vs the camera surface, first tip xyz) of the last stroke found
        self.motion.switch_to_trajectory_controller()
        self._started = False
        self.create_timer(1.0, self._start_once)

    # ------------------------------------------------------------------
    # Setup
    # ------------------------------------------------------------------
    def _safety_cb(self, msg):
        name = SAFETY_NAMES.get(msg.mode, str(msg.mode))
        if name != self.safety_mode:
            # one log call per severity: rclpy raises if one line logs at two levels (D9 21:58)
            if name == 'NORMAL':
                self.get_logger().info(f'ROBOT SAFETY MODE: {name}')
            else:
                self.get_logger().error(f'ROBOT SAFETY MODE: {name}  (robot stopped: an e-stop was '
                                        'pressed or a safety limit tripped; see the robot screen)')
            self.safety_mode = name

    def _program_cb(self, msg):
        if msg.data != self.program_running:
            if self.program_running is not None:
                if msg.data:
                    self.get_logger().info('ROBOT PROGRAM RUNNING')
                else:
                    self.get_logger().error('ROBOT PROGRAM STOPPED (External Control is no longer running)')
            self.program_running = msg.data

    def _joint_state_cb(self, msg):
        self.joint_state = msg
        if self.start_joints is None:
            self.start_joints = copy.deepcopy(msg)
            self.get_logger().info(
                'Recorded the start pose (used as the look pose unless look_joints is set): '
                'look_joints: [' + ', '.join(f'{p:.3f}' for p in self.ordered_positions(msg)) + ']')

    def _start_once(self):
        if self._started or self.joint_state is None:
            return
        if not self.plan_cli.service_is_ready():
            self.get_logger().info('Waiting for /plan_look (face_geometry)...',
                                   throttle_duration_sec=5.0)
            return
        problem = None if self.dry_run else self.unmeasured_config()
        margin = singularity_margin(dict(zip(self.joint_state.name, self.joint_state.position)))
        if margin < 0.42:   # within ~25 deg of a singular pose
            self.get_logger().warn(
                f'START POSE NEAR A SINGULARITY (margin {margin:.2f}): wrist 2 or the elbow is close to '
                '0/180 deg, so small tool moves need big joint spins. '
                + ('AUTO AIM will move to a better camera pose once the face is found.'
                   if self.cfg.get('auto_aim', True) else
                   'Free-drive so wrist 2 is nearer +-90 deg (camera still on the face).'))
        wound = [f'{n} {p:.2f}' for n, p in zip(self.joint_state.name, self.joint_state.position)
                 if n != 'elbow_joint' and abs(p) > 2.0 * math.pi - 0.5]
        if wound:
            if self.cfg.get('look_joints'):
                self.get_logger().warn('Joint(s) wound up near the +-6.28 rad limit: ' + ', '.join(wound)
                                       + '. The first move goes to look_joints, which unwinds them.')
            else:
                self.get_logger().warn('Joint(s) wound up near the +-6.28 rad limit: ' + ', '.join(wound)
                                       + '. Moves near the face will probably fail. Set look_joints in '
                                       'robot.yaml so every run starts by moving to a fixed pose.')
        if not problem and not self.dry_run:
            hits = self.ik_planner.collisions(self.joint_state)
            if hits:
                # MoveIt would otherwise "fix" the start by pretending the arm is
                # somewhere else (it moved it 0.75 rad on Dec 5): refuse instead.
                problem = ('the arm is in collision at the START pose in the planning scene: '
                           + ', '.join(hits) + '. A collision box overlaps the arm here '
                           '(too big, or the arm is folded into it). Move the arm or fix '
                           'the box in obstacles.yaml')
        if problem:
            self._started = True
            self.get_logger().error(f'NOT STARTING: {problem}  (dry_run:=true still works)')
            self.run_summary('refused', problem)
            return
        self._started = True
        self.job_queue = self.build_routine()
        self.get_logger().info(f'Starting routine with {len(self.job_queue)} jobs'
                               + (' (DRY RUN: no strokes)' if self.dry_run else ''))
        self.execute_jobs()

    def joints_msg(self, positions):
        js = JointState()
        js.name = list(self.cfg.get('joint_names', JOINT_NAMES))
        js.position = [float(p) for p in positions]
        return js

    def unmeasured_config(self):
        """Refuse to paint with placeholder joint configurations / an untaught grasp."""
        if self.pk_on and not self.pk.get('grasp_in_frame'):
            return ('pickup is enabled but pickup: grasp_in_frame in robot.yaml is not taught yet. '
                    'Free-drive the gripper onto the brush handle and run '
                    f'ros2 run tf2_ros tf2_echo {self.pk["grasp_frame"]} wrist_3_link')
        if self.pk_on or not self.cfg.get('use_dab', True):
            return None                  # with pickup on, the brush is loaded on the tray's blush
        above = [round(float(v), 3) for v in self.cfg['dab_above_joints']]
        down = [round(float(v), 3) for v in self.cfg['dab_down_joints']]
        if above == PLACEHOLDER_JOINTS or down == PLACEHOLDER_JOINTS or above == down:
            return ('dab_above_joints / dab_down_joints in robot.yaml are still placeholders. '
                    'Measure them (free-drive + ros2 topic echo /joint_states --once), '
                    'or set use_dab: false to skip dipping the brush.')
        return None

    def record_move(self, kind, traj):
        """Count the move and add up its joint travel (sum over joints of |dq|)."""
        pts = traj.joint_trajectory.points
        travel = sum(abs(b.positions[j] - a.positions[j])
                     for a, b in zip(pts, pts[1:]) for j in range(len(a.positions)))
        self.moves[kind] += 1
        self.move_travel += travel
        self.max_move_travel = max(self.max_move_travel, travel)
        self.get_logger().info(f'Move ({kind}): joint travel {travel:.2f} rad')

    def straight_slowdown(self):
        # Straight-line paths come back timed at full speed; slow them like strokes or more.
        return float(self.cfg.get('straight_move_slowdown', 8.0))

    def same_cheek(self, wrist_pose):
        """True if the brush tip now is within same_cheek_radius_m of the tip at wrist_pose (the next
        stroke on the same cheek: small hop). Far, or no transform -> False (big lift)."""
        T_now = self.lookup_T('base_link', 'wrist_3_link')
        if T_now is None or not self.look_plan or self.brush_far_from_face():
            return False
        b = np.array(self.cfg['brush_tip_in_wrist'], float)
        T_goal = T_from_pose(wrist_pose)
        tip_now = T_now[:3, :3] @ b + T_now[:3, 3]
        tip_goal = T_goal[:3, :3] @ b + T_goal[:3, 3]
        return float(np.linalg.norm(tip_now - tip_goal)) <= float(self.cfg.get('same_cheek_radius_m', 0.06))

    def lifted_move(self, wrist_pose, lift):
        """Straight-line move that first backs the brush straight off the face by `lift`,
        travels across at that height, then comes straight down onto wrist_pose. Without
        this, cheek -> cheek went straight over the nose/forehead and dragged the brush
        (D5 21:27, approach 4 cm). The tool z axis points into the face, so 'off the face'
        is -z of the wrist pose at each end. Returns the trajectory or None."""
        try:
            T_now = T_from_transform(self.tf_buffer.lookup_transform(
                'base_link', 'wrist_3_link', Time()))
        except TransformException:
            return None
        T_goal = T_from_pose(wrist_pose)
        T_up, T_above = T_now.copy(), T_goal.copy()
        T_up[:3, 3] += lift * self.lift_dir(T_now)
        T_above[:3, 3] += lift * self.lift_dir(T_goal)
        try:
            return self.ik_planner.compute_cartesian_path(
                self.joint_state, [pose_from_T(T_up), pose_from_T(T_above), wrist_pose],
                min_fraction=0.99, slowdown=self.straight_slowdown(), explain=False,
                jump_fallback=False)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'Lifted move failed to plan ({e})')
            return None

    def tray_moved(self, max_age_s=1.0):
        """How far (m) the tray seems to have moved since it was locked, from the live tag 14/15
        frames (both: their midpoint vs the tray origin; one: that tag vs where it should be), or None
        if neither tag was seen in the last max_age_s."""
        T_tray = self.lookup_T('base_link', 'tray')
        if T_tray is None:
            return None
        half = 0.5 * float((self.cfg.get('tray') or {}).get('baseline_m', 0.1016))
        seen = {}
        now = self.get_clock().now()
        for tag, x in (('ar_marker_14', -half), ('ar_marker_15', half)):
            try:
                tf = self.tf_buffer.lookup_transform('base_link', tag, Time())
            except TransformException:
                continue
            age = (now - Time.from_msg(tf.header.stamp)).nanoseconds * 1e-9
            if age <= max_age_s:
                seen[x] = T_from_transform(tf)[:3, 3]
        if not seen:
            return None
        if len(seen) == 2:
            mid = 0.5 * (seen[-half] + seen[half])
            return float(np.linalg.norm(mid - T_tray[:3, 3]))
        x, p = next(iter(seen.items()))
        return float(np.linalg.norm(p - (T_tray @ np.array([x, 0.0, 0.0, 1.0]))[:3]))

    def lift_dir(self, T_wrist):
        """Direction to lift the brush off the face: straight up (base +z) when the brush points
        down at a face looking up (head lying down), else straight back along the brush. Team D9
        02:57: lifting along a 15 deg tilted brush moved it sideways and it touched the nose."""
        back = -T_wrist[:3, 2]
        return np.array([0.0, 0.0, 1.0]) if back[2] > 0.5 else back

    def straight_move(self, wrist_pose):
        """Straight-line (Cartesian) move of the wrist to wrist_pose, or None.
        Needs the whole line (99%), collision-free, and passes path_is_smooth."""
        try:
            return self.ik_planner.compute_cartesian_path(
                self.joint_state, [wrist_pose], min_fraction=0.99,
                slowdown=self.straight_slowdown(), explain=False,
                jump_fallback=False)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'Straight-line move failed to plan ({e})')
            return None

    def warn_joint_limits(self, margin=0.5):
        """Log the joints and flag any within `margin` rad of its +-2*pi limit: a joint
        there can't turn further that way, so straight lines and IK fail (D5-R16)."""
        js = self.joint_state
        self.get_logger().info('Joints now: ' + ', '.join(
            f'{n.replace("_joint", "")} {p:.2f}' for n, p in zip(js.name, js.position)))
        for n, p in zip(js.name, js.position):
            if n != 'elbow_joint' and abs(p) > 2.0 * math.pi - margin:
                self.get_logger().warn(
                    f'{n} is at {p:.2f} rad, near its limit of {2 * math.pi:.2f}: unwind it on the '
                    f'pendant (turn it a full turn back toward 0) and start again')

    def unwrap_to_current(self, target, ref=None):
        """UR joints can turn +-2*pi, so the same angle has two values (e.g. 5.07 and
        -1.21). Use the one closest to where each joint is now, inside +-2*pi, so the
        arm doesn't spin a full turn for nothing (D5-R16)."""
        ref = self.joint_state if ref is None else ref
        now = dict(zip(ref.name, ref.position))
        two_pi = 2.0 * math.pi
        out = copy.deepcopy(target)
        pos = list(out.position)
        for i, n in enumerate(out.name):
            if n not in now or n == 'elbow_joint':   # elbow is limited to +-pi: never wraps
                continue
            options = [pos[i] + k * two_pi for k in (-2, -1, 0, 1, 2)]
            options = [q for q in options if abs(q) <= two_pi - 1e-3]
            if options:
                pos[i] = min(options, key=lambda q: abs(q - now[n]))
        out.position = pos
        return out

    def biggest_joint_change(self, target, ref=None):
        """(joint name, |change| in rad) of the joint that moves most to reach target."""
        ref = self.joint_state if ref is None else ref
        now = dict(zip(ref.name, ref.position))
        best = ('', 0.0)
        for n, p in zip(target.name, target.position):
            if n not in now:
                continue
            change = abs(p - now[n])
            if change > best[1]:
                best = (n, change)
        return best

    def free_plan(self, wrist_pose, here=None, attempts=MOVE_POSE_ATTEMPTS,
                  allow_rrt=True, max_travel=None, shortest=False):
        """Free plan to a wrist pose, trying a few IK answers: joint line first, then RRT
        (if allow_rrt). RRT paths are random, and one may be refused as roundabout while
        the next is direct. max_travel (rad, sum over joints): refuse any path that turns
        the joints more than this in total (near the face: no wrist re-winds; D8 06:08 an
        11 rad joint move next to the head was e-stopped). (target, traj) or None."""
        here = self.joint_state if here is None else here
        if shortest:
            # Try several IK answers / paths and take the one that turns the joints least (D9 03:27:
            # tuck -> brush took 8.95 rad, a "backflip"; 03:00 the same move was 3.88 rad).
            good = float(self.cfg.get('short_enough_travel_rad', 4.5))
            found = []
            for attempt in range(attempts):
                got = self.free_plan(wrist_pose, here, 1, allow_rrt, max_travel) if attempt == 0 else \
                    self._free_plan_seeded(wrist_pose, here, allow_rrt, max_travel)
                if got is None:
                    continue
                found.append((traj_travel(got[1]), got))
                if found[-1][0] <= good or len(found) >= int(self.cfg.get('shortest_of', 6)):
                    break
            if not found:
                return None
            found.sort(key=lambda f: f[0])
            self.get_logger().info(f'Free move: shortest of {len(found)} paths, {found[0][0]:.1f} rad '
                                   f'(others: {", ".join(f"{t:.1f}" for t, _ in found[1:]) or "none"})')
            return found[0][1]
        for attempt in range(attempts):
            seed = here if attempt == 0 else self.jittered(here)
            target = self.ik_target(wrist_pose, seed, here, max_travel)
            if target is None:
                continue
            traj = self.ik_planner.joint_line(here, target)
            if traj is not None:
                return target, traj
            if not allow_rrt:
                continue
            traj = self.ik_planner.plan_to_joints(target, start_state=here)
            if traj is not None:
                if max_travel is not None and traj_travel(traj) > max_travel:
                    self.get_logger().info(f'Free move refused: RRT path turns the joints '
                                           f'{traj_travel(traj):.1f} rad in total near the face '
                                           f'(max {max_travel:.1f})')
                    continue
                if attempt:
                    self.get_logger().info(f'Free move planned on IK attempt {attempt + 1}')
                return target, traj
        return None

    def tip_drop(self, traj, goal_pose):
        """How far (m) the brush tip dips below the lower end of a move, measured along the
        off-the-face direction at the goal. None if forward kinematics is unavailable."""
        jt = getattr(traj, 'joint_trajectory', traj)
        pts = jt.points
        if len(pts) < 2:
            return 0.0
        u = self.lift_dir(T_from_pose(goal_pose))
        hs = []
        for i in sorted(set(np.linspace(0, len(pts) - 1, min(len(pts), 15)).astype(int))):
            where = self.ik_planner.arm_points(jt.joint_names, pts[i].positions, self.joint_state)
            if where is None or 'brush tip' not in where:
                return None
            hs.append(float(np.dot(u, where['brush tip'])))
        return max(0.0, min(hs[0], hs[-1]) - min(hs))

    def arm_pose_ok(self, names, positions):
        """Near the face: upper arm not swung back/down below ~horizontal (D9 02:25: shoulder_lift
        -3.76 put the elbow low by the table/tray -> protective stop mid-stroke)."""
        lo, hi = self.cfg.get('stroke_shoulder_lift_range', [-2.9, -0.2])
        q = dict(zip(names, positions)).get('shoulder_lift_joint')
        return q is None or lo <= q <= hi

    def _free_plan_seeded(self, wrist_pose, here, allow_rrt, max_travel):
        """One free-plan try from a jittered IK seed (for free_plan(shortest=True))."""
        target = self.ik_target(wrist_pose, self.jittered(here), here, max_travel)
        if target is None:
            return None
        traj = self.ik_planner.joint_line(here, target)
        if traj is None and allow_rrt:
            traj = self.ik_planner.plan_to_joints(target, start_state=here)
            if traj is not None and max_travel is not None and traj_travel(traj) > max_travel:
                traj = None
        return None if traj is None else (target, traj)

    def ik_target(self, wrist_pose, seed, here, max_travel=None):
        """IK answer for a wrist pose, unwrapped to the nearest turn of each joint, or None
        (no IK, or the joints would turn more than max_travel rad in total to get there)."""
        target = self.ik_planner.compute_ik_pose(seed, wrist_pose)
        if target is None:
            return None
        target = self.unwrap_to_current(target, here)
        if max_travel is not None and not self.arm_pose_ok(target.name, target.position):
            self._travel_refused += 1          # near the face: elbow low (see arm_pose_ok)
            return None
        if max_travel is not None:
            now = dict(zip(here.name, here.position))
            travel = sum(abs(q - now[n]) for n, q in zip(target.name, target.position) if n in now)
            if travel > max_travel:
                self._travel_refused += 1
                return None
        return target

    def lift_up_traj(self, dz):
        """Straight line moving the wrist dz m straight up (base z), same orientation, or None."""
        T = self.lookup_T('base_link', 'wrist_3_link')
        if T is None:
            return None
        T = T.copy()
        T[:3, 3] += [0.0, 0.0, dz]
        return self.ik_planner.compute_cartesian_path(self.joint_state, [pose_from_T(T)],
                                                      slowdown=self.straight_slowdown())

    def attempts(self):
        """How many random planning tries before giving up (more in demo mode)."""
        return DEMO_ATTEMPTS if self.demo else MOVE_POSE_ATTEMPTS

    def joints_close(self, a, b, tol=0.05):
        """True if two JointStates have every joint within tol rad."""
        try:
            pa, pb = self.ordered_positions(a), self.ordered_positions(b)
        except (ValueError, KeyError, AttributeError):
            return False
        return all(abs(x - y) <= tol for x, y in zip(pa, pb))

    def face_travel_cap(self, here=None):
        """Max joint travel (rad) for a free move toward the face starting at `here`.
        Starting at the camera pose (e.g. the tuck) the arm has to unfold (~4-5 rad, D8 runs
        3.9-4.8), so from_camera_max_travel_rad applies there; anywhere else (next to the
        head, between strokes) near_face_max_travel_rad (D8 06:08: 11 rad swing e-stopped)."""
        here = self.joint_state if here is None else here
        if self.near_face_travel() is None:
            return None                                   # limit switched off in robot.yaml
        far_cap = self.cfg.get('from_camera_max_travel_rad', 6.5)
        far_cap = None if far_cap is None else max(float(far_cap), self.near_face_travel())
        if self.joints_close(here, self.look_joints()):
            return far_cap                                # unfolding from the camera pose (tuck)
        if self.joints_close(here, self.joint_state, tol=0.01) and self.brush_far_from_face():
            return far_cap                                # e.g. from the blush pan (look_once)
        return self.near_face_travel()

    def brush_far_from_face(self, dist=0.25):
        """True if the brush tip is more than `dist` m from every planned stroke start."""
        if not self.look_plan:
            return False
        T = self.lookup_T('base_link', 'wrist_3_link')
        if T is None:
            return False
        tip = (T @ np.r_[self.cfg['brush_tip_in_wrist'], 1.0])[:3]
        starts = [T_from_pose(poses[0])[:3, 3] for _, _, poses, _ in self.look_plan if poses]
        return bool(starts) and min(np.linalg.norm(tip - p) for p in starts) > dist

    def near_face_travel(self):
        cap = self.cfg.get('near_face_max_travel_rad', 4.0)
        return None if cap is None else float(cap)

    def jittered(self, joint_state):
        """A copy of the joint state nudged a little, as a different IK seed."""
        js = copy.deepcopy(joint_state)
        js.position = [p + random.uniform(-SEED_JITTER_RAD, SEED_JITTER_RAD) for p in js.position]
        return js

    def already_at(self, target, tol=0.02):
        """True if every joint in `target` is within `tol` rad of the current state."""
        if self.joint_state is None:
            return False
        now = dict(zip(self.joint_state.name, self.joint_state.position))
        return all(n in now and abs(now[n] - p) < tol
                   for n, p in zip(target.name, target.position))

    def ordered_positions(self, msg):
        """Joint positions in JOINT_NAMES order (the order look_joints uses)."""
        d = dict(zip(msg.name, msg.position))
        return [d.get(n, 0.0) for n in JOINT_NAMES]

    def look_joints(self):
        if self.cfg.get('look_joints'):
            return self.joints_msg(self.cfg['look_joints'])
        return self.start_joints

    def build_routine(self):
        """Look at the face and plan; the strokes are added once the plan comes back."""
        look = ('joints', self.look_joints(), self.cfg['move_slowdown'])
        if self._gate_pending:
            self._gate_pending = False
            gate = [('pause', 'SETUP CHECK: arrange the tray and head until /setup_image says READY, '
                              'then press ENTER in the go.sh terminal (nothing moves before that)')]
        else:
            gate = []
        if self.demo and not self.dry_run and not self._preflighted:
            return gate + [look, ('wait', SETTLE_SEC), ('preflight',)]   # built once it passes
        jobs = gate + [look, ('wait', SETTLE_SEC)]
        chk = bool(self.pk.get('check_brush', False))

        def check(want):
            return [('brush_check', want)] if chk else []
        if self.pk_on:
            jobs.append(('tray_lock',))       # tray as seen from the look pose, for the whole run
        if self.test_mode == 'pickup' and self.dry_run:
            # Dry run: no motion. Show the grasp in RViz and check that it can be reached.
            return jobs + check(True) + [('pickup_preview',)]
        if self.test_mode == 'pickup':
            # Grab test: start pose must see tags 14/15. Grab -> put back.
            jobs += check(True) + [
                ('pause', 'PICKUP TEST: make sure the gripper is OPEN (no brush in it)'),
                ('pickup',), look, ('wait', SETTLE_SEC)] + check(False)
            if self.pk.get('test_put_back', True):
                jobs += [('putback',), look, ('wait', SETTLE_SEC)] + check(True)
            return jobs
        if self.pk_on and not self.dry_run and self.look_once:
            # Plan the face here first; _plan_done then queues grab -> load -> strokes -> put back
            self._grab_after_look = True
            return jobs + check(True) + [
                ('pause', 'PICKUP: make sure the gripper is OPEN (no brush in it)'), ('plan_look',)]
        if self.pk_on and not self.dry_run:
            # The start pose sees the tray and the face (point the camera at both).
            jobs += check(True) + [
                ('pause', 'PICKUP: make sure the gripper is OPEN (no brush in it)'),
                ('pickup',)]
            if chk:
                jobs += [look, ('wait', SETTLE_SEC), ('brush_check', False)]
            # straight from the lifted brush to the blush (team, Dec 8), then to the face
            jobs += [('load_brush',), look, ('wait', SETTLE_SEC)]
        return jobs + [('plan_look',)]

    def stroke_jobs(self):
        """Jobs for every planned stroke, in the order they were drawn."""
        look = ('joints', self.look_joints(), self.cfg['move_slowdown'])
        if self.dry_run:
            return [look]
        jobs, product, since_dab = [], self.cfg.get('starting_product', 'blush'), None
        dab_every = max(1, int(self.cfg['dab_every_n_strokes']))
        blush_ks = [k for k, (prod, _, _, _) in enumerate(self.look_plan) if prod == 'blush']
        closed_loop = self.cov_on and bool(blush_ks)
        if self.pk_on:
            since_dab = 0                # the pickup already loaded the brush
        if closed_loop:
            # We are at the camera pose and settled (right after plan_look): bare cheeks.
            jobs.append(('coverage', 'baseline'))
            if self.cov_cfg.get('reload_mode', 'on_demand') == 'on_demand':
                dab_every = 10 ** 6     # dab once at the start; then only when a pass adds no color
        order = list(range(len(self.look_plan)))
        if self.look_once and self.pk_on and self.cfg.get('nearest_cheek_first', True):
            order = self.nearest_first(order)
        shade = self.shade_plan if (self.look_once and self.pk_on) else None
        if shade and getattr(self, 'shade_order', None) and sorted(self.shade_order) == sorted(order):
            order = list(self.shade_order)
        for k in order:
            if shade and k in shade:
                if k != order[0]:
                    # from the cheek: straight up off the face first, then over to the next pan
                    jobs.append(('lift_up', float(self.cfg.get('travel_lift', [0.15])[0])))
                jobs.append(('load_brush', shade[k][0]))
            prod = self.look_plan[k][0]
            if prod != product:
                jobs += [look, ('tool_change', prod)]
                product, since_dab = prod, None
            if (prod == 'blush' and self.cfg.get('use_dab', True)
                    and (since_dab is None or since_dab >= dab_every)):
                jobs.append(('dab',))
                since_dab = 0
            if k > 0 and self.cfg.get('replan_each_stroke', True):
                # back to the camera pose, find the face again, re-plan the rest
                jobs += [look, ('wait', SETTLE_SEC), ('replan', k)]
            jobs.append(('stroke', k))
            if since_dab is not None:
                since_dab += 1
            if closed_loop and k == blush_ks[-1]:
                # after the last planned blush stroke (before any tool change to lipstick)
                jobs += [look, ('wait', SETTLE_SEC), ('coverage', 'check')]
        once = self.look_once and self.pk_on
        if not once:
            jobs.append(look)
        if self.pk_on and self.pk.get('put_back_at_end', True):
            jobs += [('putback',)]            # the tray frame is kept from the start
            # look_once: the work is done; if the way back can't be planned, end here
            jobs.append(look + ('optional',) if once else look)
        elif once:
            jobs.append(look + ('optional',))
        return jobs

    # ------------------------------------------------------------------
    # Job execution (lab 5 pattern: each job's callback calls execute_jobs)
    # ------------------------------------------------------------------
    def execute_jobs(self):
        if not self.job_queue:
            self.get_logger().info('All jobs completed. Look done!')
            self.run_summary('done')
            return
        job = self.job_queue.pop(0)
        kind = job[0]
        self._current_kind = kind
        detail = f' {job[1]}' if kind in ('stroke', 'tool_change') else ''
        self.get_logger().info(f'[{len(self.job_queue)} left] {kind}{detail}')

        if kind == 'joints':
            if self.already_at(job[1]):
                self.get_logger().info('Already at that joint configuration, not moving')
                return self.execute_jobs()
            name, change = self.biggest_joint_change(job[1])
            if change > math.pi and not self.dry_run and not getattr(self, '_big_ok', False):
                # A half turn or more (e.g. unwinding a wound-up joint): the arm swings far.
                # Ask first; the head box may not be placed yet.
                self.job_queue.insert(0, job)
                self._big_ok = True
                self._paused = True
                self.get_logger().warn(
                    f'BIG MOVE: {name} will turn {change:.2f} rad ({math.degrees(change):.0f} deg) '
                    'to reach the joint pose. Clear the area around the arm and the head, then run\n'
                    '  ros2 service call /makeup/continue std_srvs/srv/Trigger')
                return
            self._big_ok = False
            # Deterministic joint-space line first (same start + goal -> same path, every run);
            # the random planner only if something blocks that line.
            traj = self.ik_planner.joint_line(self.joint_state, job[1])
            if traj is not None:
                self.record_move('joint', traj)
                return self.motion.execute(traj.joint_trajectory, self._job_done, slowdown=1.0)
            for attempt in range(self.attempts()):
                # RRT is random: one try can come back roundabout (refused) and the next direct
                traj = self.ik_planner.plan_to_joints(job[1])
                if traj is not None:
                    if attempt:
                        self.get_logger().info(f'Joint move planned on attempt {attempt + 1}')
                    break
            if traj is None and len(job) >= 4 and job[3] == 'optional':
                self.get_logger().warn('Could not plan the way back to the start pose; the look is '
                                       'finished, so the run ends here (free-drive the arm back)')
                return self.execute_jobs()
            if traj is None and len(job) >= 4 and job[3] == 'over_face':
                # the extra try for one stroke: never end the run over it
                del self.job_queue[:3]                      # wait, replan, stroke final
                self.strokes_skipped += 1
                self.get_logger().warn(f'Stroke {job[4] + 1}: SKIPPED (no path over the cheek). '
                                       'Carrying on.' + self.head_hint())
                return self.execute_jobs()
            if traj is None and self.demo and len(job) < 4:
                # demo: lift straight up out of the tray/pan area first, then try again from there
                # (D8 21:55: pan -> tuck failed 20x, joint line blocked by computer <-> camera_mount)
                lift = self.lift_up_traj(0.10)
                if lift is not None:
                    self.get_logger().warn('DEMO: no path to that joint pose from here; lifting 10 cm '
                                           'straight up and trying again')
                    self.job_queue.insert(0, (job[0], job[1], job[2], 'retried'))
                    self.record_move('straight', lift)
                    return self.motion.execute(lift.joint_trajectory, self._job_done,
                                               slowdown=self.straight_slowdown())
            if traj is None:
                return self.fail(f'could not plan to joint configuration ({self.attempts()} '
                                 'tries; every free path was blocked or roundabout)')
            self.motion.execute(traj.joint_trajectory, self._job_done, slowdown=job[2])

        elif kind == 'wait':
            self._wait_timer = self.create_timer(job[1], self._wait_done)

        elif kind == 'plan_look':
            self.plan_cli.call_async(PlanLook.Request()).add_done_callback(self._plan_done)

        elif kind == 'replan':
            self.plan_cli.call_async(PlanLook.Request()).add_done_callback(
                lambda fut, k=job[1]: self._replan_done(fut, k))

        elif kind == 'tool_change':
            self._paused = True
            self.get_logger().warn(
                f'TOOL CHANGE: put the {job[1]} in the gripper holder, then run\n'
                '  ros2 service call /makeup/continue std_srvs/srv/Trigger')

        elif kind == 'stroke':
            self._stroke_k = job[1]
            self.expand_stroke(job[1], retry=job[2] if len(job) > 2 else '')
            self.execute_jobs()

        elif kind == 'coverage':
            cli = self.cov_baseline_cli if job[1] == 'baseline' else self.cov_measure_cli
            if not cli.service_is_ready():
                self.get_logger().warn('COVERAGE: coverage_monitor not running; '
                                       'closed-loop blush off for this run')
                self.cov_result = 'no_monitor'
                return self.execute_jobs()
            cli.call_async(Trigger.Request()).add_done_callback(
                lambda fut, what=job[1]: self._coverage_done(what, fut))

        elif kind == 'move_pose':
            # 1) Straight line from where the wrist is now: keeps the arm in the same
            #    configuration (no flips or swings) and is the same every run.
            traj, how = None, ''
            if self.planner == 'hybrid':
                # Lift off the face, across, and down; a lower lift if the high one won't
                # plan (reach); a plain straight line only if neither works.
                cap = self.face_travel_cap()
                # same cheek (next stroke starts close by): a small hop; other cheek: the big lift
                same = self.same_cheek(job[1])
                lifts = (self.cfg.get('same_cheek_lift', [0.03, 0.02]) if same
                         else self.cfg.get('travel_lift', [0.10, 0.05]))
                hop_max = float(self.cfg.get('same_cheek_max_travel_rad', 1.2))
                if same:
                    small = [l for l in lifts if (lambda t: t is not None and traj_travel(t) <= hop_max)(
                        self.lifted_move(job[1], float(l)))]
                    if not small:
                        # D9 20:37: a 3 cm hop turned the joints 2.96 rad (the wrist spun 90 deg just
                        # above the cheek). A small hop must be a small arm motion; else lift high.
                        self.get_logger().info(f'Move to pose: no small hop under {hop_max:.1f} rad of '
                                               'joint travel; lifting high instead')
                        same = False
                        lifts = self.cfg.get('travel_lift', [0.10, 0.05])
                for lift in lifts:
                    traj = self.lifted_move(job[1], float(lift))
                    if traj is not None and same and traj_travel(traj) > hop_max:
                        traj = None
                    if traj is not None and cap is not None and traj_travel(traj) > cap:
                        # D9 04:28: lifted line refused (5.1 rad > 4.0), then a joint move straight to
                        # the other cheek with no lift dragged the brush over the lips
                        self.get_logger().info(f'Move to pose: lifted {float(lift) * 100:.0f} cm path '
                                               f'turns the joints {traj_travel(traj):.1f} rad (max '
                                               f'{cap:.1f} here)')
                        traj = None
                    if traj is not None:
                        how = (f' (lifted {float(lift) * 100:.0f} cm off the face'
                               + (', same cheek)' if same else ', to the other cheek)'))
                        break
                if traj is None and not self.brush_far_from_face():
                    # Never a direct line at stroke height near the face (D9 02:25: cheek -> cheek
                    # dragged the brush over the nose): up off the face, across, down, as 3 moves.
                    T_now = self.lookup_T('base_link', 'wrist_3_link')
                    if T_now is not None:
                        T_goal = T_from_pose(job[1])
                        # D9 19:48: only lifts[0] was tried and a 3 cm lift was blocked at 86% ->
                        # three strokes skipped. Try every lift height, highest first.
                        for lift in sorted({float(x) for x in lifts}, reverse=True):
                            T_up, T_high = T_now.copy(), T_goal.copy()
                            T_up[:3, 3] += lift * self.lift_dir(T_now)
                            T_high[:3, 3] += lift * self.lift_dir(T_goal)
                            if self.straight_move(pose_from_T(T_up)) is not None:
                                self.get_logger().info(f'Move to pose: lifting {lift * 100:.0f} cm off '
                                                       'the face first (up, across, down as separate moves)')
                                self.job_queue[0:0] = [('seg_straight', pose_from_T(T_up), 'up off the face'),
                                                       ('seg_free', pose_from_T(T_high)),
                                                       ('seg_straight', job[1], 'down to the stroke start')]
                                return self.execute_jobs()
                        # no straight lift at all: free (capped) path to above the stroke start, then
                        # straight down, instead of skipping this and every later stroke from here
                        lift = float(lifts[0])
                        T_high = T_goal.copy()
                        T_high[:3, 3] += lift * self.lift_dir(T_goal)
                        self.get_logger().warn('Move to pose: no straight lift off the face from here; '
                                               f'free path to {lift * 100:.0f} cm above the stroke start')
                        self.job_queue[0:0] = [('seg_free', pose_from_T(T_high)),
                                               ('seg_straight', job[1], 'down to the stroke start')]
                        return self.execute_jobs()
                if traj is None:
                    traj = self.straight_move(job[1])
                    how = ' (direct: no lifted path planned)'
                cap = self.face_travel_cap()
                if traj is not None and cap is not None and traj_travel(traj) > cap:
                    # D9 02:12: a 5.6 rad "straight" move next to the head, then a crash into the face
                    self.get_logger().warn(f'Move to pose: straight line refused (turns the joints '
                                           f'{traj_travel(traj):.1f} rad, max {cap:.1f} here); planning freely')
                    traj = None
            if traj is not None:
                self.get_logger().info(f'Move to pose: straight line{how}')
                self.record_move('straight', traj)
                return self.motion.execute(traj.joint_trajectory, self._job_done,
                                           slowdown=self.straight_slowdown())
            # 2) Fallback: free planning (RRT) to an IK answer near the current joints,
            #    with the joint-change limit below.
            if self.planner == 'hybrid':
                self.get_logger().info('Move to pose: straight line not possible, planning freely')
                self.warn_joint_limits()
            else:
                self.get_logger().info('Move to pose: planning freely (planner: rrt_only)')
            # joint line first, then RRT (4 IK answers); no big wrist re-winds near the face
            cap = self.face_travel_cap()
            planned = self.free_plan(job[1], max_travel=cap)
            if planned is None:
                return self.skip_stroke(f'could not plan the move to the stroke start '
                                        f'({MOVE_POSE_ATTEMPTS} IK attempts, max '
                                        f'{cap} rad joint travel from here)')
            traj = planned[1]
            kind_used = 'joint' if isinstance(traj, types.SimpleNamespace) else 'rrt'
            self.record_move(kind_used, traj)
            self.motion.execute(traj.joint_trajectory, self._job_done,
                                slowdown=1.0 if kind_used == 'joint' else self.cfg['move_slowdown'])

        elif kind == 'cartesian':
            _, poses, guarded = job
            traj = self.ik_planner.compute_cartesian_path(self.joint_state, poses,
                                                          slowdown=self.cfg['stroke_slowdown'])
            if traj is None:
                return self.skip_stroke('could not plan the straight-line stroke')
            self.motion.execute(traj.joint_trajectory, self._job_done,
                                slowdown=self.cfg['stroke_slowdown'], guarded=guarded)

        elif kind == 'zero_ft':
            # D10 00:04: zeroed 50 ms after long fast moves (3.9 and 7.2 rad) -> 4-6 N phantom force
            # right after (stroke 3 skipped, pan 2 rub stuck). After short moves the zero was fine.
            # Let the arm and the reading settle before zeroing, and let the new zero take effect.
            self._zero_settled(self._job_done)

        elif kind == 'dab' and self.pk_on:
            self.job_queue[0:0] = [('load_brush',)]
            self.execute_jobs()

        elif kind == 'dab':
            self.dabs += 1
            slow = self.cfg['move_slowdown']
            above = ('joints', self.joints_msg(self.cfg['dab_above_joints']), slow)
            down = ('joints', self.joints_msg(self.cfg['dab_down_joints']), slow * 2)
            self.job_queue[0:0] = [above, down, above]
            self.execute_jobs()

        elif kind == 'toggle_grip':
            self.motion.toggle_gripper(self._job_done)

        elif kind == 'pause':
            if not self.gripper_pause and str(job[1]).startswith('PICKUP'):
                self.get_logger().info(f'{job[1]}: confirmed before the start (go.sh), not pausing')
                return self.execute_jobs()
            self._paused = True
            self.get_logger().warn(f'{job[1]}, then run\n'
                                   '  ros2 service call /makeup/continue std_srvs/srv/Trigger')

        elif kind == 'brush_check':
            self._check_started = self.now_s()
            self._poll_timer = self.create_timer(0.2, lambda want=job[1]: self._brush_poll(want))

        elif kind == 'pickup':
            self._pickup_err = None
            jobs = self.pickup_jobs()
            if jobs is None and self.demo and len(job) < 2:
                # Start pose boxed in (D9 04:12: joint line blocked computer <-> camera_mount, every
                # free path a detour around the head box): up and clear first, then plan from there.
                lift = self.lift_up_traj(0.15)
                if lift is not None:
                    self.get_logger().warn('DEMO: no path to the brush from the start pose; lifting '
                                           '15 cm straight up and planning the grab from there')
                    self.job_queue.insert(0, ('pickup', 'lifted'))
                    self.record_move('straight', lift)
                    return self.motion.execute(lift.joint_trajectory, self._job_done,
                                               slowdown=self.straight_slowdown())
            if jobs is None:
                return self.fail(self._pickup_err or 'could not work out the brush grasp (tray '
                                 'frame missing: are tags 14/15 in view, use_aruco:=true?)')
            if not self.pk.get('check_brush', False):
                self.pickup_result = 'grabbed_unchecked'
            self.job_queue[0:0] = jobs
            self.execute_jobs()

        elif kind == 'tray_lock':
            if not self.tray_lock_cli.wait_for_service(timeout_sec=3.0):
                self.get_logger().warn('TRAY: /tray/lock not available (use_aruco:=true?)')
                return self.execute_jobs()

            t0 = self.now_s()

            def try_lock():
                self.tray_lock_cli.call_async(Trigger.Request()).add_done_callback(locked)

            def locked(fut):
                r = fut.result()
                if r is not None and not r.success and self.now_s() - t0 < 6.0:
                    # tags may only just be coming in (camera/ArUco start-up): keep trying
                    self.get_logger().info('TRAY: waiting for tags 14/15...',
                                           throttle_duration_sec=2.0)
                    timer = self.create_timer(0.5, lambda: (timer.cancel(), try_lock()))
                    return
                if r and r.success:
                    self.get_logger().info('TRAY: ' + r.message)
                else:
                    self.get_logger().warn('TRAY: ' + (r.message if r else 'lock failed')
                                           + ' -> are BOTH tags 14 and 15 fully in the camera view?')
                self.execute_jobs()
            try_lock()

        elif kind == 'tray_recheck':
            moved = self.tray_moved()
            if moved is not None and moved > float(self.pk.get('putback_moved_tol_m', 0.025)):
                return self.fail(f'PUT BACK stopped: the tray moved {moved * 100:.1f} cm since the start '
                                 '(tags 14/15 seen from above the hole). Not lowering the brush: take it '
                                 'out of the gripper by hand (toggle_gripper) and put it back yourself')
            if moved is None:
                self.get_logger().warn('PUT BACK: tags 14/15 not in view from above the hole; cannot check '
                                       'that the tray is still where it was locked (going down anyway)')
            else:
                self.get_logger().info(f'PUT BACK: tray still in place ({moved * 100:.1f} cm from the lock)')
            self.execute_jobs()

        elif kind == 'seg_straight':
            # one straight piece of a lifted cheek -> cheek move; no plan = skip the stroke
            traj = self.straight_move(job[1])
            cap = self.face_travel_cap()
            if traj is not None and cap is not None and traj_travel(traj) > cap:
                traj = None
            if traj is None:
                return self.skip_stroke(f'could not move {job[2]} in a straight line')
            self.get_logger().info(f'Move: {job[2]} (straight)')
            self.record_move('straight', traj)
            self.motion.execute(traj.joint_trajectory, self._job_done, slowdown=self.straight_slowdown())

        elif kind == 'seg_free':
            # across, above the face: straight if calm, else a capped free move
            cap = self.face_travel_cap()
            traj = self.straight_move(job[1])
            if traj is not None and ((cap is not None and traj_travel(traj) > cap) or not self.arm_pose_ok(
                    traj.joint_trajectory.joint_names, traj.joint_trajectory.points[-1].positions)):
                traj = None
            kind_used = 'straight'
            if traj is None:
                # a joint / RRT path can dip toward the face halfway even though both ends are high
                # (D9 04:28 brush over the lips): try a few, keep the first that stays high
                planned, low = None, None
                for attempt in range(int(self.cfg.get('across_attempts', 6))):
                    got = (self.free_plan(job[1], max_travel=cap, attempts=1) if attempt == 0 else
                           self._free_plan_seeded(job[1], self.joint_state, True, cap))
                    if got is None:
                        continue
                    drop = self.tip_drop(got[1], job[1])
                    if drop is None or drop <= float(self.cfg.get('across_max_drop_m', 0.04)):
                        planned = got
                        break
                    low = drop if low is None else min(low, drop)
                if planned is None:
                    if low is not None:
                        self.get_logger().warn(f'Move across: every path dipped the brush '
                                               f'{low * 100:.0f}+ cm toward the face')
                    return self.skip_stroke('could not move across above the face')
                traj = planned[1]
                kind_used = 'joint' if isinstance(traj, types.SimpleNamespace) else 'rrt'
            self.get_logger().info(f'Move: across above the face ({kind_used})')
            self.record_move(kind_used, traj)
            self.motion.execute(traj.joint_trajectory, self._job_done,
                                slowdown=self.straight_slowdown() if kind_used == 'straight'
                                else self.cfg['move_slowdown'])

        elif kind == 'preflight':
            self.preflight_start()

        elif kind == 'pickup_preview':
            self.pickup_preview()
            self.execute_jobs()

        elif kind == 'putback':
            jobs = self.putback_jobs()
            if jobs is None:
                return self.fail('could not work out where to put the brush back (tray frame missing)')
            if not self.pk.get('check_brush', False):
                self.pickup_result = 'returned_unchecked'
            self.job_queue[0:0] = jobs
            self.execute_jobs()

        elif kind == 'remember_lift':
            # the joints the arm really reached 13 cm above the hole: put back can go straight back
            # to them even where IK from elsewhere fails at the edge of the reach (D9 21:17)
            # a JointState like look_joints() (D9 22:47: a plain list crashed the 'joints' job)
            self.pickup_lift_joints = self.joints_msg(list(self.ordered_positions(self.joint_state)))
            return self.execute_jobs()

        elif kind == 'lift_up':
            for dz in (job[1], job[1] * 2 / 3, job[1] / 3):
                traj = self.lift_up_traj(dz)
                if traj is not None:
                    self.get_logger().info(f'Lift: {dz * 100:.0f} cm straight up off the face')
                    self.record_move('straight', traj)
                    return self.motion.execute(traj.joint_trajectory, self._job_done,
                                               slowdown=self.straight_slowdown())
            self.get_logger().warn('Lift: no straight path up; carrying on')
            return self.execute_jobs()

        elif kind == 'load_brush':
            pan = job[1] if len(job) > 1 else 'blush_pan'
            if pan != 'blush_pan':
                self.get_logger().info(f'LOAD BRUSH from {pan}')
            jobs = self.load_brush_jobs(pan)
            if jobs is None and self.demo:
                self.get_logger().warn('DEMO: could not plan rubbing the brush on the blush; skipping '
                                       'the blush loading and carrying on to the face')
                return self.execute_jobs()
            if jobs is None:
                return self.fail('could not plan rubbing the brush on the blush '
                                 '(is the tray in view? blush_pan frame missing or out of reach)')
            self.dabs += 1
            self.job_queue[0:0] = jobs
            self.execute_jobs()

        elif kind == 'force_stroke':
            self.force_stroke_start(job[1])

        elif kind == 'force_rub':
            self.force_rub_start(job[1])

        elif kind == 'tool_move':
            # Straight line first (predictable near the tray), free planning as a fallback;
            # a failure stops the routine (no stroke to skip here).
            traj = self.straight_move(job[1])
            kind_used = 'straight'
            if traj is None:
                # random free planning: more tries at the tray (one loop shouldn't stop the run)
                planned = self.free_plan(job[1], attempts=max(2 * MOVE_POSE_ATTEMPTS, self.attempts()),
                                         shortest=True)
                traj = planned[1] if planned else None
                kind_used = 'joint' if isinstance(traj, types.SimpleNamespace) else 'rrt'
            if traj is None and self.demo and len(job) < 3:
                # demo: once more, starting from the camera pose (a different start often plans)
                self.get_logger().warn('DEMO: no path to the tray from here; retrying from the camera pose')
                self.job_queue[0:0] = [('joints', self.look_joints(), self.cfg['move_slowdown']),
                                       ('wait', SETTLE_SEC), ('tool_move', job[1], 'retried')]
                return self.execute_jobs()
            if traj is None:
                return self.fail('could not plan the move above the tray')
            self.record_move(kind_used, traj)
            self.motion.execute(traj.joint_trajectory, self._job_done,
                                slowdown=self.straight_slowdown() if kind_used == 'straight'
                                else 1.0 if kind_used == 'joint' else self.cfg['move_slowdown'])

        elif kind == 'cartesian_strict':
            _, poses, guarded, slow = job
            traj = self.ik_planner.compute_cartesian_path(self.joint_state, poses, slowdown=slow)
            if traj is None and self.demo:
                self.get_logger().warn('DEMO: straight line at the tray did not plan; retrying finer')
                traj = self.ik_planner.compute_cartesian_path(self.joint_state, poses, slowdown=slow,
                                                              max_step=0.0025)
            if traj is None:
                return self.fail('could not plan a straight-line move at the tray')
            self.motion.execute(traj.joint_trajectory, self._job_done, slowdown=slow,
                                guarded=guarded)

        else:
            self.get_logger().error(f'Unknown job type {kind}, skipping')
            self.execute_jobs()

    def _job_done(self, ok, info):
        if not ok:
            return self.fail(info)
        if self._current_kind == 'cartesian':
            self.strokes_done += 1
            k = getattr(self, '_stroke_k', None)
            if k is not None and k < len(self.stroke_sides) and self.stroke_sides[k]:
                self.cov_strokes_since[self.stroke_sides[k]] += 1
        self.execute_jobs()

    def _wait_done(self):
        self._wait_timer.cancel()
        self.destroy_timer(self._wait_timer)
        self.execute_jobs()

    def _continue_cb(self, request, response):
        if not self._paused:
            response.success, response.message = False, 'nothing is waiting'
            return response
        self._paused = False
        response.success, response.message = True, 'continuing'
        self.started_pub.publish(Bool(data=True))         # setup_check stops drawing / IK checks
        self.execute_jobs()
        return response

    def _plan_done(self, fut):
        res = fut.result()
        if res is None or not res.success:
            why = res.message if res else 'no response'
            if self._aimed and self.look_plan:
                # The look from the AUTO AIM pose failed (e.g. the brush hides part of the
                # face from close up), but the first look already found it. The head does
                # not move, so its strokes (in base_link) are still valid: use them.
                self.get_logger().warn(f'Second look failed ({why}); using the strokes from '
                                       'the first look instead')
                self.job_queue[0:0] = self.grab_jobs() + self.stroke_jobs()
                return self.execute_jobs()
            if self.demo and self._look_retries < 3:
                self._look_retries += 1
                self.get_logger().warn(f'DEMO: face not planned ({why}); looking again '
                                       f'({self._look_retries}/3)')
                self.job_queue[0:0] = [('wait', 1.0), ('plan_look',)]
                return self.execute_jobs()
            return self.fail(f'face_geometry could not plan the look: {why}')
        self.look_plan = [(p, a, list(s.poses), r) for p, a, s, r in
                          zip(res.products, res.approaches, res.strokes, res.retreats)]
        self.get_logger().info(f'{res.message}. Check /stroke_markers in RViz.')
        _, level, msg = self.head_reach([s.poses for s in res.strokes])
        if level == 'ok':
            self.get_logger().info(msg)
        else:
            self.get_logger().warn(msg)                    # a warning: the routine still runs
        if self.cfg.get('auto_aim', True) and not self._aimed and not self.dry_run:
            self._aimed = True
            target = self.aim_at_face()
            if target is not None:
                # Go to the better camera pose, look again from there, then plan the strokes.
                self.start_joints = target          # the new home pose for this run
                self.job_queue[0:0] = [('joints', target, self.cfg['move_slowdown']),
                                       ('wait', SETTLE_SEC), ('plan_look',)]
                return self.execute_jobs()
        self.job_queue[0:0] = self.grab_jobs() + self.stroke_jobs()
        self.execute_jobs()

    def nearest_first(self, order):
        """Strokes sorted by how close their start is to the blush pan (where the brush is when the
        strokes begin, look_once), keeping each cheek's strokes together and in their own order."""
        T_pan = self.lookup_T('base_link', 'blush_pan')
        if T_pan is None:
            return order
        pan = T_pan[:3, 3]

        def start(k):
            poses = self.look_plan[k][2]
            return T_from_pose(poses[0])[:3, 3] if poses else pan
        sides = {}
        for k in order:                                   # group: same side of the face centre
            sides.setdefault(bool(start(k)[0] > np.mean([start(j)[0] for j in order])), []).append(k)
        groups = sorted(sides.values(), key=lambda g: min(np.linalg.norm(start(k) - pan) for k in g))
        new = [k for g in groups for k in g]
        if new != order:
            self.get_logger().info('Stroke order: nearest cheek to the blush pan first: '
                                   + ', '.join(str(k + 1) for k in new))
        return new

    def _skin_cb(self, msg):
        try:
            self.skin = json.loads(msg.data)
        except ValueError:
            self.skin = None
            return
        # every reading this run, per cheek: one look can be far off (D9 22:47: right cheek 25.9 at
        # the pre-flight, 60.4 two seconds later from the same pose)
        hist = getattr(self, 'skin_history', {})
        for ch in self.skin.get('cheeks') or []:
            hist.setdefault(ch['name'], []).append(float(ch['ita']))
        self.skin_history = hist

    def cheek_groups(self, order):
        """The strokes in `order` split into cheeks (consecutive strokes on the same side of the face
        centre, as nearest_first leaves them)."""
        def x(k):
            poses = self.look_plan[k][2]
            return T_from_pose(poses[0])[0, 3] if poses else 0.0
        mid = np.mean([x(k) for k in order]) if order else 0.0
        groups = []
        for k in order:
            side = x(k) > mid
            if groups and groups[-1][0] == side:
                groups[-1][1].append(k)
            else:
                groups.append((side, [k]))
        return [g for _, g in groups]

    def make_shade_plan(self, order):
        """shade_by_skin: for each cheek, the blush pan to load from: skin lighter than the
        threshold ITA -> light_pan (circular), darker -> dark_pan (rectangular). Needs /skin_tone
        and both pan frames; otherwise None (one load from blush_pan, as before)."""
        sc = self.cfg.get('shade_by_skin') or {}
        log = self.get_logger()
        if not (sc.get('enabled', False) and self.look_once and self.pk_on):
            return None
        light, dark = sc.get('light_pan', 'blush_pan'), sc.get('dark_pan', 'blush_pan_2')
        cheeks = [dict(ch) for ch in ((self.skin or {}).get('cheeks') or [])]
        hist = getattr(self, 'skin_history', {})
        for ch in cheeks:                         # mean of every reading this run for that cheek
            vals = hist.get(ch['name']) or [ch['ita']]
            ch['ita'] = float(np.mean(vals))
            if len(vals) > 1:
                log.info(f"SHADE: {ch['name'].replace('_', ' ')}: ITA readings "
                         + ', '.join(f'{v:.0f}' for v in vals) + f" -> mean {ch['ita']:.1f} deg")
        if not cheeks:
            log.warn('SHADE: no skin tone reading from the face; using the light pan for both cheeks')
            self.shades_summary = 'no_skin_reading'
            return None
        if self.lookup_T('base_link', dark) is None:
            log.warn(f'SHADE: no {dark} frame (tray.blush_offset_2 not set?); using {light} for both')
            self.shades_summary = 'no_second_pan'
            return None
        thr = float(sc.get('ita_threshold_deg', 28.0))
        # Relative (default): the darker cheek gets the dark pan, the lighter one the light pan, if
        # they differ by min_difference_deg. D9 21:13: room light moved the darker cheek's reading
        # from 9 to 26-31 deg between runs, across the fixed 28 deg line -> both "light". The gap
        # between the cheeks (82 vs 26, 86 vs 31, 67 vs 9) stays large under any light.
        itas = [ch['ita'] for ch in cheeks]
        relative = (sc.get('mode', 'relative') == 'relative' and len(cheeks) >= 2
                    and max(itas) - min(itas) >= float(sc.get('min_difference_deg', 15.0)))
        if relative:
            log.info(f'SHADE: cheeks differ by {max(itas) - min(itas):.0f} deg ITA: darker cheek -> '
                     'dark pan, lighter -> light pan')
        plan, summary = {}, []
        for g in self.cheek_groups(order):
            starts = [T_from_pose(self.look_plan[k][2][0])[:3, 3] for k in g if self.look_plan[k][2]]
            if not starts:
                continue
            c = np.mean(starts, axis=0)
            near = min(cheeks, key=lambda ch: np.linalg.norm(np.array(ch['xyz']) - c))
            if relative:
                pan = dark if near['ita'] == min(itas) else light
            else:
                pan = light if near['ita'] >= thr else dark
            kind = 'light pan (circular)' if pan == light else 'dark pan (rectangular)'
            desc = (f"strokes {', '.join(str(k + 1) for k in g)} on the {near['name'].replace('_', ' ')}: "
                    f"ITA {near['ita']:.1f} deg ({near['class']}) -> {kind}")
            log.info('SHADE: ' + desc)
            plan[g[0]] = (pan, desc)
            summary.append(f"{near['name'].split('_')[0]}:{'light' if pan == light else 'dark'}")
        # light cheek first, then dark (team D9 21:10: the lighter blush goes on first, and only the
        # second pan gets the other colour on the brush); otherwise keep the nearest-first order
        groups = sorted([g for g in self.cheek_groups(order) if g[0] in plan],
                        key=lambda g: plan[g[0]][0] != light)
        self.shade_order = [k for g in groups for k in g] or None
        if self.shade_order and self.shade_order != order:
            log.info('SHADE: stroke order changed to light cheek first: '
                     + ', '.join(str(k + 1) for k in self.shade_order))
        self.shades_summary = ','.join(summary) or 'none'
        return plan or None

    def grab_jobs(self):
        """look_once: the grab and the blush loading, queued once the face is planned."""
        if not self._grab_after_look:
            return []
        self._grab_after_look = False
        self.get_logger().info('LOOK ONCE: face planned at the start pose; now grab -> load -> '
                               'strokes -> put back without coming back here in between')
        jobs = [('pickup',)]
        if self.pk.get('check_brush', False):
            jobs += [('joints', self.look_joints(), self.cfg['move_slowdown']), ('wait', SETTLE_SEC),
                     ('brush_check', False)]
        order = list(range(len(self.look_plan)))
        if self.cfg.get('nearest_cheek_first', True):
            order = self.nearest_first(order)
        self.shade_plan = self.make_shade_plan(order)
        if self.shade_plan:
            return jobs                  # loading happens per cheek (stroke_jobs)
        return jobs + [('load_brush',)]

    def _replan_done(self, fut, k):
        """Use the fresh plan (face found again) for the remaining strokes."""
        res = fut.result()
        if res is None or not res.success:
            # The head does not move: keep the strokes from the last good look and carry on.
            self.get_logger().warn(f'Face not found again before stroke {k + 1} '
                                   f'({res.message if res else "no response"}); keeping the last plan')
            return self.execute_jobs()
        new = [(p, a, list(s.poses), r) for p, a, s, r in
               zip(res.products, res.approaches, res.strokes, res.retreats)]
        if len(new) != len(self.look_plan):
            self.get_logger().warn(f'Face re-check planned {len(new)} strokes instead of '
                                   f'{len(self.look_plan)} (part of the face hidden?); keeping the last plan')
            return self.execute_jobs()
        self.look_plan = new
        self.get_logger().info(f'Face found again, stroke {k + 1} re-planned')
        self.execute_jobs()

    # ------------------------------------------------------------------
    # Brush pickup + loading (tray frame from tags 14/15, grasp taught relative to tag 16)
    # ------------------------------------------------------------------
    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _brush_cb(self, msg):
        self.brush_present = (bool(msg.data), self.now_s())

    def _brush_poll(self, want):
        val, t = self.brush_present
        fresh = val is not None and t >= self._check_started
        if not fresh and self.now_s() - self._check_started < float(self.pk['check_timeout_s']):
            return
        self._poll_timer.cancel()
        self.destroy_timer(self._poll_timer)
        if not fresh:
            if self.pickup_result == 'not_run':
                self.pickup_result = 'running'
            self.get_logger().warn('BRUSH CHECK: no answer from tray_frame (hole next to tag 16 not '
                                   'in view, or use_aruco:=false); carrying on without it')
            return self.execute_jobs()
        stage = 'start' if self.pickup_result == 'not_run' else (
            'pickup' if self.pickup_result == 'running' else 'putback')
        if val == want:
            msg = {'start': 'brush is in its holder', 'pickup': 'holder is empty: pickup worked',
                   'putback': 'brush is back in its holder: put-back worked'}[stage]
            self.pickup_result = {'start': 'running', 'pickup': 'picked_up',
                                  'putback': 'picked_up_and_returned'}[stage]
            self.get_logger().info('BRUSH CHECK: ' + msg)
            return self.execute_jobs()
        if self.dry_run:
            self.get_logger().warn('BRUSH CHECK (dry run, carrying on): brush '
                                   + ('NOT in its holder' if not val else 'still in its holder'))
            if stage == 'start':
                self.pickup_result = 'running'
            return self.execute_jobs()
        if stage == 'pickup':
            self.pickup_result = 'missed'
        elif stage == 'putback':
            self.pickup_result = 'putback_missed'
        self.fail('BRUSH CHECK: ' + ('the brush is not in its holder; put it in and start again'
                                     if want else 'the brush is still in its holder: the pickup '
                                     'missed (check the grasp in robot.yaml pickup)'))

    def lookup_T(self, target, source):
        try:
            return T_from_transform(self.tf_buffer.lookup_transform(target, source, Time()))
        except TransformException as e:
            self.get_logger().error(f'No transform {target} <- {source}: {e}')
            return None

    def tray_up(self):
        T = self.lookup_T('base_link', 'tray')
        return (T[:3, 2] if T is not None else np.array([0.0, 0.0, 1.0])), T

    def grasp_poses(self):
        """(grasp, above, lift) wrist poses in base_link, or None."""
        g = self.pk['grasp_in_frame']
        T_frame = self.lookup_T('base_link', self.pk['grasp_frame'])
        if T_frame is None or not g or len(g) != 7:
            return None
        T_grasp = T_frame @ make_T(rot=R.from_quat(g[3:7]).as_matrix(), trans=g[:3])
        if getattr(self, 'grasp_flipped', False):
            # same grasp turned 180 deg about the brush axis: the parallel jaws hold the round handle
            # the same way, the wrist and camera sit on the other side (D9 21:28: the tray slid and
            # turned, no arm pose reached the usual grasp at 0.73 m)
            T_grasp = T_grasp @ make_T(rot=R.from_euler('z', np.pi).as_matrix())
        up, _ = self.tray_up()
        T_above, T_lift = T_grasp.copy(), T_grasp.copy()
        T_above[:3, 3] += float(self.pk['approach_m']) * up
        T_lift[:3, 3] += float(self.pk['lift_m']) * up
        return T_grasp, T_above, T_lift

    def pickup_preview(self):
        """Dry run of the grab: log + draw the poses, check IK and the first move. No motion."""
        log = self.get_logger()
        poses = self.grasp_poses()
        if poses is None:
            log.error('PICKUP PREVIEW: no tray frame (tags 14/15 not seen?) -> the grab could not start')
            self.pickup_result = 'preview_no_tray'
            return
        names = ('grasp', 'above (6 cm)', 'lifted (5 in)')
        cols = ((0.1, 0.9, 0.1), (1.0, 0.8, 0.0), (0.2, 0.6, 1.0))
        brush = np.r_[self.cfg['brush_tip_in_wrist'], 1.0]
        arr, ok_all = MarkerArray(), True
        for k, (T, name, col) in enumerate(zip(poses, names, cols)):
            ik = self.ik_planner.compute_ik_pose(self.joint_state, pose_from_T(T))
            ok_all &= ik is not None
            tip = T @ brush
            log.info(f'PICKUP PREVIEW {name}: wrist at ' + ', '.join(f'{v:.3f}' for v in T[:3, 3])
                     + ' | brush tip at ' + ', '.join(f'{v:.3f}' for v in tip[:3])
                     + f' (base_link) | IK {"OK" if ik is not None else "FAILED"}')
            for j, (p, scale) in enumerate(((T[:3, 3], 0.025), (tip[:3], 0.012))):
                m = Marker()
                m.header.frame_id, m.ns, m.id = 'base_link', 'pickup', 2 * k + j
                m.type, m.action = Marker.SPHERE, Marker.ADD
                m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in p)
                m.pose.orientation.w = 1.0
                m.scale.x = m.scale.y = m.scale.z = scale
                m.color.r, m.color.g, m.color.b, m.color.a = (*col, 0.9 if j == 0 else 0.5)
                arr.markers.append(m)
        T_pan = self.lookup_T('base_link', 'blush_pan')
        if T_pan is not None:
            m = Marker()
            m.header.frame_id, m.ns, m.id = 'base_link', 'pickup', 99
            m.type, m.action = Marker.CYLINDER, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in T_pan[:3, 3])
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 2 * float(self.pk['rub_radius_m']) + 0.01
            m.scale.z = 0.004
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.3, 0.6, 0.9
            arr.markers.append(m)
            log.info('PICKUP PREVIEW blush_pan (rub circles, pink disc): '
                     + ', '.join(f'{v:.3f}' for v in T_pan[:3, 3]) + ' (base_link)')
        self._pickup_markers = arr
        self.pickup_marker_pub.publish(arr)
        whole = self.stroke_plans(pose_from_T(poses[1]), [pose_from_T(poses[0]), pose_from_T(poses[2])],
                                  near_face=False)
        log.info('PICKUP PREVIEW: whole grab (down + lift) ' + ('plans OK' if whole is not None
                 else 'does NOT plan: ' + self.reach_message(poses[0])))
        ok_all &= whole is not None
        first = self.straight_move(pose_from_T(poses[1]))
        log.info('PICKUP PREVIEW: first move (start pose -> 6 cm above the handle) '
                 + ('plans as a straight line' if first is not None else
                    'needs free planning (no straight line)'))
        self.pickup_result = 'preview_ok' if ok_all else 'preview_ik_failed'
        log.info('PICKUP PREVIEW: ' + ('all three poses reachable. In RViz add MarkerArray '
                 '/pickup_markers: big spheres = wrist (green grasp, yellow above, blue lifted), '
                 'small = brush tip. The green small sphere should sit on the bristles in the hole.'
                 if ok_all else 'some pose is NOT reachable (see above): move the tray/arm closer.'))

    def reach_message(self, T):
        d = float(np.hypot(T[0, 3], T[1, 3]))
        return (f'could not plan the whole grab from the start pose (brush {d:.2f} m from the robot '
                'base). Either no direct path from the start pose to above the handle (try a '
                'start pose closer to above the tray), or the grab / lift is out of reach '
                f'(beyond ~0.80 m: move the tray closer). Nothing moved.')

    def head_reach(self, stroke_poses):
        """Face distance from the robot base (horizontal, mean of the stroke points; same idea as
        face_geometry's head_dist) -> (dist, level, message). level: ok | far | out | close.
        D9 03:44: head_dist 0.78 m -> 3 of 4 strokes unreachable (UR7e reach ~0.85 m, the wrist
        sits ~30 cm above the cheek with the brush pointing down)."""
        pts = [(p.position.x, p.position.y) for poses in stroke_poses for p in poses]
        if not pts:
            return None, 'ok', ''
        c = np.mean(np.array(pts), axis=0)
        d = float(np.hypot(*c))
        far = max(float(np.hypot(*p)) for p in pts)
        hr = self.cfg.get('head_reach', {})
        aim, warn = float(hr.get('aim_max_m', 0.70)), float(hr.get('warn_m', 0.72))
        out, close = float(hr.get('stop_m', 0.82)), float(hr.get('too_close_m', 0.40))
        self.head_dist = d
        where = f'face {d:.2f} m from the robot base (farthest stroke {far:.2f} m)'
        if d > out:
            return d, 'out', (f'HEAD OUT OF REACH: {where}. Move the head {100 * (d - aim):.0f} cm '
                              f'straight toward the robot base (aim {aim - 0.08:.2f}-{aim:.2f} m)')
        if d > warn:
            return d, 'far', (f'HEAD TOO FAR: {where}. Strokes may be skipped or slow to plan. Move '
                              f'the head ~{100 * (d - aim):.0f} cm toward the robot base '
                              f'(aim {aim - 0.08:.2f}-{aim:.2f} m)')
        if d < close:
            return d, 'close', (f'HEAD VERY CLOSE: {where}. The arm may fold into itself; move the '
                                f'head ~{100 * (aim - 0.08 - d):.0f} cm away from the robot base')
        return d, 'ok', f'head distance OK ({d:.2f} m)'

    def head_hint(self):
        """Extra line for a stroke that could not be reached, if the head is the likely cause."""
        aim = float(self.cfg.get('head_reach', {}).get('aim_max_m', 0.70))
        if self.head_dist is not None and self.head_dist > aim:
            return (f' Likely cause: the face is {self.head_dist:.2f} m from the robot base; move the '
                    f'head ~{100 * (self.head_dist - aim):.0f} cm toward the base next run.')
        return ''

    def preflight_start(self):
        """Demo mode, before anything moves: tray locked, grab plans, force sensor reads,
        face found. Any failure -> stop with a checklist (nothing moved); all OK -> routine."""
        log, probs, oks = self.get_logger(), [], []
        log.info('PREFLIGHT: checking tray, grab, force sensor and face before moving...')

        def finish():
            if probs:
                self.job_queue.clear()
                log.error('PREFLIGHT FAILED (nothing moved). Ctrl+C once, fix, then run again:\n'
                          + '\n'.join(f'  - {p}' for p in probs)
                          + ('\n  (OK: ' + ', '.join(oks) + ')' if oks else ''))
                self.run_summary('preflight_failed', ' | '.join(probs))
                return
            self._preflighted = True
            log.info('PREFLIGHT OK: ' + ', '.join(oks) + ' -> starting the routine')
            self.job_queue = self.build_routine()
            self.execute_jobs()

        # Order: face (moves the head box into the planning scene) -> grab -> force sensor.
        # D9 04:12: the grab was checked BEFORE the head box moved to the face (now 0.65 m, nearer
        # the tray side), passed, and then could not be planned for real.
        def face_step():
            if self.test_mode == 'pickup':
                return grab_step()

            def got(fut):
                res = fut.result()
                if res is not None and res.success and len(res.strokes):
                    oks.append(f'face found ({len(res.strokes)} strokes)')
                    _, level, msg = self.head_reach([s.poses for s in res.strokes])
                    if level == 'out':
                        probs.append(msg)                   # stop before anything moves
                    elif level != 'ok':
                        log.warn(msg)                       # warning only; the routine still runs
                        oks.append(msg.split(':')[0].lower() + ' (warning)')
                    else:
                        oks.append(msg)
                else:
                    probs.append('FACE: ' + (res.message if res else 'no response from face_geometry')
                                 + ' -> the face must be in the camera view from the start pose')
                # give face_geometry a moment to place the head box before planning the grab
                timer = self.create_timer(0.5, lambda: (timer.cancel(), grab_step()))
            self.plan_cli.call_async(PlanLook.Request()).add_done_callback(got)

        def force_step():
            force = self.motion.force_avg(1.0)
            if force is None:
                probs.append('FORCE SENSOR: no readings on ' + str(self.cfg.get('force_topic'))
                             + ' -> is the UR driver running (force_torque_sensor_broadcaster)?')
            else:
                oks.append(f'force sensor OK ({force:.1f} N)')
            finish()

        def grab_step():
            if not self.pk_on or not self._tray_ok:
                return force_step()
            self._pickup_err = None
            if self.pickup_jobs() is None:
                # a warning: the routine lifts 15 cm and plans the grab again from there (demo)
                msg = ('GRAB not plannable from the start pose (will lift 15 cm and try again): '
                       + (self._pickup_err or 'grasp could not be worked out')
                             + ' -> the head or the tray may be in the arm\'s way from the start pose: '
                             'move the head a little sideways, away from the tray (keep it 0.62-0.70 m '
                             'from the base), or the tray a little closer to the robot base')
                log.warn(msg)
                oks.append('grab from the start pose NOT OK (warning)')
            else:
                oks.append('grab plans OK')
            force_step()

        self._tray_ok = False
        if not self.pk_on:
            return face_step()
        if not self.tray_lock_cli.wait_for_service(timeout_sec=3.0):
            probs.append('TRAY: /tray/lock not available -> launch with use_aruco:=true')
            return face_step()
        t0 = self.now_s()

        def try_lock():
            self.tray_lock_cli.call_async(Trigger.Request()).add_done_callback(locked)

        def locked(fut):
            r = fut.result()
            if r is not None and r.success:
                oks.append('tray locked')
                self._tray_ok = True
                return face_step()
            if self.now_s() - t0 < 6.0:
                timer = self.create_timer(0.5, lambda: (timer.cancel(), try_lock()))
                return
            probs.append('TRAY: tags 14+15 not seen together -> both tags fully in the camera view '
                         'from the start pose')
            face_step()
        try_lock()

    def putback_jobs(self):
        """Above the hole (lift height) -> straight down -> open -> straight up."""
        poses = self.grasp_poses()
        if poses is None:
            return None
        T_grasp, T_above, T_lift = poses
        slow = self.straight_slowdown()
        # Arrive from straight above: free move to `putback_clear_m` above the lift pose, then
        # a straight line down. The tray and the other brush holder are not in the planning
        # scene, and a free move straight to the lift pose swung the hanging brush sideways at
        # holder height (team, Dec 8 evening: nearly hit the other holder).
        clear = float(self.pk.get('putback_clear_m', 0.10))
        T_high = T_lift.copy()
        T_high[:3, 3] += clear * self.tray_up()[0]
        # 'tray_recheck' before going down: the tray may have been moved by hand mid-run
        # (D9 03:33: rig moved after the lock -> the brush went into the blush pan and knocked it over)
        first = [('tool_move', pose_from_T(T_lift)), ('wait', 1.0), ('tray_recheck',)]
        if clear > 0 and self.ik_planner.compute_ik_pose(self.joint_state, pose_from_T(T_high)) is not None:
            first = [('tool_move', pose_from_T(T_high)), ('wait', 1.0), ('tray_recheck',),
                     ('cartesian_strict', [pose_from_T(T_lift)], False, slow)]
            self.get_logger().info(f'PUT BACK: coming in from {clear * 100:.0f} cm above, straight down '
                                   'into the hole')
        elif getattr(self, 'pickup_lift_joints', None) is not None:
            # D9 21:17: hole 0.745 m from the base, at the edge of the reach: IK for the lift pose
            # failed 40 times (from the cheek and from the camera pose) and the run stopped holding the
            # brush. The pickup reached that exact pose (tray locked since), so go back to its joints.
            self.get_logger().warn('PUT BACK: the high approach is out of reach; going back to the '
                                   'joints the pickup lift reached above the hole')
            # D10 02:09: after strokes at roll +180 the way back to those joints had to unwind the wrist
            # half a turn; every direct path ran the camera mount into the forearm and every free path
            # was a long detour -> stopped holding the brush. The brush lies on the wrist axis, so the
            # same lift pose with wrist 3 turned 180 deg (as the flipped grasp) holds it in the same
            # place: take whichever of the two is closer to the wrist now, and turn the grasp with it.
            lift = list(self.pickup_lift_joints.position)
            now_w3 = self.ordered_positions(self.joint_state)[5]
            cands = [w for w in (lift[5], lift[5] + math.pi, lift[5] - math.pi) if abs(w) <= 2 * math.pi]
            w3 = min(cands, key=lambda w: abs(w - now_w3))
            target = self.pickup_lift_joints
            if abs(w3 - lift[5]) > 1.0:
                lift[5] = w3
                target = self.joints_msg(lift)
                flip = make_T(rot=R.from_euler('z', np.pi).as_matrix())
                T_grasp, T_above = T_grasp @ flip, T_above @ flip
                self.get_logger().info('PUT BACK: using the lift pose with the wrist turned 180 deg '
                                       f'(wrist 3 {now_w3:+.2f} rad now; {lift[5]:+.2f} instead of '
                                       f'{self.pickup_lift_joints.position[5]:+.2f})')
            first = [('lift_up', float(self.cfg.get('travel_lift', [0.15])[0])),
                     ('joints', target, self.cfg['move_slowdown']),
                     ('wait', 1.0), ('tray_recheck',)]
        else:
            self.get_logger().warn('PUT BACK: the high approach is out of reach; going straight to '
                                   'the lift pose (watch the other brush holder)')
        return first + [
                ('cartesian_strict', [pose_from_T(T_grasp)], False, slow),
                ('toggle_grip',), ('wait', float(self.pk['grip_wait_s'])),
                ('cartesian_strict', [pose_from_T(T_above)], False, slow)]

    def pickup_jobs(self):
        """Above the handle -> straight down onto it -> close -> lift straight up."""
        poses = self.grasp_poses()
        if poses is None:
            return None
        T_grasp, T_above, T_lift = poses
        # Check the WHOLE grab on paper before moving: down onto the handle AND the lift.
        # (D8 02:08: it went down and closed, then the lift was out of reach at 0.86 m
        # from the base and the arm was left holding the brush.)
        ok = self.stroke_plans(pose_from_T(T_above), [pose_from_T(T_grasp), pose_from_T(T_lift)],
                               near_face=False) is not None
        if not ok and self.pk.get('try_flipped_grasp', True) and not getattr(self, 'grasp_flipped', False):
            self.grasp_flipped = True
            T_grasp, T_above, T_lift = self.grasp_poses()
            ok = self.stroke_plans(pose_from_T(T_above), [pose_from_T(T_grasp), pose_from_T(T_lift)],
                                   near_face=False) is not None
            if ok:
                self.get_logger().warn('PICKUP: the usual grasp is out of reach; using it turned 180 deg '
                                       'about the brush axis (same hold, wrist on the other side)')
            else:
                self.grasp_flipped = False
                T_grasp, T_above, T_lift = self.grasp_poses()
        if not ok:
            # say WHY (D9 21:25-21:33: four runs of "Cartesian path only 92-98%" + IK -31 and no
            # reason): replan the straight line to above the handle with the diagnosis on; it
            # prints "WHY: REACH ..." or the two parts that collide. On paper only, nothing moves.
            self.get_logger().warn('PICKUP: checking why the grab cannot be planned (a few seconds)...')
            self.ik_planner.compute_cartesian_path(self.joint_state, [pose_from_T(T_above)],
                                                   explain=True, jump_fallback=False)
            T_tray = self.lookup_T('base_link', self.pk['grasp_frame'])
            yaw = '' if T_tray is None else (f'; tray turned {np.degrees(np.arctan2(T_tray[1, 0], T_tray[0, 0])):.0f} '
                                             'deg about vertical (tag 14 -> 15 direction)')
            self._pickup_err = self.reach_message(T_grasp) + yaw
            return None
        slow = self.straight_slowdown()
        wait = float(self.pk['grip_wait_s'])
        self.get_logger().info('PICKUP: grasp at ' + ', '.join(f'{v:.3f}' for v in T_grasp[:3, 3])
                               + f' m (base_link), lift {self.pk["lift_m"] * 100:.0f} cm')
        return [('tool_move', pose_from_T(T_above)),
                ('cartesian_strict', [pose_from_T(T_grasp)], False, slow),
                ('toggle_grip',), ('wait', wait),
                ('cartesian_strict', [pose_from_T(T_lift)], False, slow),
                ('remember_lift',)]

    def load_brush_jobs(self, pan='blush_pan'):
        """Down onto the blush, small circles pressed into the powder, back up (guarded)."""
        T_pan = self.lookup_T('base_link', pan)
        up, T_tray = self.tray_up()
        if T_pan is None or T_tray is None:
            return None
        x = T_tray[:3, 0]
        z = -up                                       # brush points down into the pan
        Rt = np.column_stack([x, np.cross(z, x), z])
        c = T_pan[:3, 3]
        r, press = float(self.pk['rub_radius_m']), float(self.pk['rub_press_m'])
        # D9 21:10 team: smaller circles in the rectangular hot pink pan (its shape)
        r = float(((self.cfg.get('shade_by_skin') or {}).get('rub_radius_m') or {}).get(pan, r))
        n = int(self.pk['rub_circles']) * int(self.pk['rub_points'])
        ang = np.linspace(0, 2 * np.pi * int(self.pk['rub_circles']), n + 1)
        ex, ey = T_tray[:3, 0], T_tray[:3, 1]

        def tip(p):
            return pose_from_T(make_T(rot=Rt, trans=p))
        tips = [tip(c - press * up + r * (np.cos(a) * ex + np.sin(a) * ey)) for a in ang]
        approach = tip(c + float(self.pk['rub_approach_m']) * up + r * ex)
        retreat = tip(c + float(self.pk['rub_approach_m']) * up)
        brush = self.cfg['brush_tip_in_wrist']
        best = None
        # Rolls in the preferred order: with look_once the strokes start from the pan, and only the
        # -90 deg loading left the wrist where the cheeks are reachable (D9: 02:37/02:47 loaded at -90
        # -> strokes done; 03:00 at +90, 03:08 at 0 -> every stroke unreachable). Take the first one
        # with a good margin, else the best margin as before.
        order = [float(v) for v in self.pk.get('load_roll_order',
                                                 self.cfg.get('free_roll_deg', [0, 90, -90, 180]))] or [0.0]
        for roll in order:
            a_w, to_w = self.stroke_wrist_poses(approach, tips + [retreat], brush, roll)
            score = self.stroke_plans(a_w, to_w, near_face=False)      # at the blush pan
            if score is not None and (best is None or score > best[0]):
                best = (score, roll, a_w, to_w)
            if score is not None and score >= float(self.pk.get('load_roll_good_margin', 0.5)):
                best = (score, roll, a_w, to_w)
                break                                                 # preferred roll, good enough
        if best is None:
            return None
        score, roll, a_w, to_w = best
        fcfg = {**fc.DEFAULTS, **(self.pk.get('force_control') or {})}
        if fcfg.get('enabled', True):
            self.get_logger().info(f'LOAD BRUSH (force PI, target {fcfg["target_n"]:.1f} N): '
                                   f'{self.pk["rub_circles"]} circles of {r * 1000:.0f} mm, '
                                   f'roll {roll:+.0f} deg, margin {score:.2f}')
            ctx = dict(c=c, up=up, Rt=Rt, ex=ex, ey=ey, r=r, roll=roll, approach=approach,
                       cfg=fcfg, n_circles=int(self.pk['rub_circles']),
                       pts=int(self.pk['rub_points']),
                       retreat_h=float(self.pk['rub_approach_m']))
            return [('tool_move', a_w), ('zero_ft',), ('force_rub', ctx)]
        self.get_logger().info(f'LOAD BRUSH: {self.pk["rub_circles"]} circles of '
                               f'{r * 1000:.0f} mm on the blush, roll {roll:+.0f} deg, margin {score:.2f}')
        return [('tool_move', a_w), ('zero_ft',),
                ('cartesian_strict', to_w, True, self.cfg['stroke_slowdown'])]

    # ------------------------------------------------------------------
    # Force-controlled brush loading (force_control.py has the PI controller)
    # ------------------------------------------------------------------
    def _zero_settled(self, on_done, tries=0):
        """Wait ft_zero_settle_s, zero the F/T sensor, wait ft_zero_after_s, check the reading.

        D10 00:23 (stroke 3): right after a re-zero 25 mm off the face the sensor read 5.5-5.9 N
        and stayed there while the brush backed 6 cm away, so that zero did not hold. Now the
        reading is checked after every zero: above ft_zero_check_n -> zero again (up to
        ft_zero_retries). Before/after forces and the driver's answer are logged."""
        settle = float(self.cfg.get('ft_zero_settle_s', 1.5))
        after = float(self.cfg.get('ft_zero_after_s', 0.3))
        limit = float(self.cfg.get('ft_zero_check_n', 1.0))
        retries = int(self.cfg.get('ft_zero_retries', 2))

        def _check(ok, msg, before):
            now = self.motion.force_avg(0.2)
            fmt = lambda v: 'n/a' if v is None else f'{v:.1f} N'
            if now is not None and now > limit and tries < retries:
                self.get_logger().warn(f'F/T ZERO: did not hold ({fmt(before)} before, {fmt(now)} after, '
                                       f'driver: {msg}); zeroing again ({tries + 1}/{retries})')
                return self._zero_settled(on_done, tries + 1)
            if now is not None and now > limit:
                self.get_logger().warn(f'F/T ZERO: still {fmt(now)} after {retries + 1} zeros '
                                       f'(driver: {msg}); carrying on, force readings may be off')
            else:
                self.get_logger().info(f'F/T ZERO: {fmt(before)} -> {fmt(now)} ({msg})')
            on_done(True, msg)

        def _zero():
            before = self.motion.force_avg(0.2)
            self.motion.zero_ft_sensor(lambda ok, msg: self._delay(after, lambda: _check(ok, msg, before)))
        self._delay(settle if tries == 0 else 0.5, _zero)

    def _delay(self, sec, fn):
        """Call fn once after sec seconds (one-shot timer)."""
        if sec <= 0:
            return fn()
        t = self.create_timer(sec, lambda: (t.cancel(), fn()))

    def force_rub_start(self, ctx):
        self._fr = dict(ctx, pi=fc.ForcePI(ctx['cfg']), phase='search', circle=0,
                        t0=self.now_s(), rows=[])
        self.dabs += 1
        # quick straight move down to `start_above_m` above the expected powder top
        z0 = float(ctx['cfg']['start_above_m'])
        self._fr['z0'] = z0
        self._fr_move([self._fr_tip(0.0, ang=0.0)], self._fr_after_move)

    def _fr_tip(self, depth, ang=0.0):
        f = self._fr
        p = (f['c'] + (f['z0'] - depth) * f['up']
             + f['r'] * (np.cos(ang) * f['ex'] + np.sin(ang) * f['ey']))
        return pose_from_T(make_T(rot=f['Rt'], trans=p))

    def _fr_move(self, tips, on_done, guarded=True):
        _, to_w = self.stroke_wrist_poses(self._fr['approach'], tips,
                                          self.cfg['brush_tip_in_wrist'], self._fr['roll'])
        traj = self.ik_planner.compute_cartesian_path(self.joint_state, to_w,
                                                      slowdown=self.cfg['stroke_slowdown'])
        if traj is None and self.demo and not self._fr.get('giving_up'):
            return self._fr_giveup('could not plan the next move at the blush pan')
        if traj is None:
            return self.fail('FORCE RUB: could not plan the move at the blush pan')
        self.motion.execute(traj.joint_trajectory,
                            lambda ok, info: on_done() if ok else self.fail(info),
                            slowdown=self.cfg['stroke_slowdown'], guarded=guarded)

    def _fr_after_move(self):
        # hold still, then read the force
        t = self.create_timer(float(self._fr['cfg']['settle_s']), lambda: (t.cancel(), self._fr_read()))

    def _fr_log(self, force, step, note):
        f, pi = self._fr, self._fr['pi']
        f['rows'].append((self.now_s() - f['t0'], f['phase'], pi.depth, force, step))
        self.get_logger().info(f'FORCE RUB {note}: F {force:.2f} N (target {f["cfg"]["target_n"]:.1f}), '
                               f'depth {pi.depth * 1000:.1f} mm, step {step * 1000:+.1f} mm')

    def _fr_read(self):
        f, pi = self._fr, self._fr['pi']
        force = self.motion.force_avg(0.2)
        if force is None:
            return self.fail('FORCE RUB: no force readings (force_topic)')
        if f['phase'] == 'search':
            step, status = pi.step(force)
            self._fr_log(force, step, 'search')
            # D10 00:07: F 5.7 N at the START point (1.5 cm above the powder, depth 0) on every
            # reading; the PI wants to back off but depth cannot go above the start, so the arm
            # re-sent the same pose forever. Not the powder: the sensor reading drifted. After 3
            # such readings: lift 2 cm (guarded, 8 N hard stop on), re-zero, restart the rub once;
            # a second time -> skip this loading (demo) / stop, as for no contact.
            cfg = f['cfg']
            if pi.depth <= 1e-6 and force > cfg['target_n'] + cfg.get('tol_n', 0.5):
                f['stuck'] = f.get('stuck', 0) + 1
            else:
                f['stuck'] = 0
            if f['stuck'] >= 3:
                if not f.get('rezeroed'):
                    self.get_logger().warn(f'FORCE RUB: {force:.1f} N at the start point, 1.5 cm above the '
                                           'powder, and backing off cannot go higher -> sensor drift, not '
                                           'the pan; lifting 2 cm, re-zeroing, restarting the rub once')
                    ctx = {k: v for k, v in f.items()
                           if k not in ('pi', 'phase', 'circle', 't0', 'rows', 'stuck', 'z0')}
                    ctx['rezeroed'] = True
                    up = f['c'] + (f['z0'] + 0.02) * f['up']
                    return self._fr_move([pose_from_T(make_T(rot=f['Rt'], trans=up))],
                                         lambda: self._zero_settled(
                                             lambda ok, msg: self.force_rub_start(ctx)))
                why = f'force stayed {force:.1f} N at the start point after re-zeroing'
                if self.demo:
                    return self._fr_giveup(why)
                return self.fail(f'FORCE RUB: {why}')
            if status == 'no_contact' and self.demo:
                return self._fr_giveup(f'no contact within {f["cfg"]["max_depth_m"] * 100:.0f} cm')
            if status == 'no_contact':
                return self.fail(f'FORCE RUB: no contact within {f["cfg"]["max_depth_m"] * 100:.0f} cm '
                                 'below the start (blush_offset too high, or pan missing)')
            if status == 'held':
                self.get_logger().info(f'FORCE RUB: contact held at {force:.1f} N, '
                                       f'depth {pi.depth * 1000:.1f} mm -> rubbing')
                f['phase'] = 'rub'
                return self._fr_circle()
            return self._fr_move([self._fr_tip(pi.depth)], self._fr_after_move)
        # between circles: one PI correction, then the next circle
        step = pi.correct(force)
        self._fr_log(force, step, f'after circle {f["circle"]}')
        if f['circle'] >= f['n_circles']:
            return self._fr_finish()
        if abs(step) > 1e-5:
            return self._fr_move([self._fr_tip(pi.depth)], self._fr_circle)
        self._fr_circle()

    def _fr_giveup(self, why):
        """Demo mode: stop loading, lift straight back up, carry on to the face."""
        f = self._fr
        f['giving_up'] = True
        self.get_logger().warn(f'DEMO: blush loading skipped ({why}); lifting off the pan')
        up = f['c'] + (f['z0'] + f['retreat_h']) * f['up']
        self._fr_move([pose_from_T(make_T(rot=f['Rt'], trans=up))], self.execute_jobs, guarded=False)

    def _fr_circle(self):
        f = self._fr
        ang = np.linspace(0.0, 2 * np.pi, f['pts'] + 1)[1:]
        f['circle'] += 1
        self._fr_move([self._fr_tip(f['pi'].depth, a) for a in ang], self._fr_after_move)

    def _fr_finish(self):
        f = self._fr
        self.get_logger().info(f'FORCE RUB: done, {f["n_circles"]} circles at '
                               f'{f["pi"].depth * 1000:.1f} mm below the start')
        try:
            d = os.path.expanduser('~/.ros/force_rub')
            os.makedirs(d, exist_ok=True)
            path = os.path.join(d, time.strftime('%Y-%m-%d_%H-%M-%S') + '.csv')
            with open(path, 'w', encoding='utf-8') as fh:
                fh.write('t_s,phase,depth_mm,force_n,step_mm\n')
                for t, ph, dep, frc, stp in f['rows']:
                    fh.write(f'{t:.2f},{ph},{dep * 1000:.2f},{frc:.3f},{stp * 1000:.2f}\n')
            self.get_logger().info(f'FORCE RUB: force log saved to {path}')
        except OSError as e:
            self.get_logger().warn(f'FORCE RUB: could not save the force log ({e})')
        up = f['c'] + (f['z0'] + f['retreat_h']) * f['up']
        self._fr_move([pose_from_T(make_T(rot=f['Rt'], trans=up))], self.execute_jobs, guarded=False)

    # ------------------------------------------------------------------
    # Force-controlled strokes (same ForcePI as the blush loading)
    # ------------------------------------------------------------------
    # Depth is measured along each tip's own z axis (into the face). depth 0 = the search
    # start, `start_before_m` in front of the face surface the camera saw; the planned tips
    # already sit press_depth past that surface, so a tip at depth d is shifted by
    # d - start_before - press_depth along its z axis.
    def force_stroke_start(self, ctx):
        c = self.fs_cfg
        press = float(self.face_cfg.get('products', {}).get(ctx['prod'], {}).get('press_depth', 0.0))
        pi_cfg = {key: c[key] for key in ('target_n', 'tol_n', 'contact_n', 'kp', 'ki', 'i_limit',
                                          'search_step_m', 'max_step_m', 'settle_s', 'settle_count')}
        start_off = -float(c['start_before_m'])          # m vs the camera surface (- = in front)
        p0 = T_from_pose(ctx['tips'][0])[:3, 3]
        if c.get('reuse_contact', True) and self.fs_last_contact is not None:
            last_off, last_p = self.fs_last_contact
            if np.linalg.norm(p0 - last_p) < float(c.get('reuse_radius_m', 0.05)):
                start_off = max(start_off, last_off - float(c['reuse_margin_m']))  # same cheek only
        pi_cfg['max_depth_m'] = float(c['max_past_m']) - start_off
        n_seg = max(1, int(c['segments']))
        tips = ctx['tips']
        bounds = sorted({round(i * (len(tips) - 1) / n_seg) for i in range(n_seg + 1)}) or [0]
        if len(bounds) == 1:
            bounds = [0, 0]
        self._fs = dict(ctx, pi=fc.ForcePI(pi_cfg), press=press, phase='search', seg=0,
                        bounds=bounds, t0=self.now_s(), rows=[], start_off=start_off)
        self.get_logger().info(
            f'FORCE STROKE {ctx["k"] + 1}: searching for the cheek (target {c["target_n"]:.1f} N, '
            f'from {start_off * 1000:+.0f} mm vs the camera surface'
            + (' = near the last contact' if start_off > -float(c['start_before_m']) else '')
            + f', up to {c["max_past_m"] * 1000:+.0f} mm), {n_seg} pieces')
        self._fs_move([self._fs_tip(0, 0.0)], self._fs_after_move)

    def _fs_past(self, depth=None):
        """Where the tip is, in m past the surface the camera saw (- = in front of it)."""
        f = self._fs
        return f['start_off'] + (f['pi'].depth if depth is None else depth)

    def _fs_shift(self, depth):
        return self._fs_past(depth) - self._fs['press']

    def _fs_tip(self, i, depth):
        """Tip pose i of the stroke, moved along its own z axis to `depth`."""
        T = T_from_pose(self._fs['tips'][i]) @ make_T(trans=[0.0, 0.0, self._fs_shift(depth)])
        return pose_from_T(T)

    def _fs_move(self, tips, on_done, guarded=True):
        f = self._fs
        _, to_w = self.stroke_wrist_poses(f['approach_tip'], tips, self.cfg['brush_tip_in_wrist'],
                                          f['roll'], f['tx'], f['ty'])
        traj = self.ik_planner.compute_cartesian_path(self.joint_state, to_w,
                                                      slowdown=self.cfg['stroke_slowdown'])
        if traj is None:
            self.get_logger().warn(f'FORCE STROKE {f["k"] + 1}: could not plan the next piece')
            return self._fs_skip('no straight path for the next piece')
        soft = float(self.fs_cfg.get('soft_limit_n') or 0.0)
        use_soft = guarded and f.get('phase') == 'stroke' and soft > 0.0
        self.motion.execute(traj.joint_trajectory,
                            lambda ok, info: on_done() if ok else self.fail(info),
                            slowdown=self.cfg['stroke_slowdown'], guarded=guarded,
                            soft_force=soft if use_soft else None,
                            on_soft=self._fs_soft if use_soft else None)

    def _fs_step_back(self, dist, ctx):
        """Move the brush straight back along its own axis by dist (guarded, 8 N stop on), then
        re-zero and restart the stroke, unless the force there still says it is touching."""
        f = self._fs
        try:
            T = T_from_transform(self.tf_buffer.lookup_transform('base_link', 'wrist_3_link', Time()))
        except TransformException as e:
            return self._fs_skip(f'could not step back to re-zero ({e})')
        T_back = T.copy()
        T_back[:3, 3] -= dist * T[:3, 2]
        traj = self.ik_planner.compute_cartesian_path(self.joint_state, [pose_from_T(T_back)],
                                                      slowdown=self.cfg['stroke_slowdown'])
        if traj is None:
            return self._fs_skip('could not plan the straight step back to re-zero')
        limit = float(self.fs_cfg.get('rezero_max_n', 2.0))

        def _after():
            def _check():
                force = self.motion.force_avg(0.3)
                if force is not None and force > limit:
                    return self._fs_skip(f'still {force:.1f} N after stepping {dist * 1000:.0f} mm straight '
                                         'back: real contact, not drift (no re-zero)')
                self._zero_settled(lambda ok, msg: self.force_stroke_start(ctx))
            self._delay(float(self.cfg.get('ft_zero_settle_s', 1.5)), _check)
        self.motion.execute(traj.joint_trajectory,
                            lambda ok, info: _after() if ok else self.fail(info),
                            slowdown=self.cfg['stroke_slowdown'], guarded=True)

    def _fs_soft(self, force):
        """Soft limit inside a stroke piece: the rest of the stroke further out, redo this piece."""
        f, c = self._fs, self.fs_cfg
        f['soft_trips'] = f.get('soft_trips', 0) + 1
        self.fs_soft_stops += 1
        trips = f.setdefault('soft_forces', [])
        trips.append(force)
        if (len(trips) >= 2 and trips[-1] >= trips[0] - 0.5 and not f.get('rezeroed')
                and c.get('rezero_if_not_contact', True)):
            # D9 21:15: 4.1-5.4 N on every redo although each redo was 4 mm further out: not the
            # cheek (contact would ease off), the sensor reading had drifted. Step 25 mm out into the
            # air, re-zero there and restart this stroke once (the 8 N hard stop still applies).
            self.get_logger().warn(f'FORCE STROKE {f["k"] + 1}: force stayed {trips[0]:.1f} -> {force:.1f} N '
                                   'although the brush moved out -> not the cheek; stepping 25 mm into '
                                   'the air, re-zeroing the sensor and restarting this stroke')
            ctx = {key: f[key] for key in ('k', 'prod', 'roll', 'tx', 'ty', 'approach_tip', 'tips',
                                           'retreat_tip') if key in f}
            ctx['rezeroed'] = True
            f['rezeroed'] = True                  # no second restart from this stroke
            # D9 22:59: the drifted reading (4.2 N, brush 4 cm off the face) tripped the stroke's
            # SOFT 4 N limit again on this step out -> skipped. The soft limit only applies while
            # painting (phase 'stroke'); leaving the face, the move stays guarded by the 8 N hard stop.
            f['phase'] = 'leaving'
            f['start_off'] -= 0.025
            # D10 00:35: the step out went to the END of the piece, 25 mm out. Where the cheek bulges
            # along the stroke that diagonal ran INTO the face (4.3 -> 5.2 -> 8.0 N, force limit), and
            # on D10 00:23 it ended still pressing, so the "re-zero" was taken under load (5.5 N
            # phantom afterwards). Now: straight back along the brush axis from where the brush IS,
            # then zero only if the reading there is low; still high -> real contact, skip the stroke.
            return self._fs_step_back(0.025, ctx)
        back = float(c.get('soft_backoff_m', 0.004))
        f['start_off'] -= back
        f['pi'].integral = 0.0
        self._fs_log(force, -back, f'during piece {f["seg"]} (soft limit '
                     f'{float(c["soft_limit_n"]):.1f} N: stopped, {back * 1000:.0f} mm out, redoing the piece)')
        if f['soft_trips'] > int(c.get('soft_max_per_stroke', 3)):
            return self._fs_skip(f'{f["soft_trips"]} soft force stops in one stroke')
        a, b = f['bounds'][f['seg'] - 1], f['bounds'][f['seg']]
        tips = [self._fs_tip(i, f['pi'].depth) for i in range(a, b + 1)]
        t = self.create_timer(0.2, lambda: (t.cancel(), self._fs_move(tips, self._fs_after_move)))

    def _fs_after_move(self):
        t = self.create_timer(float(self.fs_cfg['settle_s']), lambda: (t.cancel(), self._fs_read()))

    def _fs_log(self, force, step, note):
        f, pi = self._fs, self._fs['pi']
        f['rows'].append((self.now_s() - f['t0'], f['phase'], f['seg'], pi.depth, force, step))
        past = self._fs_past() * 1000
        self.get_logger().info(f'FORCE STROKE {f["k"] + 1} {note}: F {force:.2f} N '
                               f'(target {self.fs_cfg["target_n"]:.1f}), {past:+.1f} mm vs the '
                               f'camera surface, step {step * 1000:+.1f} mm')

    def _fs_read(self):
        f, pi = self._fs, self._fs['pi']
        force = self.motion.force_avg(0.2)
        if force is None:
            return self.fail('FORCE STROKE: no force readings (force_topic)')
        f['reads'] = f.get('reads', 0) + 1
        if f['reads'] > 80:
            return self._fs_skip('no steady contact after 80 force readings')
        c = self.fs_cfg
        if force < float(c['contact_n']):
            f['air'] = True
        if f['phase'] == 'search' and not f.get('air') and force >= float(c['contact_n']):
            # touching on the very first reading: we don't know how deep we are -> start further
            # out and come in from the air (D9 02:12: contact at the search start on every stroke)
            backs = f.setdefault('back_forces', [])
            backs.append(force)
            if (len(backs) >= 3 and backs[-1] >= backs[0] - 0.2 and not f.get('rezeroed')
                    and c.get('rezero_if_not_contact', True)):
                # D9 20:37: backing off 8 mm at a time the force ROSE (2.9 -> 5 N over 6 cm): that is
                # not the cheek (contact would fade), the sensor's zero had drifted. Re-zero once
                # here, in the air, and search again. The 8 N hard stop still applies.
                f['rezeroed'] = True
                f['back_forces'] = []
                self.get_logger().warn(f'FORCE STROKE {f["k"] + 1}: force rose from {backs[0]:.1f} to '
                                       f'{force:.1f} N while backing away -> not the cheek; re-zeroing '
                                       'the force sensor here and searching again')
                pi.depth, pi.in_tol, pi.integral, pi.touched = 0.0, 0, 0.0, False
                return self._zero_settled(lambda ok, msg: self._fs_after_move())
            if f['start_off'] <= -(float(c['start_before_m']) + 0.04):
                return self._fs_skip(f'still touching {force:.1f} N 4 cm in front of the start')
            f['start_off'] -= 0.008
            pi.depth, pi.in_tol, pi.integral, pi.touched = 0.0, 0, 0.0, False
            pi.cfg['max_depth_m'] = float(c['max_past_m']) - f['start_off']
            self._fs_log(force, -0.008, 'search (touching at the start: backing off 8 mm)')
            return self._fs_move([self._fs_tip(0, 0.0)], self._fs_after_move)
        if f['phase'] == 'stroke' and force > float(c.get('backoff_n', 3.0)):
            # pressing hard mid-stroke: move every later piece 4 mm out at once (the PI step is
            # 2 mm max; D9 02:12: 5.2 N after piece 1, 8.1 N in piece 2)
            f['start_off'] -= 0.004
            self._fs_log(force, -0.004, f'after piece {f["seg"]} (pressing: 4 mm out)')
        if (f['phase'] == 'search' and pi.depth <= 1e-6
                and force > float(c['target_n']) + float(c['tol_n'])):
            # already pressing at the start (the controller can't back out past its start):
            # move the start 4 mm further out and try again
            if f['start_off'] <= -(float(c['start_before_m']) + 0.02):
                return self._fs_skip(f'pressing {force:.1f} N even 2.5 cm in front of the camera surface')
            f['start_off'] -= 0.004
            pi.cfg['max_depth_m'] = float(c['max_past_m']) - f['start_off']
            pi.in_tol, pi.integral, pi.touched = 0, 0.0, False
            self._fs_log(force, -0.004, 'search (pressing at the start: backing off)')
            return self._fs_move([self._fs_tip(0, 0.0)], self._fs_after_move)
        if f['phase'] == 'search':
            step, status = pi.step(force)
            self._fs_log(force, step, 'search')
            if status == 'no_contact':
                return self._fs_skip(f'no contact within {self.fs_cfg["max_past_m"] * 1000:.0f} mm '
                                     'past the camera surface')
            if status == 'held':
                past = self._fs_past() * 1000
                f['contact_mm'] = past
                self.fs_last_contact = (past / 1000, T_from_pose(f['tips'][0])[:3, 3].copy())
                self.get_logger().info(f'FORCE STROKE {f["k"] + 1}: cheek found at {past:+.1f} mm vs '
                                       f'the camera surface ({force:.1f} N) -> stroking')
                f['phase'] = 'stroke'
                return self._fs_segment()
            return self._fs_move([self._fs_tip(0, pi.depth)], self._fs_after_move)
        # force that doesn't ease off when the brush backs off is not the cheek
        if force > float(self.fs_cfg.get('self_contact_n', 3.0)):
            f['high'] = f.get('high', 0) + 1
        else:
            f['high'] = 0
        if f.get('high', 0) >= int(self.fs_cfg.get('self_contact_count', 3)):
            self._fs_log(force, 0.0, f'after piece {f["seg"]}')
            return self._fs_skip(f'force stayed above {self.fs_cfg.get("self_contact_n", 3.0):.1f} N for '
                                 f'{f["high"]} readings while backing off: not the cheek (camera or '
                                 'gripper touching the arm or the head?)')
        # after a piece: one PI correction, then the next piece at the corrected depth.
        # Lost contact (cheek curving away / camera surface off): a search-sized step back in.
        if force < float(self.fs_cfg['contact_n']):
            step = min(float(self.fs_cfg['search_step_m']), pi.cfg['max_depth_m'] - pi.depth)
            pi.depth += max(0.0, step)
        else:
            step = pi.correct(force)
        self._fs_log(force, step, f'after piece {f["seg"]}')
        if f['seg'] >= len(f['bounds']) - 1:
            return self._fs_finish()
        self._fs_segment()

    def _fs_segment(self):
        f = self._fs
        a, b = f['bounds'][f['seg']], f['bounds'][f['seg'] + 1]
        f['seg'] += 1
        idx = range(a + 1, b + 1)
        tips = [self._fs_tip(i, f['pi'].depth) for i in idx] or [self._fs_tip(b, f['pi'].depth)]
        self._fs_move(tips, self._fs_after_move)

    def _fs_save(self):
        f = self._fs
        try:
            d = os.path.expanduser('~/.ros/force_strokes')
            os.makedirs(d, exist_ok=True)
            path = os.path.join(d, time.strftime('%Y-%m-%d_%H-%M-%S') + f'_stroke{f["k"] + 1}.csv')
            with open(path, 'w', encoding='utf-8') as fh:
                fh.write('t_s,phase,piece,depth_vs_camera_mm,force_n,step_mm\n')
                for t, ph, seg, dep, frc, stp in f['rows']:
                    past = (f['start_off'] + dep) * 1000
                    fh.write(f'{t:.2f},{ph},{seg},{past:.2f},{frc:.3f},{stp * 1000:.2f}\n')
            self.get_logger().info(f'FORCE STROKE {f["k"] + 1}: force log saved to {path}')
        except OSError as e:
            self.get_logger().warn(f'FORCE STROKE: could not save the force log ({e})')

    def _fs_retreat(self, then):
        """Straight back off the face (unguarded: moving away from the contact)."""
        f = self._fs
        _, to_w = self.stroke_wrist_poses(f['approach_tip'], [f['retreat_tip']],
                                          self.cfg['brush_tip_in_wrist'], f['roll'], f['tx'], f['ty'])
        traj = self.ik_planner.compute_cartesian_path(self.joint_state, to_w,
                                                      slowdown=self.cfg['stroke_slowdown'])
        if traj is None:
            # D10 01:59: the planned retreat touched the 'computer' box in MoveIt's model (camera mount),
            # the brush-axis back-off worked, but the routine then stopped with the brush still in the
            # gripper. Demo: once backed off along the brush, carry on (next stroke / put back; every
            # later move is planned with collision checks). Not backed off -> stop, as before.
            def _backed(ok):
                if ok and self.demo:
                    self.get_logger().warn('FORCE STROKE: no straight retreat; backed off along the brush '
                                           'instead, carrying on')
                    return then()
                self.fail('FORCE STROKE: no straight retreat from the face (backed off along '
                          'the brush instead)' if ok else 'FORCE STROKE: no retreat from the face')
            return self.retreat_from_face(_backed)
        self.motion.execute(traj.joint_trajectory,
                            lambda ok, info: then() if ok else self.fail(info),
                            slowdown=self.cfg['stroke_slowdown'], guarded=False)

    def _fs_finish(self):
        f = self._fs
        self.strokes_done += 1
        if f['k'] < len(self.stroke_sides) and self.stroke_sides[f['k']]:
            self.cov_strokes_since[self.stroke_sides[f['k']]] += 1
        self.fs_contacts.append(f'{f.get("contact_mm", 0.0):+.0f}')
        self.get_logger().info(f'FORCE STROKE {f["k"] + 1}: done, final depth '
                               f'{self._fs_past() * 1000:+.1f} mm vs the camera surface')
        self._fs_save()
        self._fs_retreat(self.execute_jobs)

    def _fs_skip(self, why):
        f = self._fs
        self.strokes_skipped += 1
        self.fs_contacts.append('none')
        self.get_logger().warn(f'FORCE STROKE {f["k"] + 1}: SKIPPED ({why}). Carrying on.')
        self._fs_save()
        self._fs_retreat(self.execute_jobs)

    def _coverage_done(self, what, fut):
        """Closed-loop blush: baseline -> (pass -> measure -> decide) until done."""
        log = self.get_logger()
        res = fut.result()
        try:
            data = json.loads(res.message) if res is not None else {}
        except ValueError:
            data = {}
        if res is None or not res.success:
            why = data.get('error', 'no response')
            if what == 'baseline':
                log.warn(f'COVERAGE: baseline failed ({why}); running the planned strokes '
                         'without the coverage loop')
                self.cov_result = 'baseline_failed'
                # drop the check: there is nothing to compare against
                self.job_queue = [j for j in self.job_queue if j != ('coverage', 'check')]
            else:
                log.warn(f'COVERAGE: measurement failed ({why}); stopping the coverage loop, '
                         'the look carries on')
                self.cov_result = 'measure_failed'
            return self.execute_jobs()

        self.stroke_sides = data.get('stroke_sides') or self.stroke_sides
        if len(self.stroke_sides) != len(self.look_plan):
            log.warn(f'COVERAGE: {len(self.stroke_sides)} stroke sides for {len(self.look_plan)} '
                     'planned strokes (plan changed?); cheek of each stroke may be wrong')
        if what == 'baseline':
            self.cov_result = 'running'
            log.info(f'COVERAGE: baseline taken ({data.get("regions")}); strokes per cheek: '
                     + ', '.join(f'{s}={self.stroke_sides.count(s)}' for s in cov.SIDES))
            return self.execute_jobs()

        cheeks = data.get('cheeks') or {}
        cur = {s: (cheeks[s]['delta'] if cheeks.get(s) and cheeks[s].get('delta') is not None
                   else None) for s in cov.SIDES}
        self.cov_last = {s: cheeks.get(s) for s in cov.SIDES}
        decision = cov.plan_next_pass(cur, self.cov_prev, self.cov_strokes_since,
                                      self.cov_state, self.cov_cfg)
        log.info(f'COVERAGE pass {self.cov_passes}: '
                 + ' | '.join(f'{s}: delta {cur[s]:+.2f}, frac '
                              f'{(cheeks[s] or {}).get("frac") or 0:.2f}, '
                              f'+{self.cov_strokes_since[s]} strokes -> {decision["status"].get(s)}'
                              for s in cov.SIDES if cur[s] is not None)
                 + (f' (goal {decision["goal"]:.1f})' if decision['goal'] is not None else ''))
        self.cov_prev = {s: (cur[s] if cur[s] is not None else self.cov_prev.get(s, 0.0))
                         for s in cov.SIDES}
        self.cov_strokes_since = {s: 0 for s in cov.SIDES}

        if decision['done']:
            stopped = [s for s, t in decision['status'].items() if t.startswith('STOPPED')]
            self.cov_result = 'stopped_no_color' if stopped else 'done'
            log.info('COVERAGE: ' + ('cheeks done: target reached and even'
                                     if not stopped else 'loop stopped for ' + ', '.join(stopped)))
            return self.execute_jobs()
        if self.cov_passes >= int(self.cov_cfg['max_passes']):
            self.cov_result = 'max_passes'
            log.warn(f'COVERAGE: still short after {self.cov_passes} extra passes '
                     '(max_passes); stopping the loop')
            return self.execute_jobs()

        # Next pass: [reload] + n strokes on each cheek that needs it, then measure again.
        self.cov_passes += 1
        jobs = []
        if decision['reload']:
            if self.cfg.get('use_dab', True):
                log.info('COVERAGE: last pass added almost no color -> reloading the brush')
                jobs.append(('dab',))
            else:
                log.warn('COVERAGE: brush seems empty but use_dab is false; not reloading')
        look = ('joints', self.look_joints(), self.cfg['move_slowdown'])
        for side, n in decision['extra'].items():
            ks = [k for k, s in enumerate(self.stroke_sides) if s == side and k < len(self.look_plan)]
            if not ks:
                continue
            # cycle through that cheek's strokes, continuing where the last pass stopped
            start = self.cov_state.setdefault('next_k', {}).get(side, 0)
            for i in range(n):
                jobs.append(('stroke', ks[(start + i) % len(ks)]))
            self.cov_state['next_k'][side] = (start + n) % len(ks)
        jobs += [look, ('wait', SETTLE_SEC), ('coverage', 'check')]
        log.info(f'COVERAGE: extra pass {self.cov_passes}: '
                 + ', '.join(f'{s} +{n}' for s, n in decision['extra'].items()))
        self.job_queue[0:0] = jobs
        self.execute_jobs()

    def expand_stroke(self, k, retry=False):
        """Turn one planned stroke into concrete motion jobs (at the front of the queue).

        Options are checked on paper, in order, and the first that plans is used:
          1. the brush turned about its own axis (free_roll_deg; a round brush doesn't care)
          2. the brush tilted a little off the skin normal (tilt_deg; still touches the cheek)
          3. both of the above, starting from the camera (home) pose instead of from here
          4. otherwise skip this stroke and carry on with the rest of the look
        """
        _, approach_tip, tip_poses, retreat_tip = self.look_plan[k]
        brush = self.cfg['brush_tip_in_wrist']
        rolls = [float(r) for r in self.cfg.get('free_roll_deg', [0, 90, -90, 180])] or [0.0]
        tilts = [float(t) for t in self.cfg.get('tilt_deg', [0, 15, -15])] or [0.0]
        options = [(r, 0.0, 0.0) for r in rolls]                       # roll only
        options += [(r, tx, ty) for r in rolls for tx, ty in
                    [(t, 0.0) for t in tilts if t] + [(0.0, t) for t in tilts if t]]
        options.sort(key=lambda o: abs(o[1]) + abs(o[2]))             # least tilt first

        fast = bool(self.cfg.get('fast_stroke_search', True))
        if fast and self._last_option in options:
            # strokes on the same cheek usually want the same tool roll/tilt: try it first
            options.remove(self._last_option)
            options.insert(0, self._last_option)
        t_start = time.monotonic()
        budget = float(self.cfg.get('stroke_search_time_s', 10.0)) if fast else float('inf')
        self.get_logger().info(f'Stroke {k + 1}: searching for a way to reach it (up to '
                               f'~{budget + 5:.0f} s, the arm holds still meanwhile)')
        self._travel_refused = 0
        self._exit_blocked = 0

        def search(start_js, allow_rrt, opts):
            """Best option from start_js: the one that stays farthest from singular arm
            poses (score = smallest |sin| of wrist 2 / elbow along the way; 1 = far).
            Fast mode: no RRT here (straight and joint-line paths only, milliseconds each),
            and the search stops at the time budget with the best option found so far."""
            best = None
            for roll, tx, ty in opts:
                if time.monotonic() - t_start > budget:
                    self.get_logger().info(f'Stroke {k + 1}: search stopped after {budget:.0f} s'
                                           + (', using the best option so far' if best else ''))
                    break
                approach_wrist, to_wrist = self.stroke_wrist_poses(
                    approach_tip, tip_poses + [retreat_tip], brush, roll, tx, ty)
                score = self.stroke_plans(approach_wrist, to_wrist, start_js, allow_rrt=allow_rrt)
                if score is not None and score < float(self.cfg.get('min_stroke_margin', 0.15)):
                    score = None                   # next to a wrist singularity (D9 02:12: 0.03)
                if score is None:
                    continue
                if ((roll, tx, ty) == self._last_option and self.cfg.get('keep_roll_same_cheek', True)
                        and self.same_cheek(approach_wrist)):
                    # D9 20:37: stroke 4 switched roll 0 -> +90 for a 3 cm hop: the wrist spun 90 deg
                    # just above the cheek (2.96 rad) and the force read 3-5 N with nothing touching
                    # -> stroke skipped. Same cheek: keep the last stroke's roll/tilt if it works.
                    self.get_logger().info(f'Stroke {k + 1}: same cheek, keeping the last stroke\'s '
                                           f'tool roll/tilt (margin {score:.2f})')
                    eff = score - float(self.cfg.get('tilt_penalty', 0.5)) * (abs(tx) + abs(ty)) / 10.0
                    return (score, roll, tx, ty, approach_wrist, to_wrist, eff)
                # prefer the brush upright: a tilt costs tilt_penalty per 10 deg (team D9 02:57: tilted
                # strokes put little pigment on; every stroke had picked 15 deg for a bit more margin)
                eff = score - float(self.cfg.get('tilt_penalty', 0.5)) * (abs(tx) + abs(ty)) / 10.0
                if best is None or eff > best[6]:
                    best = (score, roll, tx, ty, approach_wrist, to_wrist, eff)
                    if score >= GOOD_SINGULARITY_MARGIN and not (tx or ty):
                        break                      # upright and good enough, stop searching
            return best

        home = self.look_joints()
        jobs, found = [], search(self.joint_state, not fast, options)
        if (found is None or found[0] < MIN_SINGULARITY_MARGIN) and not (self.look_once and self.pk_on):
            if not self.already_at(home):
                from_home = search(home, not fast, options)
                if from_home is not None and (found is None or from_home[0] > found[0]):
                    found = from_home
                    jobs.append(('joints', home, self.cfg['move_slowdown']))
                    self.get_logger().info(f'Stroke {k + 1}: planning from the camera pose instead')
        if found is None and fast:
            # nothing reachable with straight / joint-line moves: RRT for the first two
            # options only (a detour around something in the way), before skipping
            self.get_logger().info(f'Stroke {k + 1}: no straight path; trying a free (RRT) '
                                   f'path for the first {int(self.cfg.get("stroke_rrt_options", 6))} options')
            budget = float('inf')
            found = search(self.joint_state, True, options[:int(self.cfg.get('stroke_rrt_options', 6))])
        if self._travel_refused:
            self.get_logger().info(f'Stroke {k + 1}: {self._travel_refused} arm configurations '
                                   f'refused (more than {self.near_face_travel()} rad of joint '
                                   'travel near the face)')
        if self._exit_blocked:
            self.get_logger().info(f'Stroke {k + 1}: {self._exit_blocked} options refused (the brush '
                                   f'could not lift {float(self.cfg.get("exit_check_lift_m", 0.05)) * 100:.0f}'
                                   ' cm off the face from where that stroke would end)')
        self.get_logger().info(f'Stroke {k + 1}: search took {time.monotonic() - t_start:.1f} s')
        if found is None and not retry and self.cfg.get('retry_skipped_strokes', True):
            # Not reachable from HERE (e.g. from the blush pan) can still be reachable from the other
            # cheek (D9 03:33: right cheek unreachable from the pan, left cheek done; cheek -> cheek
            # worked in earlier runs). Try it again after the other strokes, before the put back.
            at = next((i for i, j in enumerate(self.job_queue) if j[0] in ('putback',) or
                       (j[0] == 'joints' and len(j) >= 4 and j[3] == 'optional')), len(self.job_queue))
            self.job_queue.insert(at, ('stroke', k, 'retry'))
            self.get_logger().warn(f'Stroke {k + 1}: not reachable from here; trying it again after the '
                                   'other strokes.' + self.head_hint())
            return
        if (found is None and retry == 'retry' and self.cfg.get('over_face_retry', True)
                and not self._paused):
            # Still not reachable after the other cheek: move the camera straight over THIS cheek
            # (arm unfolded toward it, a new starting configuration), find the face again from there,
            # re-plan the stroke on the fresh face and try once more (team D9 04:05: plan as we go).
            target = self.aim_at_face(only_stroke=k, force=True)
            if target is not None:
                self.get_logger().warn(f'Stroke {k + 1}: not reachable yet; moving the camera over this '
                                       'cheek, looking at the face again and re-planning it from there')
                self.job_queue[0:0] = [('joints', target, self.cfg['move_slowdown'], 'over_face', k),
                                       ('wait', SETTLE_SEC), ('replan', k), ('stroke', k, 'final')]
                return
            self.get_logger().warn(f'Stroke {k + 1}: no arm pose over this cheek with a sensible path')
        if found is None:
            self.strokes_skipped += 1
            self.get_logger().warn(f'Stroke {k + 1}: SKIPPED, no way to reach it found '
                                   '(tool roll, tilt, or from the camera pose). Carrying on.'
                                   + self.head_hint())
            return
        score, *found = found
        roll, tx, ty, approach_wrist, to_wrist = found[:5]   # (+ the tilt-adjusted rank)
        self._last_option = (roll, tx, ty)
        tilt = f', tilt {tx:+.0f}/{ty:+.0f} deg' if (tx or ty) else ''
        self.get_logger().info(f'Stroke {k + 1}: tool roll {roll:+.0f} deg{tilt}, '
                               f'singularity margin {score:.2f}')
        prod = self.look_plan[k][0]
        if self.fs_on and prod in [str(p) for p in self.fs_cfg.get('products', ['blush'])]:
            ctx = dict(k=k, prod=prod, roll=roll, tx=tx, ty=ty, approach_tip=approach_tip,
                       tips=list(tip_poses), retreat_tip=retreat_tip)
            jobs += [
                ('move_pose', approach_wrist),   # free-space move, off the face
                ('zero_ft',),                    # zero sensor before contact
                ('force_stroke', ctx),           # contact search -> stroke with PI on the force
            ]
        else:
            jobs += [
                ('move_pose', approach_wrist),       # free-space move, off the face
                ('zero_ft',),                        # zero sensor before contact
                ('cartesian', to_wrist, True),       # stroke + retreat, force-guarded
            ]
        self.job_queue[0:0] = jobs

    def aim_at_face(self, only_stroke=None, force=False):
        """AUTO AIM: from the face just found, work out a camera pose straight in front of
        it (view_distance, image upright) and the arm configuration for it that stays
        farthest from singular poses. Returns the target joints, or None to stay put."""
        log = self.get_logger()
        tips = [p for _, _, stroke, _ in self.look_plan for p in stroke]
        if only_stroke is not None:
            # look straight at one stroke (its cheek); at view_distance the whole face stays in view
            tips = list(self.look_plan[only_stroke][2]) or tips
        if not tips:
            return None
        Ts = [T_from_pose(p) for p in tips]
        center = np.mean([T[:3, 3] for T in Ts], axis=0)
        into = np.mean([T[:3, 2] for T in Ts], axis=0)        # brush axis: into the face
        if np.linalg.norm(into) < 1e-6:
            return None
        into /= np.linalg.norm(into)
        dist = float(self.cfg.get('view_distance', 0.40))
        cam_pos = center - dist * into                          # in front of the face
        z_c = into                                              # optical axis: at the face
        if abs(into[2]) > 0.7:
            # Face looking up (head lying on the table): 'world down' is along the view,
            # so keep the image turned the way it is now. The face was just found in
            # this image, so it stays the right way round for MediaPipe.
            try:
                T_base_cam = T_from_transform(self.tf_buffer.lookup_transform(
                    'base_link', 'camera_color_optical_frame', Time()))
            except TransformException as e:
                log.warn(f'AUTO AIM skipped: no camera transform ({e})')
                return None
            down = T_base_cam[:3, 1]                            # current image 'down'
            log.info('AUTO AIM: face is looking up (head lying down); camera will look down at it')
        else:
            down = np.array([0.0, 0.0, -1.0])                   # upright head: image 'down' = world down
        y_c = down - np.dot(down, z_c) * z_c
        if np.linalg.norm(y_c) < 1e-6:
            return None
        y_c /= np.linalg.norm(y_c)
        x_c = np.cross(y_c, z_c)
        T_cam = make_T(rot=np.column_stack([x_c, y_c, z_c]), trans=cam_pos)
        try:
            T_wrist_cam = T_from_transform(self.tf_buffer.lookup_transform(
                'wrist_3_link', 'camera_color_optical_frame', Time()))
        except TransformException as e:
            log.warn(f'AUTO AIM skipped: no camera transform ({e})')
            return None
        wrist_pose = pose_from_T(T_cam @ np.linalg.inv(T_wrist_cam))

        here = self.joint_state
        seeds = [here]
        for w2 in (math.pi / 2, -math.pi / 2):
            s2 = copy.deepcopy(here)
            pos = list(s2.position)
            pos[list(s2.name).index('wrist_2_joint')] = w2
            s2.position = pos
            seeds.append(s2)
        seeds += [self.jittered(here) for _ in range(3)]
        best = None
        for seed in seeds:
            target = self.ik_planner.compute_ik_pose(seed, wrist_pose)
            if target is None:
                continue
            target = self.unwrap_to_current(target)
            q = dict(zip(target.name, target.position))
            if any(abs(v) > 2 * math.pi - 0.5 for n, v in q.items() if n != 'elbow_joint'):
                continue                                        # would leave a joint wound up
            margin = singularity_margin(q)
            change = self.biggest_joint_change(target)[1]
            if self.ik_planner.plan_to_joints(target) is None:
                # no sensible path there: e.g. the arm would swing around (sweep check)
                log.info(f'AUTO AIM: skipping an arm pose with no sensible path to it')
                continue
            key = (round(margin, 1), -change)   # better margin first, then the smaller move
            if best is None or key > best[0]:
                best = (key, target, margin, change)
        now_margin = singularity_margin(dict(zip(here.name, here.position)))
        if best is None:
            log.warn('AUTO AIM: no arm pose for the front view with a sensible path; staying here')
            return None
        _, target, margin, change = best
        if force:
            log.info(f'OVER FACE: camera {dist:.2f} m from the cheek (singularity margin '
                     f'{margin:.2f}, biggest joint turn {math.degrees(change):.0f} deg)')
            return target
        if margin < now_margin - 0.02:
            # Never move to a WORSE arm pose (D5-R25: margin 0.43 -> 0.30, then e-stopped).
            log.info(f'AUTO AIM: the front view would be a worse arm pose (margin {now_margin:.2f} -> '
                     f'{margin:.2f}); staying here')
            return None
        if margin < now_margin + 0.1:
            # Only move for a clearly better arm pose. The face was already found from here,
            # and a move gains nothing but risk (D5 21:13: a 13 deg move for margin 0.99 -> 0.98,
            # then the face was not found from the new view, with the brush in the picture).
            log.info(f'AUTO AIM: current pose is already good (margin {now_margin:.2f}, '
                     f'front view {margin:.2f}); staying')
            return None
        log.info(f'AUTO AIM: moving the camera {dist:.2f} m in front of the face '
                 f'(singularity margin {now_margin:.2f} -> {margin:.2f}, biggest joint turn '
                 f'{math.degrees(change):.0f} deg), then looking again')
        return target

    def skip_stroke(self, reason):
        """A move or stroke failed to PLAN (nothing moved): drop the rest of this stroke
        and carry on with the next one, instead of stopping the whole look."""
        self.strokes_skipped += 1
        self.get_logger().warn(f'Stroke SKIPPED: {reason}. Carrying on with the rest.')
        while self.job_queue and self.job_queue[0][0] in ('zero_ft', 'cartesian', 'move_pose',
                                                          'force_stroke', 'seg_straight', 'seg_free'):
            self.job_queue.pop(0)
        self.execute_jobs()

    def stroke_wrist_poses(self, approach_tip, tips, brush, roll_deg, tilt_x=0.0, tilt_y=0.0):
        """Wrist poses for the approach and the stroke, with the tool tilted about the
        tip (tilt_x/tilt_y deg) and turned roll_deg about the brush axis. The brush tip
        itself stays where it is."""
        Rt = make_T(rot=R.from_euler('xyz', [tilt_x, tilt_y, roll_deg], degrees=True).as_matrix())

        def turned(p):
            return pose_from_T(T_from_pose(p) @ Rt)
        return (tip_pose_to_wrist_pose(turned(approach_tip), brush),
                [tip_pose_to_wrist_pose(turned(p), brush) for p in tips])

    def stroke_plans(self, approach_wrist, to_wrist, here=None, allow_rrt=True, near_face=True):
        """On paper: can the arm get from `here` (default: where it is) to the approach
        and then do the stroke? Returns the singularity margin along the way, or None.
        When the straight approach fails, the stroke itself is checked first (fast, and
        fails often), and only then a free path to the approach (no RRT if not allow_rrt;
        no more than near_face_max_travel_rad of joint travel when near_face; the tray
        checks pass near_face=False: unfolding from the tuck to the tray takes ~4-5 rad)."""
        quiet = dict(explain=False)
        here = self.joint_state if here is None else here
        start, paths = None, []
        if self.planner == 'hybrid':
            move = self.ik_planner.compute_cartesian_path(
                here, [approach_wrist], min_fraction=0.99,
                slowdown=self.straight_slowdown(), jump_fallback=False, **quiet)
            cap0 = self.face_travel_cap(here) if near_face else None
            if move is not None and cap0 is not None and traj_travel(move) > cap0:
                self._travel_refused += 1         # a straight line can spin the wrist too (D9 02:12)
                move = None
            if (move is not None and near_face and move.joint_trajectory.points and not self.arm_pose_ok(
                    move.joint_trajectory.joint_names, move.joint_trajectory.points[-1].positions)):
                self._travel_refused += 1
                move = None
            if move is not None and move.joint_trajectory.points:
                paths.append(move)
                start = JointState()
                start.name = list(move.joint_trajectory.joint_names)
                start.position = list(move.joint_trajectory.points[-1].positions)
        stroke = None
        if start is None:
            # Near the face, for each roll/tilt option: one IK answer is enough to judge it.
            # At the tray (near_face=False) there is only one option, and the free path is
            # random (RRT; D8 21:43 one try came back as a 4.5 m loop and the grab was
            # refused), so try like tool_move does: several IK answers / RRT tries.
            cap = self.face_travel_cap(here) if near_face else None
            tries = 1 if near_face else self.attempts()
            for attempt in range(tries):
                seed = here if attempt == 0 else self.jittered(here)
                target = self.ik_target(approach_wrist, seed, here, cap)
                if target is None:
                    continue
                stroke = self.ik_planner.compute_cartesian_path(
                    target, to_wrist, slowdown=self.cfg['stroke_slowdown'], **quiet)
                if stroke is None:
                    continue                    # stroke impossible from this IK answer
                path = self.ik_planner.joint_line(here, target)
                if path is None and allow_rrt:
                    path = self.ik_planner.plan_to_joints(target, start_state=here)
                    if path is not None and cap is not None and traj_travel(path) > cap:
                        path = None
                if path is not None:
                    if attempt:
                        self.get_logger().info(f'Tray move checked OK on try {attempt + 1}/{tries}')
                    start = target
                    break
                stroke = None                   # no sensible free path (sweep/detour checks)
            if start is None:
                return None
        if stroke is None:
            stroke = self.ik_planner.compute_cartesian_path(
                start, to_wrist, slowdown=self.cfg['stroke_slowdown'], **quiet)
        if stroke is None:
            return None
        if near_face and self.planner == 'hybrid' and not self.stroke_exit_ok(stroke, to_wrist[-1]):
            self._exit_blocked += 1
            return None
        paths.append(stroke)
        states = [start] + [pt for p in paths for pt in p.joint_trajectory.points]
        names = list(stroke.joint_trajectory.joint_names)
        return min(singularity_margin(dict(zip(names if hasattr(st, 'positions') else st.name,
                                               st.positions if hasattr(st, 'positions') else st.position)))
                   for st in states)

    def stroke_exit_ok(self, stroke, end_wrist_pose):
        """From where this stroke ends (its retreat pose), can the brush still lift straight off
        the face? D9 19:48: stroke 3 at roll +0 ended with the camera mount against the computer
        box; every later move (up 3 cm, joint lines) was blocked and strokes 4, 1, 2 were skipped.
        Checked on paper for each roll/tilt option, so a roll that traps the arm is not picked."""
        lift = float(self.cfg.get('exit_check_lift_m', 0.05))
        if lift <= 0.0 or not stroke.joint_trajectory.points:
            return True
        end = JointState()
        end.name = list(stroke.joint_trajectory.joint_names)
        end.position = list(stroke.joint_trajectory.points[-1].positions)
        T_end = T_from_pose(end_wrist_pose)
        T_up = T_end.copy()
        T_up[:3, 3] += lift * self.lift_dir(T_end)
        up = self.ik_planner.compute_cartesian_path(end, [pose_from_T(T_up)], min_fraction=0.99,
                                                    slowdown=self.straight_slowdown(),
                                                    jump_fallback=False, explain=False)
        return up is not None

    def back_off(self, tip_pose):
        """Same pose moved `approach_distance` back out of the face (along -z of the tip)."""
        T = T_from_pose(tip_pose)
        T[:3, 3] -= self.face_cfg['stroke']['approach_distance'] * T[:3, 2]
        return pose_from_T(T)

    def fail(self, reason):
        """Stop the routine. If the force limit tripped mid-stroke, first back
        the brush straight out of the face (unguarded), then stop."""
        self.job_queue.clear()
        self.get_logger().error(f'ROUTINE STOPPED: {reason}  [robot safety mode: '
                                f'{self.safety_mode or "unknown"}, program running: '
                                f'{self.program_running}]')
        self.run_summary('force_limit' if self.motion.force_tripped else 'stopped', reason)
        if self.motion.force_tripped:
            self.motion.force_tripped = False
            self.get_logger().error('Force limit tripped: backing the brush off the face. '
                                    'Check press_depth in face_offsets.yaml before rerunning.')
            self.retreat_from_face()

    def run_summary(self, result, reason=''):
        """One machine-readable line per run, for the test tracker (sent once).
        result: done | stopped | force_limit | refused | interrupted (Ctrl+C)."""
        if self._summary_sent:
            return
        self._summary_sent = True
        press = self.face_cfg.get('products', {}).get('blush', {}).get('press_depth', '')
        reason = ' '.join(str(reason).split())[:200]
        line = (f'RUN_SUMMARY result={result} dry_run={str(self.dry_run).lower()} '
                f'strokes_planned={len(self.look_plan)} strokes_done={self.strokes_done} '
                f'strokes_skipped={self.strokes_skipped} '
                f'head_dist={"" if self.head_dist is None else f"{self.head_dist:.2f}"} '
                f'press_depth={press} planner={self.planner} '
                f'moves_straight={self.moves["straight"]} moves_rrt={self.moves["rrt"]} moves_joint={self.moves["joint"]} '
                f'move_travel={self.move_travel:.2f} max_move_travel={self.max_move_travel:.2f} '
                f'big_swings_refused={self.big_swings_refused} dabs={self.dabs} '
                f'test={self.test_mode} pickup={self.pickup_result} '
                f'coverage={self.cov_result} coverage_passes={self.cov_passes} '
                + ' '.join(f'coverage_{s}={(self.cov_last.get(s) or {}).get("delta") or 0:.2f}'
                           for s in cov.SIDES)
                + (f' force_strokes={"/".join(self.fs_contacts) or "none_run"}' if self.fs_on
                   else ' force_strokes=off')
                + (f' soft_stops={self.fs_soft_stops}' if self.fs_on else '')
                + f' demo={"on" if self.demo else "off"}'
                + f' shades={self.shades_summary}'
                + f' reason="{reason}"')
        try:
            self.get_logger().info(line)
        except Exception:  # noqa: BLE001  (logging can fail during shutdown)
            pass
        print(line, flush=True)

    def retreat_from_face(self, on_done=None):
        """Move wrist_3_link straight back along the brush axis (-z). on_done(ok) after the move
        (also called with False if there is no TF or no path)."""
        try:
            T = T_from_transform(
                self.tf_buffer.lookup_transform('base_link', 'wrist_3_link', Time()))
        except TransformException as e:
            self.get_logger().error(f'Cannot retreat automatically ({e}). Free-drive the arm away.')
            return on_done(False) if on_done else None
        T_back = T.copy()
        T_back[:3, 3] -= self.face_cfg['stroke']['approach_distance'] * T[:3, 2]
        traj = self.ik_planner.compute_cartesian_path(self.joint_state, [pose_from_T(T_back)],
                                                      slowdown=self.cfg['stroke_slowdown'])
        if traj is None:
            self.get_logger().error('Retreat path failed. Free-drive the arm away.')
            return on_done(False) if on_done else None
        self.motion.execute(traj.joint_trajectory,
                            lambda ok, info: (self.get_logger().info(f'Retreat: {info}'),
                                              on_done(ok) if on_done else None),
                            slowdown=self.cfg['stroke_slowdown'])


def main(args=None):
    rclpy.init(args=args)
    node = JobQueue()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        # Ctrl+C can interrupt rclpy mid-callback ("Unable to convert call
        # argument"); harmless at shutdown, a real error otherwise.
        if rclpy.ok():
            raise
    finally:
        node.run_summary('interrupted', 'stopped with Ctrl+C before the routine finished')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
