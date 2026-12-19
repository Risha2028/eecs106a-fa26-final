import rclpy
from rclpy.node import Node
from moveit_msgs.srv import (GetCartesianPath, GetMotionPlan, GetPositionFK, GetPositionIK,
                             GetStateValidity)
from moveit_msgs.msg import PositionIKRequest, Constraints, JointConstraint, RobotState
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import types
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from makeup_robot.common import load_config

# Copied from our lab 5 planning/ik.py. Additions for the makeup project:
#   - compute_ik_pose(): IK for a full geometry_msgs/Pose (any orientation)
#   - compute_cartesian_path(): straight-line moves through a list of poses,
#     used for the brush strokes so the tip follows the planned line


# Example usage:
# -------------------------------------------------
# current joint state (replace with your robot's)
# current_state = JointState()
# current_state.name = [
#     'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
#     'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint'
# ]
# current_state.position = [0.0, -1.57, 1.57, 0.0, 0.0, 0.0]

# Compute IK for target point
# ik_solution = node.compute_ik(current_state, 0.4, 0.1, 0.3)

# if ik_solution:
#     # Plan motion to the found joint configuration
#     trajectory = node.plan_to_joints(ik_solution)
#     if trajectory:
#         node.get_logger().info('Trajectory ready to execute.')


class IKPlanner(Node):
    def __init__(self):
        super().__init__('ik_planner')

        # ---- Clients ----
        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        self.plan_client = self.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.cartesian_client = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.validity_client = self.create_client(GetStateValidity, '/check_state_validity')
        self.fk_client = self.create_client(GetPositionFK, '/compute_fk')
        # Points on the tool to track for the sweep check, in wrist_3_link coordinates.
        try:
            cfg = load_config('robot.yaml')
            cam = np.array(cfg['camera_optical_in_wrist'], dtype=float)[:3, 3]
            tip = np.array(cfg['brush_tip_in_wrist'], dtype=float)
        except Exception:  # noqa: BLE001  (fallback: camera ~13 cm to the side, tip 18 cm out)
            cam, tip = np.array([-0.025, 0.13, 0.0]), np.array([0.0, 0.0, 0.18])
        self.tool_points = {'brush tip': tip, 'camera': cam}

        for srv, name in [(self.ik_client, 'compute_ik'),
                          (self.plan_client, 'plan_kinematic_path'),
                          (self.cartesian_client, 'compute_cartesian_path')]:
            while not srv.wait_for_service(timeout_sec=1.0):
                self.get_logger().info(f'Waiting for /{name} service...')

    # -----------------------------------------------------------
    # TODO: Compute IK for a given (x, y, z) + quat and current robot joint state
    # -----------------------------------------------------------
    def compute_ik(self, current_joint_state, x, y, z,
                   qx=0.0, qy=1.0, qz=0.0, qw=0.0): # Think about why the default quaternion is like this. Why is qy=1?
        pose = PoseStamped()
        pose.header.frame_id = 'base_link'
        # TODO: There are multiple parts/lines to fill here!

        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = float(z)

        pose.pose.orientation.x = float(qx)
        pose.pose.orientation.y = float(qy)
        pose.pose.orientation.z = float(qz)
        pose.pose.orientation.w = float(qw)


        ik_req = GetPositionIK.Request()
        # TODO: Lookup the format for ik request and build ik_req by filling in necessary parameters. What is your end-effector link name?
        ik_req.ik_request.avoid_collisions = True
        # 1 s: a solvable pose takes milliseconds; 5 s per failed try made the stroke option
        # search take minutes (D8 05:25: looked frozen near the face)
        # setup_check sets ik_timeout_s low (D10 01:05): its failed checks blocked its own thread 1 s each
        t = float(getattr(self, 'ik_timeout_s', 1.0))
        ik_req.ik_request.timeout = Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))
        ik_req.ik_request.group_name = 'ur_manipulator'
        ik_req.ik_request.robot_state.joint_state = current_joint_state
        # is_diff: keep the attached camera/gripper boxes from the planning scene.
        # Without it MoveIt drops them and IK ignores them (Dec 5, D5-R9).
        ik_req.ik_request.robot_state.is_diff = True
        ik_req.ik_request.ik_link_name = 'wrist_3_link'
        ik_req.ik_request.pose_stamped = pose
        

        future = self.ik_client.call_async(ik_req)
        rclpy.spin_until_future_complete(self, future)

        if future.result() is None:
            self.get_logger().error('IK service failed.')
            return None

        result = future.result()
        if result.error_code.val != result.error_code.SUCCESS:
            self.get_logger().error(f'IK failed, code: {result.error_code.val}')
            return None

        self.get_logger().info('IK solution found.')
        return result.solution.joint_state

    # -----------------------------------------------------------
    # Makeup project: IK for a full Pose of wrist_3_link in base_link
    # -----------------------------------------------------------
    def compute_ik_pose(self, current_joint_state, pose):
        p, q = pose.position, pose.orientation
        return self.compute_ik(current_joint_state, p.x, p.y, p.z, q.x, q.y, q.z, q.w)

    # -----------------------------------------------------------
    # Makeup project: straight-line (Cartesian) path through wrist poses
    # -----------------------------------------------------------
    def compute_cartesian_path(self, current_joint_state, wrist_poses,
                               max_step=0.005, min_fraction=0.95, slowdown=1.0, explain=True,
                               jump_fallback=True):
        """Plan wrist_3_link through `wrist_poses` (base_link) in straight lines.

        Returns a moveit_msgs/RobotTrajectory, or None if MoveIt could only
        plan less than `min_fraction` of the path (e.g. IK fails partway).
        """
        req = GetCartesianPath.Request()
        req.header.frame_id = 'base_link'
        req.header.stamp = self.get_clock().now().to_msg()
        req.group_name = 'ur_manipulator'
        req.link_name = 'wrist_3_link'
        req.start_state.joint_state = current_joint_state
        req.start_state.is_diff = True       # keep attached camera/gripper boxes in the check
        req.waypoints = list(wrist_poses)
        req.max_step = float(max_step)       # meters between interpolated points
        req.jump_threshold = 5.0             # MoveIt's own joint-jump check (relative); 0 disables it
        req.avoid_collisions = True

        future = self.cartesian_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        result = future.result()
        if result is None:
            self.get_logger().error('Cartesian path service failed.')
            return None
        if result.fraction < min_fraction and not jump_fallback:
            # one log call per severity: rclpy raises "Logger severity cannot be changed between
            # calls" if the same line logs at two levels (D9 21:58: crashed job_queue at put back)
            msg = (f'Cartesian path only {result.fraction * 100:.0f}% planned (error code '
                   f'{result.error_code.val}); no jump-check fallback for this move.')
            if explain:
                self.get_logger().error(msg)
            else:
                self.get_logger().info(msg)
            if explain:
                self.explain_cartesian_failure(req, result.fraction)
            return None
        if result.fraction < min_fraction:
            # MoveIt's jump check is RELATIVE (a step 5x the average step), so it
            # can cut a smooth path short near a wrist singularity (D5-R10). Try
            # again without it; our own ABSOLUTE checks in path_is_smooth (0.4 rad
            # per 5 mm, 0.8 rad/s) still reject a real wrist/elbow flip.
            req.jump_threshold = 0.0
            retry = self._call(self.cartesian_client, req)
            req.jump_threshold = 5.0
            if retry is not None and retry.fraction >= min_fraction:
                self.get_logger().warn(
                    f'Cartesian path: MoveIt\'s relative jump check stopped at '
                    f'{result.fraction * 100:.0f}%; without it {retry.fraction * 100:.0f}%. '
                    'Checking the joints with path_is_smooth instead.')
                result = retry
            else:
                msg = (f'Cartesian path only {result.fraction * 100:.0f}% planned '
                       f'(error code {result.error_code.val}).')
                if explain:                       # one call per severity (see above)
                    self.get_logger().error(msg)
                else:
                    self.get_logger().info(msg)
                if explain:
                    self.explain_cartesian_failure(req, result.fraction)
                return None
        # Flip check (joint jumps) rejects; the speed limit no longer rejects: the path is
        # slowed down just enough where it would go over it (Dec 8, faster runs).
        if not path_is_smooth(result.solution.joint_trajectory, self.get_logger(),
                              slowdown=slowdown, max_speed=float('inf')):
            return None
        f = fit_to_speed(result.solution.joint_trajectory, slowdown)
        if f > 1.0:
            self.get_logger().info(f'Cartesian path: slowed {f:.2f}x more to keep joints under '
                                   f'{MAX_JOINT_SPEED} rad/s')
        # A straight TOOL line can still make the arm swing or wind around (near a wrist
        # singularity, D5-R20). Judge the path by how far the arm physically moves.
        if not self.sweep_ok(result.solution.joint_trajectory, current_joint_state):
            return None
        self.get_logger().info(f'Cartesian path planned ({result.fraction * 100:.0f}%).')
        return result.solution

    def sweep_ok(self, joint_traj, start_state=None, allowance=None, detour_check=False):
        """Physical check for a planned path: no part of the arm (elbow, wrists, camera)
        may travel much farther than the brush tip does. A swing-around, an arm flip or
        joints winding around move the arm far while the tool barely moves; spinning the
        tool about its own axis or a normal reach does not. Replaces per-joint caps."""
        allowance = SWEEP_ALLOWANCE if allowance is None else allowance
        pts = joint_traj.points
        if len(pts) < 2:
            return True
        idx = sorted(set(np.linspace(0, len(pts) - 1, min(len(pts), SWEEP_SAMPLES)).astype(int)))
        tracks = {}
        for i in idx:
            where = self.arm_points(joint_traj.joint_names, pts[i].positions, start_state)
            if where is None:
                self.get_logger().warn('Sweep check unavailable (/compute_fk); accepting the path')
                return True
            for name, p in where.items():
                tracks.setdefault(name, []).append(p)
        length = {n: float(sum(np.linalg.norm(b - a) for a, b in zip(ps, ps[1:])))
                  for n, ps in tracks.items()}
        tool = length.get('brush tip', 0.0)
        if detour_check and 'brush tip' in tracks:
            # Free (RRT) paths only: the brush tip itself must go roughly where it is going.
            # The arm-vs-tip check above can't see a path where the WHOLE tool flies up and
            # around, because then the tip travels far too (D7 17:23: 11.5 rad RRT move,
            # arm went up in the air, e-stopped; D5 21:36 the same after an RRT move).
            direct = float(np.linalg.norm(tracks['brush tip'][-1] - tracks['brush tip'][0]))
            limit = DETOUR_FACTOR * direct + DETOUR_ALLOWANCE
            if tool > limit:
                self.get_logger().error(
                    f'Rejected path: the brush tip would travel {tool:.2f} m to get {direct:.2f} m '
                    f'away (allowed {limit:.2f} m): a roundabout free path. Not moving.')
                return False
        for name, d in length.items():
            if name != 'brush tip' and d > tool + allowance:
                self.get_logger().error(
                    f'Rejected path: the {name} would sweep {d:.2f} m while the brush tip moves '
                    f'{tool:.2f} m (allowed {allowance:.2f} m more): the arm swings around. Not moving.')
                return False
        return True

    def arm_points(self, names, positions, start_state=None):
        """Positions (base_link) of the elbow, wrists, camera and brush tip for a joint state."""
        req = GetPositionFK.Request()
        req.header.frame_id = 'base_link'
        req.fk_link_names = list(ARM_LINKS)
        req.robot_state.is_diff = True
        req.robot_state.joint_state.name = list(names)
        req.robot_state.joint_state.position = list(positions)
        res = self._call(self.fk_client, req)
        if res is None or res.error_code.val != 1 or len(res.pose_stamped) != len(ARM_LINKS):
            return None
        out = {}
        for link, ps in zip(ARM_LINKS, res.pose_stamped):
            p = ps.pose.position
            out[ARM_LINKS[link]] = np.array([p.x, p.y, p.z])
        w = res.pose_stamped[list(ARM_LINKS).index('wrist_3_link')].pose
        R = Rotation.from_quat([w.orientation.x, w.orientation.y, w.orientation.z,
                                w.orientation.w]).as_matrix()
        origin = np.array([w.position.x, w.position.y, w.position.z])
        for name, offset in self.tool_points.items():
            out[name] = origin + R @ offset
        return out

    def _call(self, client, req):
        future = client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        return future.result()

    def collisions(self, joint_state):
        """Names of colliding pairs for this joint state ([] = collision-free,
        None = could not check)."""
        state = RobotState()
        state.is_diff = True   # keep attached boxes
        state.joint_state.name = list(joint_state.name)
        state.joint_state.position = list(joint_state.position)
        vreq = GetStateValidity.Request()
        vreq.robot_state = state
        vreq.group_name = 'ur_manipulator'
        v = self._call(self.validity_client, vreq)
        if v is None:
            return None
        if v.valid:
            return []
        return sorted({f'{c.contact_body_1} <-> {c.contact_body_2}' for c in v.contacts}) \
            or ['(collision, no names returned)']

    def explain_goal_failure(self, target_joint_state):
        """Log WHY a joint goal could not be planned: the goal itself in collision
        (and with what) or out of joint limits, or the way there is blocked."""
        log = self.get_logger()
        try:
            state = RobotState()
            state.is_diff = True
            state.joint_state.name = list(target_joint_state.name)
            state.joint_state.position = list(target_joint_state.position)
            vreq = GetStateValidity.Request()
            vreq.robot_state = state
            vreq.group_name = 'ur_manipulator'
            v = self._call(self.validity_client, vreq)
            if v is None:
                log.error('WHY: could not ask /check_state_validity')
            elif not v.valid:
                pairs = sorted({f'{c.contact_body_1} <-> {c.contact_body_2}' for c in v.contacts})
                log.error('WHY: GOAL INVALID: '
                          + (', '.join(pairs) if pairs else 'no contacts (joint limits?)'))
            else:
                log.error('WHY: the goal itself is fine; no collision-free way to get there '
                          'was found in 5 s (something blocks the path).')
            log.error('WHY: goal joints = ' + ', '.join(f'{p:.2f}' for p in target_joint_state.position))
        except Exception as e:  # noqa: BLE001
            log.error(f'WHY: diagnosis failed ({e})')

    def explain_cartesian_failure(self, req, fraction):
        """Log WHY a straight-line path stopped short. Called after the retry with
        MoveIt's jump check off also failed, so the cause is a collision (named) or
        reach. Re-plans on paper only; nothing is executed."""
        log = self.get_logger()
        try:
            req.jump_threshold = 0.0
            req.avoid_collisions = False
            free = self._call(self.cartesian_client, req)
            if free is None:
                return
            if free.fraction <= fraction + 0.02:
                log.error('WHY: REACH. No IK solution partway even with collisions and the jump '
                          'check off: the pose is outside the reach or at a joint limit.')
                return
            # Collisions cut it short: find the first colliding point and what it hits.
            traj = free.solution.joint_trajectory
            for i, pt in enumerate(traj.points):
                state = RobotState()
                state.is_diff = True
                state.joint_state.name = list(traj.joint_names)
                state.joint_state.position = list(pt.positions)
                vreq = GetStateValidity.Request()
                vreq.robot_state = state
                vreq.group_name = 'ur_manipulator'
                v = self._call(self.validity_client, vreq)
                if v is None:
                    log.error('WHY: COLLISION (could not ask /check_state_validity which one)')
                    return
                if not v.valid:
                    pairs = sorted({f'{c.contact_body_1} <-> {c.contact_body_2}'
                                    for c in v.contacts})
                    log.error(f'WHY: COLLISION at point {i}/{len(traj.points)} of the path: '
                              + (', '.join(pairs) or 'no contact names returned'))
                    return
            log.error('WHY: COLLISION (not found when re-checking point by point)')
        except Exception as e:  # noqa: BLE001  (diagnosis must never break the run)
            log.error(f'WHY: diagnosis failed ({e})')
        finally:
            req.avoid_collisions = True
            req.jump_threshold = 5.0

    # -----------------------------------------------------------
    # Plan motion given a desired joint configuration
    # -----------------------------------------------------------
    def joint_line(self, start_state, goal_state, max_speed=0.6, samples=30):
        """Deterministic joint-space move (like the UR's MoveJ): every joint goes straight
        from start to goal, all arriving together, with a smooth start and stop. No random
        planner, so the same start and goal always give the same path. Refused (None) if
        any sampled pose along it collides, or if the arm would sweep far (sweep check)."""
        names = list(goal_state.name)
        start = dict(zip(start_state.name, start_state.position))
        if any(n not in start for n in names):
            return None
        q0 = np.array([start[n] for n in names])
        q1 = np.array(list(goal_state.position), dtype=float)
        dq = q1 - q0
        span = float(np.max(np.abs(dq)))
        if span < 1e-4:
            return None
        for s in np.linspace(0.0, 1.0, samples):
            js = JointState()
            js.name, js.position = names, [float(v) for v in q0 + s * dq]
            hits = self.collisions(js)
            if hits:                     # None (could not check) also refuses
                self.get_logger().info(f'Joint-line move blocked at {s * 100:.0f}%: '
                                       + ', '.join(hits[:3]))
                return None
            if hits is None:
                return None
        T = max(1.0, np.pi / 2 * span / max_speed)   # peak joint speed = max_speed
        jt = JointTrajectory()
        jt.joint_names = names
        for t in np.linspace(0.0, T, 60):
            s = 0.5 * (1 - np.cos(np.pi * t / T))
            ds = 0.5 * np.pi / T * np.sin(np.pi * t / T)
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q0 + s * dq]
            pt.velocities = [float(v) for v in ds * dq]
            t = float(t)
            pt.time_from_start = Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))
            jt.points.append(pt)
        if not self.sweep_ok(jt, start_state):
            return None
        return types.SimpleNamespace(joint_trajectory=jt)

    def plan_to_joints(self, target_joint_state, start_state=None):
        req = GetMotionPlan.Request()
        req.motion_plan_request.group_name = 'ur_manipulator'
        req.motion_plan_request.allowed_planning_time = 5.0
        req.motion_plan_request.planner_id = "RRTConnectkConfigDefault"
        # Several attempts: MoveIt keeps the shortest, so RRT is less likely to
        # return a roundabout path. Speed/acceleration capped at 10 percent.
        req.motion_plan_request.start_state.is_diff = True   # start from the current state
        if start_state is not None:                          # or from a given one (on paper)
            req.motion_plan_request.start_state.joint_state = start_state
        req.motion_plan_request.num_planning_attempts = 10
        req.motion_plan_request.max_velocity_scaling_factor = 0.1
        req.motion_plan_request.max_acceleration_scaling_factor = 0.1

        goal_constraints = Constraints()
        for name, pos in zip(target_joint_state.name, target_joint_state.position):
            goal_constraints.joint_constraints.append(
                JointConstraint(
                    joint_name=name,
                    position=pos,
                    tolerance_above=0.01,
                    tolerance_below=0.01,
                    weight=1.0
                )
            )

        req.motion_plan_request.goal_constraints.append(goal_constraints)
        future = self.plan_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)

        if future.result() is None:
            self.get_logger().error('Planning service failed.')
            return None

        result = future.result()
        if result.motion_plan_response.error_code.val != 1:
            self.get_logger().error(
                f'Planning failed (error code {result.motion_plan_response.error_code.val}).')
            self.explain_goal_failure(target_joint_state)
            return None

        traj = result.motion_plan_response.trajectory
        if not self.sweep_ok(traj.joint_trajectory, start_state, detour_check=True):
            return None
        self.get_logger().info('Motion plan computed successfully.')
        return traj


MAX_STEP_RAD = 0.4      # largest joint change between 5 mm path points (a real flip is ~1-3 rad)
MAX_JOINT_SPEED = 0.8   # rad/s, as actually executed (after the stroke slowdown)


def fit_to_speed(joint_traj, slowdown, max_speed=MAX_JOINT_SPEED, margin=0.95):
    """Stretch the trajectory's timing (in place) so no joint goes over max_speed once
    `slowdown` is applied. Returns the extra factor used (1.0 = unchanged)."""
    pts = joint_traj.points
    peak = 0.0
    for a, b in zip(pts, pts[1:]):
        dt = (b.time_from_start.sec - a.time_from_start.sec) + \
             (b.time_from_start.nanosec - a.time_from_start.nanosec) * 1e-9
        if dt <= 0:
            continue
        for j in range(len(joint_traj.joint_names)):
            peak = max(peak, abs(b.positions[j] - a.positions[j]) / (dt * max(slowdown, 1e-6)))
    f = peak / (margin * max_speed)
    if f <= 1.0:
        return 1.0
    for p in pts:
        t = (p.time_from_start.sec + p.time_from_start.nanosec * 1e-9) * f
        p.time_from_start.sec = int(t)
        p.time_from_start.nanosec = int(round((t - int(t)) * 1e9))
        if p.velocities:
            p.velocities = [v / f for v in p.velocities]
        if p.accelerations:
            p.accelerations = [a / (f * f) for a in p.accelerations]
    return f


def path_is_smooth(joint_traj, logger, max_step=MAX_STEP_RAD, max_speed=MAX_JOINT_SPEED,
                   slowdown=1.0):
    """Reject a straight-line path with a joint jump (a wrist or elbow flip) or a
    joint moving too fast: either one trips the UR's joint velocity limits."""
    pts = joint_traj.points
    for a, b in zip(pts, pts[1:]):
        dt = (b.time_from_start.sec - a.time_from_start.sec) + \
             (b.time_from_start.nanosec - a.time_from_start.nanosec) * 1e-9
        for j, name in enumerate(joint_traj.joint_names):
            dq = abs(b.positions[j] - a.positions[j])
            if dq > max_step:
                logger.error(f'Rejected stroke path: {name} jumps {dq:.2f} rad between two '
                             f'points 5 mm apart (wrist/elbow flip). Not moving.')
                return False
            speed = dq / (dt * max(slowdown, 1e-6)) if dt > 0 else 0.0   # as executed
            if speed > max_speed:
                logger.error(f'Rejected stroke path: {name} would move {speed:.2f} rad/s '
                             f'(limit {max_speed}). Not moving.')
                return False
    return True


SWEEP_ALLOWANCE = 0.40   # m: how much farther than the brush tip any arm part may travel
SWEEP_SAMPLES = 15       # points of each path checked with forward kinematics
DETOUR_FACTOR = 1.5      # free paths: brush tip may travel at most 1.5x the direct distance
DETOUR_ALLOWANCE = 0.15  # ... plus 15 cm (room to go around the head box)
ARM_LINKS = {'forearm_link': 'elbow', 'wrist_1_link': 'wrist 1',
             'wrist_2_link': 'wrist 2', 'wrist_3_link': 'wrist 3'}


def main(args=None):
    rclpy.init(args=args)
    node = IKPlanner()

    # ---------- Test setup ----------
    current_state = JointState()
    current_state.name = [
        'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
        'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint'
    ]

    current_state.position = [4.722, -1.850, -1.425, -1.405, 1.593, -3.141]

    # ---------- Run IK ----------
    node.get_logger().info("Testing IK computation...")
    ik_result = node.compute_ik(current_state, 0.125, 0.611, 0.423)

    # ---------- Check correctness ----------
    if ik_result is None:
        node.get_logger().error("IK computation returned None.")
        sys.exit(1)

    if not hasattr(ik_result, "name") or not hasattr(ik_result, "position"):
        node.get_logger().error("IK result missing required fields (name, position).")
        sys.exit(1)

    if len(ik_result.name) != len(ik_result.position):
        node.get_logger().error("IK joint names and positions length mismatch.")
        sys.exit(1)

    if len(ik_result.name) < 6:
        node.get_logger().error("IK returned fewer than 6 joints — likely incorrect.")
        sys.exit(1)

    node.get_logger().info("IK check passed.")
    
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()