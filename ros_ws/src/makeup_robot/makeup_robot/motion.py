"""Motion helpers for the job queue: execute trajectories (with an optional
force guardrail), slow them down, zero the F/T sensor, toggle the gripper.

Not a node by itself -- the JobQueue node creates one Motion and passes itself
in, so all clients/subscriptions live on that node (same pattern as lab 5,
where these were methods of UR7e_CubeGrasp).

Every async operation takes an `on_done(ok: bool, info: str)` callback; the
job queue moves to the next job from there.
"""
import copy

import numpy as np
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import SwitchController
from geometry_msgs.msg import WrenchStamped
from rclpy.action import ActionClient
from rclpy.duration import Duration
from std_srvs.srv import Trigger

from makeup_robot.ik import fit_to_speed


def slow_down(joint_traj, factor):
    """Stretch a trajectory_msgs/JointTrajectory in time by `factor` (>1 = slower,
    <1 = faster; every executed trajectory is capped at the joint speed limit after)."""
    if factor is None or factor == 1.0 or factor <= 0:
        return joint_traj
    traj = copy.deepcopy(joint_traj)
    for pt in traj.points:
        t = Duration.from_msg(pt.time_from_start).nanoseconds * factor
        pt.time_from_start = Duration(nanoseconds=int(t)).to_msg()
        pt.velocities = [v / factor for v in pt.velocities]
        pt.accelerations = [a / factor ** 2 for a in pt.accelerations]
    return traj


class Motion:
    def __init__(self, node, cfg):
        self.node = node
        self.log = node.get_logger()
        self.max_force = float(cfg['max_contact_force'])

        self.exec_ac = ActionClient(
            node, FollowJointTrajectory,
            '/scaled_joint_trajectory_controller/follow_joint_trajectory')
        self.gripper_cli = node.create_client(Trigger, '/toggle_gripper')
        self.zero_ft_cli = node.create_client(Trigger, cfg['zero_ft_service'])
        self.switch_cli = node.create_client(
            SwitchController, '/controller_manager/switch_controller')
        node.create_subscription(WrenchStamped, cfg['force_topic'], self._wrench_cb, 10)

        self.latest_force = None      # |F| in newtons
        self._force_hist = []         # (time s, |F|) for the last second, for averaging
        self._guarded = False         # True while a contact stroke is running
        self._goal_handle = None
        self.force_tripped = False
        self._soft_force = None       # soft limit for this move (N): stop the move, keep going
        self.soft_tripped = None      # |F| that tripped the soft limit, or None
        self._soft_count = 0

    # ------------------------------------------------------------------
    # Force guardrail
    # ------------------------------------------------------------------
    def _wrench_cb(self, msg):
        f = msg.wrench.force
        self.latest_force = float(np.linalg.norm([f.x, f.y, f.z]))
        now = self.node.get_clock().now().nanoseconds * 1e-9
        self._force_hist.append((now, self.latest_force))
        while self._force_hist and now - self._force_hist[0][0] > 1.0:
            self._force_hist.pop(0)
        over = self._soft_force is not None and self.latest_force > self._soft_force
        self._soft_count = self._soft_count + 1 if over else 0
        if (self._guarded and self._goal_handle is not None and self.soft_tripped is None
                and self._soft_count >= 3):      # 3 readings in a row: not a single noisy sample
            # soft limit (face strokes): stop this move only; the caller backs off and carries on.
            # _guarded stays True, so the hard limit below still watches while the arm stops.
            self.soft_tripped = self.latest_force
            self._goal_handle.cancel_goal_async()
        if self._guarded and self._goal_handle is not None and self.latest_force > self.max_force:
            self.log.error(f'FORCE LIMIT: {self.latest_force:.1f} N > {self.max_force:.1f} N, '
                           'cancelling the stroke')
            self.force_tripped = True
            self._guarded = False
            self._goal_handle.cancel_goal_async()

    def force_avg(self, window=0.2):
        """Mean |F| over the last `window` s (None if no recent readings)."""
        if not self._force_hist:
            return None
        t_end = self._force_hist[-1][0]
        vals = [f for t, f in self._force_hist if t_end - t <= window]
        return float(np.mean(vals)) if vals else None

    def zero_ft_sensor(self, on_done):
        """Re-zero the F/T sensor (call while the brush is NOT touching anything)."""
        if not self.zero_ft_cli.service_is_ready():
            self.log.warn('zero_ftsensor service not available, continuing without zeroing')
            on_done(True, 'not zeroed')
            return
        fut = self.zero_ft_cli.call_async(Trigger.Request())

        def _done(f):
            # D10 00:23: report what the driver answered (it was ignored before)
            try:
                r = f.result()
                on_done(bool(r.success), r.message or ('F/T zeroed' if r.success else 'zero refused'))
            except Exception as e:  # noqa: BLE001
                on_done(False, f'zero call failed: {e}')
        fut.add_done_callback(_done)

    # ------------------------------------------------------------------
    # Trajectory execution (from lab 5 _execute_joint_trajectory)
    # ------------------------------------------------------------------
    def execute(self, joint_traj, on_done, slowdown=1.0, guarded=False, soft_force=None,
                on_soft=None):
        """soft_force (N, guarded moves only): above it, cancel this move and call
        on_soft(force) instead of on_done. The hard max_contact_force stop still applies."""
        traj = slow_down(joint_traj, slowdown)
        if traj is joint_traj:
            traj = copy.deepcopy(joint_traj)
        f = fit_to_speed(traj, 1.0)      # never over 0.76 rad/s on any joint, any move
        if f > 1.0:
            self.log.info(f'Move capped at the joint speed limit (slowed {f:.2f}x)')
        if not self.exec_ac.wait_for_server(timeout_sec=5.0):
            on_done(False, 'trajectory controller action server not available')
            return
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        self.force_tripped = False
        self.soft_tripped = None
        self._soft_count = 0
        self._soft_force = float(soft_force) if (guarded and soft_force and on_soft) else None

        def goal_sent(fut):
            handle = fut.result()
            if not handle.accepted:
                on_done(False, 'trajectory goal rejected')
                return
            self._goal_handle = handle
            self._guarded = guarded
            handle.get_result_async().add_done_callback(result_done)

        def result_done(fut):
            self._guarded = False
            self._goal_handle = None
            soft, self._soft_force = self.soft_tripped, None
            if self.force_tripped:
                on_done(False, 'force limit exceeded')
                return
            if soft is not None:
                on_soft(soft)
                return
            try:
                code = fut.result().result.error_code
            except Exception as e:      # noqa: BLE001
                on_done(False, f'execution failed: {e}')
                return
            on_done(code == 0, f'execution finished (error_code={code})')

        self.exec_ac.send_goal_async(goal).add_done_callback(goal_sent)

    # ------------------------------------------------------------------
    # Gripper + controllers (from lab 5)
    # ------------------------------------------------------------------
    def toggle_gripper(self, on_done):
        if not self.gripper_cli.wait_for_service(timeout_sec=5.0):
            on_done(False, 'gripper service not available')
            return
        fut = self.gripper_cli.call_async(Trigger.Request())
        fut.add_done_callback(lambda f: on_done(True, 'gripper toggled'))

    def switch_to_trajectory_controller(self):
        """After free-driving, make sure the trajectory controller is active."""
        if not self.switch_cli.wait_for_service(timeout_sec=5.0):
            self.log.warn('No controller_manager, assuming trajectory controller is active')
            return
        req = SwitchController.Request()
        req.activate_controllers = ['scaled_joint_trajectory_controller']
        req.deactivate_controllers = ['freedrive_mode_controller', 'forward_position_controller',
                                      'forward_velocity_controller']
        req.strictness = SwitchController.Request.BEST_EFFORT
        req.activate_asap = True
        self.switch_cli.call_async(req)
