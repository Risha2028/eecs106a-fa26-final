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


def slow_down(joint_traj, factor):
    """Stretch a trajectory_msgs/JointTrajectory in time by `factor` (>1 = slower)."""
    if factor is None or factor <= 1.0:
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
        self._guarded = False         # True while a contact stroke is running
        self._goal_handle = None
        self.force_tripped = False

    # ------------------------------------------------------------------
    # Force guardrail
    # ------------------------------------------------------------------
    def _wrench_cb(self, msg):
        f = msg.wrench.force
        self.latest_force = float(np.linalg.norm([f.x, f.y, f.z]))
        if self._guarded and self._goal_handle is not None and self.latest_force > self.max_force:
            self.log.error(f'FORCE LIMIT: {self.latest_force:.1f} N > {self.max_force:.1f} N, '
                           'cancelling the stroke')
            self.force_tripped = True
            self._guarded = False
            self._goal_handle.cancel_goal_async()

    def zero_ft_sensor(self, on_done):
        """Re-zero the F/T sensor (call while the brush is NOT touching anything)."""
        if not self.zero_ft_cli.service_is_ready():
            self.log.warn('zero_ftsensor service not available, continuing without zeroing')
            on_done(True, 'not zeroed')
            return
        fut = self.zero_ft_cli.call_async(Trigger.Request())
        fut.add_done_callback(lambda f: on_done(True, 'F/T zeroed'))

    # ------------------------------------------------------------------
    # Trajectory execution (from lab 5 _execute_joint_trajectory)
    # ------------------------------------------------------------------
    def execute(self, joint_traj, on_done, slowdown=1.0, guarded=False):
        traj = slow_down(joint_traj, slowdown)
        if not self.exec_ac.wait_for_server(timeout_sec=5.0):
            on_done(False, 'trajectory controller action server not available')
            return
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        self.force_tripped = False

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
            if self.force_tripped:
                on_done(False, 'force limit exceeded')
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
