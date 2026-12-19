#!/usr/bin/env python3
"""Turn ONE joint slowly to a new angle (no pendant needed). The other joints stay put.

  source scripts/ros_env.sh
  python3 scripts/move_joint.py wrist2 90        # move wrist 2 TO 90 deg
  python3 scripts/move_joint.py wrist2 -70 --by  # move wrist 2 BY -70 deg

Joints: base shoulder elbow wrist1 wrist2 wrist3. Speed 10 deg/s. It shows the move and
waits for Enter before moving. NOT collision-checked: watch the gripper and camera, keep a
hand on the e-stop. Ctrl+C before Enter cancels. The makeup launch does not need to run.
"""
import argparse
import math
import sys

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import SwitchController
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

ORDER = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
         'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
SHORT = ['base', 'shoulder', 'elbow', 'wrist1', 'wrist2', 'wrist3']
SPEED_DEG_S = 10.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('joint', choices=SHORT)
    ap.add_argument('degrees', type=float)
    ap.add_argument('--by', action='store_true', help='move BY this many degrees instead of TO')
    args = ap.parse_args()

    rclpy.init()
    node = Node('move_joint')
    state = {}
    node.create_subscription(JointState, '/joint_states',
                             lambda m: state.update(zip(m.name, m.position)), 1)
    while rclpy.ok() and not all(n in state for n in ORDER):
        rclpy.spin_once(node, timeout_sec=0.5)
        if not state:
            print('waiting for /joint_states (is the UR driver running?)')

    now = [state[n] for n in ORDER]
    i = SHORT.index(args.joint)
    target_deg = math.degrees(now[i]) + args.degrees if args.by else args.degrees
    limit = 180.0 if args.joint == 'elbow' else 355.0
    if abs(target_deg) > limit:
        sys.exit(f'{args.joint} target {target_deg:.1f} deg is beyond +-{limit:.0f} deg. Not moving.')
    goal_q = list(now)
    goal_q[i] = math.radians(target_deg)
    change = abs(target_deg - math.degrees(now[i]))
    secs = max(2.0, change / SPEED_DEG_S)
    print(f'{args.joint}: {math.degrees(now[i]):.1f} -> {target_deg:.1f} deg '
          f'({change:.0f} deg in {secs:.0f} s). Other joints stay where they are.')
    print('NOT collision-checked: watch the gripper/camera, hand on the e-stop.')
    try:
        input('Press Enter to move (Ctrl+C to cancel)... ')
    except KeyboardInterrupt:
        sys.exit('\nCancelled, nothing moved.')

    sw = node.create_client(SwitchController, '/controller_manager/switch_controller')
    if sw.wait_for_service(timeout_sec=3.0):
        req = SwitchController.Request()
        req.activate_controllers = ['scaled_joint_trajectory_controller']
        req.deactivate_controllers = ['freedrive_mode_controller', 'forward_position_controller',
                                      'forward_velocity_controller']
        req.strictness = SwitchController.Request.BEST_EFFORT
        req.activate_asap = True
        rclpy.spin_until_future_complete(node, sw.call_async(req), timeout_sec=5.0)

    ac = ActionClient(node, FollowJointTrajectory,
                      '/scaled_joint_trajectory_controller/follow_joint_trajectory')
    if not ac.wait_for_server(timeout_sec=5.0):
        sys.exit('Trajectory controller not available. Is the UR driver running (and the '
                 'External Control program playing)?')
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = ORDER
    pt = JointTrajectoryPoint()
    pt.positions = goal_q
    pt.velocities = [0.0] * 6
    pt.time_from_start = Duration(sec=int(secs), nanosec=int((secs % 1) * 1e9))
    goal.trajectory.points = [pt]
    gh_future = ac.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, gh_future)
    gh = gh_future.result()
    if not gh or not gh.accepted:
        sys.exit('Move rejected by the controller.')
    res_future = gh.get_result_async()
    rclpy.spin_until_future_complete(node, res_future)
    code = res_future.result().result.error_code
    print('Done.' if code == 0 else f'Controller reported error code {code}.')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
