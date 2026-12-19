#!/usr/bin/env python3
"""Live joint angles while you position the arm (no pendant needed). Arm does not move.

  source scripts/ros_env.sh && python3 scripts/show_joints.py     (Ctrl+C to stop)

Shows every joint in degrees and says whether the pose is OK for the makeup routine:
  wrist 2 and elbow away from 0/180 deg (singular poses), no joint wound up near +-360.
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

ORDER = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
         'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
SHORT = ['base', 'shoulder', 'elbow', 'wrist1', 'wrist2', 'wrist3']


class ShowJoints(Node):
    def __init__(self):
        super().__init__('show_joints')
        self.last = None
        self.create_subscription(JointState, '/joint_states', self.cb, 1)
        self.create_timer(0.5, self.show)

    def cb(self, msg):
        self.last = dict(zip(msg.name, msg.position))

    def show(self):
        if self.last is None:
            print('waiting for /joint_states (is the UR driver running?)', flush=True)
            return
        q = [self.last.get(n, float('nan')) for n in ORDER]
        angles = '  '.join(f'{s} {math.degrees(v):7.1f}' for s, v in zip(SHORT, q))
        notes = []
        w2 = abs(math.sin(q[4]))
        el = abs(math.sin(q[2]))
        if w2 < 0.42:
            notes.append('wrist2 near 0/180: bend the wrist toward +-90')
        if el < 0.42:
            notes.append('elbow nearly straight: bring the arm in')
        wound = [s for s, v in zip(SHORT, q) if s != 'elbow' and abs(v) > 2 * math.pi - 0.5]
        if wound:
            notes.append('wound up near +-360: ' + ', '.join(wound) + ' (tuck first)')
        status = 'OK' if not notes else 'FIX: ' + '; '.join(notes)
        print(f'{angles}   margin {min(w2, el):.2f}   {status}', flush=True)


def main():
    rclpy.init()
    node = ShowJoints()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
