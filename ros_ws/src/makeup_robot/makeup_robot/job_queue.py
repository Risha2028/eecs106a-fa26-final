#!/usr/bin/env python3
"""Job queue ("the brain") for the blush routine.

Built on lab 5's UR7e_CubeGrasp: a list of jobs, run one at a time, where each
job's result callback starts the next (execute_jobs). Jobs are tuples:

  ('joints', positions, slowdown)  move to a joint configuration (MoveIt RRT)
  ('wait', seconds)                pause (e.g. let the camera see the tag)
  ('plan', side)                   ask face_geometry for the stroke, cache it
  ('stroke', side)                 approach -> zero F/T -> guarded stroke -> retreat
  ('move_pose', wrist_pose)        move wrist_3_link to a pose (IK + RRT)
  ('cartesian', wrist_poses, guarded)  straight-line path through poses
  ('zero_ft',)                     re-zero the force/torque sensor
  ('dab',)                         dip the brush in the blush
  ('toggle_grip',)                 open/close the gripper

Routine (stage 1, fixed stroke count -- see config/robot.yaml):
  look -> plan right -> [dab -> 5 right strokes] -> look -> plan left
       -> [dab -> 5 left strokes] -> look

Run:  ros2 launch makeup_robot makeup_bringup.launch.py
Dry run (plan + show strokes in RViz, never touch the face):
      ros2 launch makeup_robot makeup_bringup.launch.py dry_run:=true
"""
import copy

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformException, TransformListener

from makeup_interfaces.srv import ProjectStroke
from makeup_robot.common import (JOINT_NAMES, T_from_pose, T_from_transform, load_config,
                                 pose_from_T, tip_pose_to_wrist_pose)
from makeup_robot.ik import IKPlanner
from makeup_robot.motion import Motion

TAG_SETTLE_SEC = 1.5   # wait at the look pose so the tag + point cloud are fresh


class JobQueue(Node):
    def __init__(self):
        super().__init__('makeup_job_queue')
        self.cfg = load_config('robot.yaml')
        self.face_cfg = load_config('face_offsets.yaml')
        self.dry_run = bool(self.declare_parameter('dry_run', False).value)

        self.joint_state = None
        self.start_joints = None
        self.create_subscription(JointState, '/joint_states', self._joint_state_cb, 1)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.ik_planner = IKPlanner()
        self.motion = Motion(self, self.cfg)
        self.stroke_cli = self.create_client(ProjectStroke, '/project_stroke')

        self.stroke_cache = {}   # side -> (approach_tip_pose, [tip poses])
        self.job_queue = []
        self.motion.switch_to_trajectory_controller()
        self._started = False
        self.create_timer(1.0, self._start_once)

    # ------------------------------------------------------------------
    # Setup
    # ------------------------------------------------------------------
    def _joint_state_cb(self, msg):
        self.joint_state = msg
        if self.start_joints is None:
            self.start_joints = copy.deepcopy(msg)
            self.get_logger().info('Recorded the start pose (used as the look pose by default)')

    def _start_once(self):
        if self._started or self.joint_state is None:
            return
        if not self.stroke_cli.service_is_ready():
            self.get_logger().info('Waiting for /project_stroke (face_geometry)...',
                                   throttle_duration_sec=5.0)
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

    def look_joints(self):
        if self.cfg.get('look_joints'):
            return self.joints_msg(self.cfg['look_joints'])
        return self.start_joints

    def build_routine(self):
        look = ('joints', self.look_joints(), self.cfg['move_slowdown'])
        jobs = []
        n = int(self.cfg['strokes_per_side'])
        dab_every = max(1, int(self.cfg['dab_every_n_strokes']))
        for side in self.cfg['sides']:
            jobs += [look, ('wait', TAG_SETTLE_SEC), ('plan', side)]
            if self.dry_run:
                continue
            for k in range(n):
                if k % dab_every == 0:
                    jobs.append(('dab',))
                jobs.append(('stroke', side))
        jobs.append(look)
        return jobs

    # ------------------------------------------------------------------
    # Job execution (lab 5 pattern: each job's callback calls execute_jobs)
    # ------------------------------------------------------------------
    def execute_jobs(self):
        if not self.job_queue:
            self.get_logger().info('All jobs completed. Blush done!')
            return
        job = self.job_queue.pop(0)
        kind = job[0]
        detail = f' {job[1]}' if kind in ('plan', 'stroke') else ''
        self.get_logger().info(f'[{len(self.job_queue)} left] {kind}{detail}')

        if kind == 'joints':
            traj = self.ik_planner.plan_to_joints(job[1])
            if traj is None:
                return self.fail('could not plan to joint configuration')
            self.motion.execute(traj.joint_trajectory, self._job_done, slowdown=job[2])

        elif kind == 'wait':
            self._wait_timer = self.create_timer(job[1], self._wait_done)

        elif kind == 'plan':
            req = ProjectStroke.Request(side=job[1])
            self.stroke_cli.call_async(req).add_done_callback(
                lambda fut, side=job[1]: self._plan_done(side, fut))

        elif kind == 'stroke':
            self.expand_stroke(job[1])
            self.execute_jobs()

        elif kind == 'move_pose':
            target = self.ik_planner.compute_ik_pose(self.joint_state, job[1])
            if target is None:
                return self.fail('IK failed for pose')
            traj = self.ik_planner.plan_to_joints(target)
            if traj is None:
                return self.fail('could not plan to pose')
            self.motion.execute(traj.joint_trajectory, self._job_done,
                                slowdown=self.cfg['move_slowdown'])

        elif kind == 'cartesian':
            _, poses, guarded = job
            traj = self.ik_planner.compute_cartesian_path(self.joint_state, poses)
            if traj is None:
                return self.fail('could not plan the straight-line stroke')
            self.motion.execute(traj.joint_trajectory, self._job_done,
                                slowdown=self.cfg['stroke_slowdown'], guarded=guarded)

        elif kind == 'zero_ft':
            self.motion.zero_ft_sensor(self._job_done)

        elif kind == 'dab':
            slow = self.cfg['move_slowdown']
            above = ('joints', self.joints_msg(self.cfg['dab_above_joints']), slow)
            down = ('joints', self.joints_msg(self.cfg['dab_down_joints']), slow * 2)
            self.job_queue[0:0] = [above, down, above]
            self.execute_jobs()

        elif kind == 'toggle_grip':
            self.motion.toggle_gripper(self._job_done)

        else:
            self.get_logger().error(f'Unknown job type {kind}, skipping')
            self.execute_jobs()

    def _job_done(self, ok, info):
        if not ok:
            return self.fail(info)
        self.execute_jobs()

    def _wait_done(self):
        self._wait_timer.cancel()
        self.destroy_timer(self._wait_timer)
        self.execute_jobs()

    def _plan_done(self, side, fut):
        res = fut.result()
        if res is None or not res.success:
            return self.fail(f'face_geometry could not plan {side} stroke: '
                             f'{res.message if res else "no response"}')
        self.stroke_cache[side] = (res.approach, list(res.poses.poses))
        self.get_logger().info(f'Planned {side} stroke ({len(res.poses.poses)} poses). '
                               'Check /stroke_markers in RViz.')
        self.execute_jobs()

    def expand_stroke(self, side):
        """Turn one cached stroke into concrete motion jobs (at the front of the queue)."""
        approach_tip, tip_poses = self.stroke_cache[side]
        retreat_tip = self.back_off(tip_poses[-1])
        brush = self.cfg['brush_tip_in_wrist']
        to_wrist = [tip_pose_to_wrist_pose(p, brush) for p in tip_poses + [retreat_tip]]
        approach_wrist = tip_pose_to_wrist_pose(approach_tip, brush)
        self.job_queue[0:0] = [
            ('move_pose', approach_wrist),       # free-space move, off the face
            ('zero_ft',),                        # zero sensor before contact
            ('cartesian', to_wrist, True),       # stroke + retreat, force-guarded
        ]

    def back_off(self, tip_pose):
        """Same pose moved `approach_distance` back out of the face (along -z of the tip)."""
        T = T_from_pose(tip_pose)
        T[:3, 3] -= self.face_cfg['stroke']['approach_distance'] * T[:3, 2]
        return pose_from_T(T)

    def fail(self, reason):
        """Stop the routine. If the force limit tripped mid-stroke, first back
        the brush straight out of the face (unguarded), then stop."""
        self.job_queue.clear()
        self.get_logger().error(f'ROUTINE STOPPED: {reason}')
        if self.motion.force_tripped:
            self.motion.force_tripped = False
            self.get_logger().error('Force limit tripped: backing the brush off the face. '
                                    'Check press_depth in face_offsets.yaml before rerunning.')
            self.retreat_from_face()

    def retreat_from_face(self):
        """Move wrist_3_link straight back along the brush axis (-z)."""
        try:
            T = T_from_transform(
                self.tf_buffer.lookup_transform('base_link', 'wrist_3_link', Time()))
        except TransformException as e:
            self.get_logger().error(f'Cannot retreat automatically ({e}). Free-drive the arm away.')
            return
        T_back = T.copy()
        T_back[:3, 3] -= self.face_cfg['stroke']['approach_distance'] * T[:3, 2]
        traj = self.ik_planner.compute_cartesian_path(self.joint_state, [pose_from_T(T_back)])
        if traj is None:
            self.get_logger().error('Retreat path failed. Free-drive the arm away.')
            return
        self.motion.execute(traj.joint_trajectory,
                            lambda ok, info: self.get_logger().info(f'Retreat: {info}'),
                            slowdown=self.cfg['stroke_slowdown'])


def main(args=None):
    rclpy.init(args=args)
    node = JobQueue()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
