#!/usr/bin/env python3
"""Publishes the fixed frames on the arm (adapted from lab 5 static_tf_transform.py).

  wrist_3_link -> camera_link   (RealSense mounted on the wrist)
  wrist_3_link -> brush_tip     (tip of the makeup brush held by the gripper)

Why camera_link and not camera_depth_optical_frame like lab 5?  The RealSense
driver already publishes camera_link -> camera_depth_optical_frame and
camera_link -> camera_color_optical_frame. Attaching our measured transform to
camera_link (the root of that tree) means BOTH optical frames connect to the
robot, so the ArUco tag (color image) and the point cloud (depth) line up,
and no frame ends up with two parents.

All numbers live in config/robot.yaml.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster

from makeup_robot.common import load_config, make_T, transform_from_T

# Rotation of camera_depth_optical_frame expressed in camera_link (REP 103 /
# RealSense convention: optical z = link x, optical x = -link y, optical y = -link z).
# On D4xx cameras the depth optical frame sits at camera_link's origin.
R_LINK_OPTICAL = np.array([[0.0, 0.0, 1.0],
                           [-1.0, 0.0, 0.0],
                           [0.0, -1.0, 0.0]])


class StaticFrames(Node):
    def __init__(self):
        super().__init__('makeup_static_tf')
        cfg = load_config('robot.yaml')
        self.br = StaticTransformBroadcaster(self)

        T_wrist_optical = np.array(cfg['camera_optical_in_wrist'], dtype=float)
        T_link_optical = make_T(R_LINK_OPTICAL)
        T_wrist_link = T_wrist_optical @ np.linalg.inv(T_link_optical)

        T_wrist_tip = make_T(trans=cfg['brush_tip_in_wrist'])

        stamp = self.get_clock().now().to_msg()
        msgs = [
            transform_from_T(T_wrist_link, 'wrist_3_link', 'camera_link'),
            transform_from_T(T_wrist_tip, 'wrist_3_link', 'brush_tip'),
        ]
        for m in msgs:
            m.header.stamp = stamp
        self.br.sendTransform(msgs)
        self.get_logger().info(
            f'Publishing wrist_3_link -> camera_link:\n{np.round(T_wrist_link, 4)}\n'
            f'and wrist_3_link -> brush_tip at {cfg["brush_tip_in_wrist"]}')


def main():
    rclpy.init()
    node = StaticFrames()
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
