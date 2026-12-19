"""Small helpers shared by the makeup_robot nodes (config loading + pose math)."""
import os

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, TransformStamped
from scipy.spatial.transform import Rotation as R

JOINT_NAMES = [
    'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
    'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint',
]


def config_path(name):
    """Path of a file in this package's installed config/ folder."""
    return os.path.join(get_package_share_directory('makeup_robot'), 'config', name)


def load_config(name):
    with open(config_path(name), encoding='utf-8') as f:
        return yaml.safe_load(f)


# ---------------------------------------------------------------------------
# 4x4 homogeneous transforms  <->  ROS messages
# ---------------------------------------------------------------------------
def make_T(rot=None, trans=(0.0, 0.0, 0.0)):
    T = np.eye(4)
    if rot is not None:
        T[:3, :3] = rot
    T[:3, 3] = trans
    return T


def T_from_transform(tf_msg):
    """geometry_msgs/Transform (or TransformStamped) -> 4x4 matrix."""
    t = tf_msg.transform if isinstance(tf_msg, TransformStamped) else tf_msg
    q = t.rotation
    return make_T(R.from_quat([q.x, q.y, q.z, q.w]).as_matrix(),
                  [t.translation.x, t.translation.y, t.translation.z])


def T_from_pose(pose):
    q = pose.orientation
    return make_T(R.from_quat([q.x, q.y, q.z, q.w]).as_matrix(),
                  [pose.position.x, pose.position.y, pose.position.z])


def pose_from_T(T):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in T[:3, 3])
    q = R.from_matrix(T[:3, :3]).as_quat()
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = (
        float(v) for v in q)
    return pose


def transform_from_T(T, parent, child):
    msg = TransformStamped()
    msg.header.frame_id = parent
    msg.child_frame_id = child
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = (
        float(v) for v in T[:3, 3])
    q = R.from_matrix(T[:3, :3]).as_quat()
    (msg.transform.rotation.x, msg.transform.rotation.y,
     msg.transform.rotation.z, msg.transform.rotation.w) = (float(v) for v in q)
    return msg


def tip_pose_to_wrist_pose(tip_pose, brush_tip_in_wrist):
    """Where wrist_3_link must be so that the brush tip lands on `tip_pose`.

    The brush_tip frame has the same orientation as wrist_3_link, offset by
    `brush_tip_in_wrist`, so T_base_wrist = T_base_tip * inv(T_wrist_tip).
    """
    T_wrist_tip = make_T(trans=brush_tip_in_wrist)
    return pose_from_T(T_from_pose(tip_pose) @ np.linalg.inv(T_wrist_tip))
