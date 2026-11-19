#!/usr/bin/env python3
"""Face geometry node: turns the forehead tag + RealSense point cloud into
brush-tip poses for one blush stroke.

Service  /project_stroke  (makeup_interfaces/srv/ProjectStroke)
    request.side = "right" | "left"
    -> poses (brush_tip, base_link, start -> end) and an approach pose.

How it works:
  1+2. Stroke start/end in base_link come from one of two sources
     (cheek_source in config/face_offsets.yaml, or the ROS parameter):
       landmarks: MediaPipe face landmarks (face_landmarks node publishes
                  face_<side>_cheek_start/_end TF frames). No hardcoded values.
       tag:       measured offsets from the forehead ArUco tag; left = mirrored right.
       auto:      landmarks if a face was seen in the last 2 s, else tag.
  3. For each point along the stroke, we take the RealSense points within
     `normal_radius` and fit a plane with PCA (SVD). The plane's normal is the
     face's surface normal there -- no CGAL needed.
  4. Each point is snapped onto that plane and pushed `press_depth` into the
     face. The brush tip's z axis points INTO the face (-normal); its x axis
     points along the stroke.

Also publishes /stroke_markers (MarkerArray) so you can check the stroke in
RViz BEFORE the arm moves.

"""
import numpy as np
import rclpy
import sensor_msgs_py.point_cloud2 as pc2
from geometry_msgs.msg import Point, PoseArray
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from makeup_interfaces.srv import ProjectStroke
from makeup_robot.common import T_from_transform, load_config, make_T, pose_from_T

TAG_MAX_AGE_SEC = 2.0   # refuse to plan from a tag/landmark pose older than this


class FaceGeometry(Node):
    def __init__(self):
        super().__init__('face_geometry')
        self.cfg = load_config('face_offsets.yaml')
        self.base_frame = 'base_link'
        self.cloud_topic = self.declare_parameter(
            'cloud_topic', '/camera/camera/depth/color/points').value
        self.cheek_source = self.declare_parameter(
            'cheek_source', self.cfg.get('cheek_source', 'auto')).value
        if self.cheek_source not in ('landmarks', 'tag', 'auto'):
            raise ValueError(
                f'cheek_source must be landmarks, tag or auto, got {self.cheek_source}')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.latest_cloud = None
        self.create_subscription(PointCloud2, self.cloud_topic, self._cloud_cb, 1)
        self.marker_pub = self.create_publisher(MarkerArray, '/stroke_markers', 1)
        self.create_service(ProjectStroke, '/project_stroke', self._handle_project_stroke)
        self.get_logger().info(f'face_geometry ready, cheek_source = {self.cheek_source}')

    def _cloud_cb(self, msg):
        self.latest_cloud = msg

    # ------------------------------------------------------------------
    # Service
    # ------------------------------------------------------------------
    def _handle_project_stroke(self, request, response):
        response.success = False
        side = request.side.strip().lower()
        if side not in ('right', 'left'):
            response.message = f'side must be "right" or "left", got "{request.side}"'
            return response
        try:
            tip_Ts, approach_T, source = self.plan_stroke(side)
        except RuntimeError as e:
            response.message = str(e)
            self.get_logger().error(response.message)
            return response

        response.poses = PoseArray()
        response.poses.header.frame_id = self.base_frame
        response.poses.header.stamp = self.get_clock().now().to_msg()
        response.poses.poses = [pose_from_T(T) for T in tip_Ts]
        response.approach = pose_from_T(approach_T)
        response.success = True
        response.message = f'{side} stroke from {source}: {len(tip_Ts)} poses'
        self.get_logger().info(response.message)
        self.publish_markers(tip_Ts, approach_T)
        return response

    # ------------------------------------------------------------------
    # Geometry
    # ------------------------------------------------------------------
    def stroke_points_in_tag(self, side):
        """Start/end of the stroke in the tag frame, then interpolated."""
        right = self.cfg['right_cheek']
        if side == 'right':
            start, end = np.array(right['start']), np.array(right['end'])
        elif self.cfg.get('mirror_left_from_right', True):
            mirror = np.array([-1.0, 1.0, 1.0])
            start, end = np.array(right['start']) * mirror, np.array(right['end']) * mirror
        else:
            left = self.cfg['left_cheek']
            start, end = np.array(left['start']), np.array(left['end'])
        n = int(self.cfg['stroke']['n_waypoints'])
        return np.linspace(start, end, max(n, 2))

    def stroke_points_from_landmarks(self, side):
        """Start/end from the MediaPipe TF frames, interpolated, in base_link."""
        a = self.lookup(self.base_frame, f'face_{side}_cheek_start', TAG_MAX_AGE_SEC)[:3, 3]
        b = self.lookup(self.base_frame, f'face_{side}_cheek_end', TAG_MAX_AGE_SEC)[:3, 3]
        n = int(self.cfg['stroke']['n_waypoints'])
        return np.linspace(a, b, max(n, 2))

    def stroke_points_from_tag(self, side):
        T_base_tag = self.lookup(self.base_frame, self.cfg['tag_frame'], TAG_MAX_AGE_SEC)
        pts_tag = self.stroke_points_in_tag(side)
        return pts_tag @ T_base_tag[:3, :3].T + T_base_tag[:3, 3]

    def stroke_points_in_base(self, side):
        """Returns (points, source name), following cheek_source."""
        if self.cheek_source in ('landmarks', 'auto'):
            try:
                return self.stroke_points_from_landmarks(side), 'landmarks'
            except RuntimeError as e:
                if self.cheek_source == 'landmarks':
                    raise RuntimeError(f'No usable face landmarks: {e}')
                self.get_logger().warn(f'No usable face landmarks ({e}); using the tag instead')
        return self.stroke_points_from_tag(side), 'tag'

    def lookup(self, target, source, max_age=None):
        try:
            tf = self.tf_buffer.lookup_transform(target, source, Time())
        except TransformException as e:
            raise RuntimeError(f'No transform {target} <- {source}: {e}')
        if max_age is not None:
            age = self.get_clock().now() - Time.from_msg(tf.header.stamp)
            if age > Duration(seconds=max_age):
                raise RuntimeError(
                    f'{source} is {age.nanoseconds / 1e9:.1f}s old -- is the tag visible?')
        return T_from_transform(tf)

    def cloud_in_base(self):
        if self.latest_cloud is None:
            raise RuntimeError(f'No point cloud received on {self.cloud_topic}')
        msg = self.latest_cloud
        T = self.lookup(self.base_frame, msg.header.frame_id)
        pts = pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        xyz = np.column_stack((pts['x'], pts['y'], pts['z'])).astype(np.float64)
        xyz = xyz @ T[:3, :3].T + T[:3, 3]
        camera_origin = T[:3, 3]
        return xyz, camera_origin

    def plan_stroke(self, side):
        sc = self.cfg['stroke']
        pts_base, source = self.stroke_points_in_base(side)

        cloud, camera_origin = self.cloud_in_base()

        surface_pts, normals = [], []
        for i, p in enumerate(pts_base):
            near = cloud[np.linalg.norm(cloud - p, axis=1) < sc['normal_radius']]
            if len(near) < sc['min_points']:
                raise RuntimeError(
                    f'{side} stroke point {i}: only {len(near)} cloud points within '
                    f'{sc["normal_radius"] * 100:.1f} cm. Check face_offsets.yaml and '
                    f'that the cheek is in view of the camera.')
            c = near.mean(axis=0)
            # PCA: the direction of least variance is the surface normal
            _, _, vt = np.linalg.svd(near - c, full_matrices=False)
            n = vt[2]
            if np.dot(n, camera_origin - c) < 0:   # make it point OUT of the face
                n = -n
            surface_pts.append(p - np.dot(p - c, n) * n)   # snap onto the plane
            normals.append(n)

        surface_pts, normals = np.array(surface_pts), np.array(normals)
        tip_Ts = []
        for i, (s, n) in enumerate(zip(surface_pts, normals)):
            j = i + 1 if i + 1 < len(surface_pts) else i - 1
            d = surface_pts[j] - s if j > i else s - surface_pts[j]
            x = d - np.dot(d, n) * n                       # stroke direction, in the surface
            if np.linalg.norm(x) < 1e-6:
                raise RuntimeError('Stroke start and end are the same point')
            x /= np.linalg.norm(x)
            z = -n                                         # brush points into the face
            y = np.cross(z, x)
            rot = np.column_stack((x, y, z))
            tip_Ts.append(make_T(rot, s - sc['press_depth'] * n))

        approach_T = tip_Ts[0].copy()
        approach_T[:3, 3] = surface_pts[0] + sc['approach_distance'] * normals[0]
        return tip_Ts, approach_T, source

    # ------------------------------------------------------------------
    # RViz
    # ------------------------------------------------------------------
    def publish_markers(self, tip_Ts, approach_T):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for i, T in enumerate([approach_T] + tip_Ts):
            m = Marker()
            m.header.frame_id, m.header.stamp = self.base_frame, stamp
            m.ns, m.id, m.type, m.action = 'brush_tip', i, Marker.ARROW, Marker.ADD
            start = T[:3, 3] - 0.03 * T[:3, 2]      # arrow ends at the tip, along z
            m.points = [Point(x=float(a), y=float(b), z=float(c))
                        for a, b, c in (start, T[:3, 3])]
            m.scale.x, m.scale.y, m.scale.z = 0.003, 0.006, 0.006
            m.color.a = 1.0
            m.color.r, m.color.g, m.color.b = (0.2, 0.6, 1.0) if i == 0 else (1.0, 0.3, 0.5)
            arr.markers.append(m)
        self.marker_pub.publish(arr)


def main():
    rclpy.init()
    node = FaceGeometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
