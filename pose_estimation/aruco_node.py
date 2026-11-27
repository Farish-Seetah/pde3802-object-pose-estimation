"""ArUco marker detection and 6-DoF pose publishing.

Works with both ArUco APIs:
    OpenCV 4.7+ (pixi env on every OS): ArucoDetector class.
    OpenCV 4.6 (Ubuntu 24.04 apt): Dictionary_get / DetectorParameters_create / detectMarkers

Pipeline: image -> detectMarkers -> solvePnP(IPPE_SQUARE) per marker ->
TF broadcast from <target_frame> (camera_optical_frame) to aruco_<id>,
plus a debug image with axes drawn.
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformBroadcaster

from cv_bridge import CvBridge
import cv2
import numpy as np


def rvec_tvec_to_quaternion(rvec):
    """Rotation vector (cv2) -> ROS geometry quaternion (x, y, z, w)."""
    rot, _ = cv2.Rodrigues(rvec)
    m = rot
    t = np.trace(m)
    if t > 0.0:
        s = np.sqrt(t + 1.0) * 2.0
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
    return x, y, z, w


class ArucoNode(Node):

    def __init__(self):
        super().__init__('aruco_node')

        # ---- parameters -------------------------------------------------
        self.declare_parameter('marker_size', 0.05)          # metres, side length
        self.declare_parameter('dictionary', 'DICT_4X4_50')
        self.declare_parameter('marker_ids', [3, 7])         # 0 = accept all
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('target_frame', 'camera_optical_frame')

        self.marker_size = float(self.get_parameter('marker_size').value)
        dict_name = str(self.get_parameter('dictionary').value)
        self.marker_ids = list(self.get_parameter('marker_ids').value)
        image_topic = str(self.get_parameter('image_topic').value)
        camera_info_topic = str(self.get_parameter('camera_info_topic').value)
        self.target_frame = str(self.get_parameter('target_frame').value)

        dict_id = getattr(cv2.aruco, dict_name, cv2.aruco.DICT_4X4_50)
        # OpenCV 4.7 replaced the ArUco functions with the ArucoDetector class (OpenCV docs, objdetect aruco).
        if hasattr(cv2.aruco, 'ArucoDetector'):
            self.aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)
            self.aruco_params = cv2.aruco.DetectorParameters()
            self.aruco_detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
        else:
            self.aruco_dict = cv2.aruco.Dictionary_get(dict_id)
            self.aruco_params = cv2.aruco.DetectorParameters_create()
            self.aruco_detector = None

        half = self.marker_size / 2.0
        # corners order from detectMarkers: top-left, top-right, bottom-right, bottom-left
        self.obj_points = np.array(
            [[-half,  half, 0.0],
             [ half,  half, 0.0],
             [ half, -half, 0.0],
             [-half, -half, 0.0]], dtype=np.float32)

        self.bridge = CvBridge()
        self.camera_matrix = None
        self.dist_coeffs = None

        self.tf_broadcaster = TransformBroadcaster(self)
        self.debug_pub = self.create_publisher(Image, '~/debug_image', 10)

        self.create_subscription(
            CameraInfo, camera_info_topic, self.camera_info_cb, qos_profile_sensor_data)
        self.create_subscription(
            Image, image_topic, self.image_cb, qos_profile_sensor_data)

        self.get_logger().info(
            'aruco_node ready (dictionary=%s, marker_size=%.3f m, ids=%s)' %
            (dict_name, self.marker_size, self.marker_ids))

    # ------------------------------------------------------------------
    def camera_info_cb(self, msg):
        if self.camera_matrix is not None:
            return
        k = msg.k
        # fx or fy of 0 means the placeholder calibration, which would divide by zero.
        if len(k) != 9 or k[0] == 0.0 or k[4] == 0.0:
            self.get_logger().warn('camera_info has empty K; is the calibration loaded?', once=True)
            return
        self.camera_matrix = np.array(k, dtype=np.float64).reshape(3, 3)
        self.dist_coeffs = np.array(msg.d, dtype=np.float64)
        self.get_logger().info('camera intrinsics received (fx=%.1f)' % k[0])

    # ------------------------------------------------------------------
    def image_cb(self, msg):
        if self.camera_matrix is None:
            return  # wait for intrinsics

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error('cv_bridge conversion failed: %s' % exc)
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if self.aruco_detector is not None:
            corners, ids, _rejected = self.aruco_detector.detectMarkers(gray)
        else:
            corners, ids, _rejected = cv2.aruco.detectMarkers(
                gray, self.aruco_dict, parameters=self.aruco_params)

        if ids is not None:
            for i, marker_id in enumerate(ids.flatten()):
                if self.marker_ids and int(marker_id) not in self.marker_ids:
                    continue
                ok, rvec, tvec = cv2.solvePnP(
                    self.obj_points, corners[i][0], self.camera_matrix,
                    self.dist_coeffs, flags=cv2.SOLVEPNP_IPPE_SQUARE)
                if not ok:
                    continue
                self.publish_tf(int(marker_id), rvec, tvec, msg.header.stamp)
                # drawFrameAxes exists in both 4.6 and 4.7+; aruco.drawAxis was removed in 4.7.
                cv2.drawFrameAxes(
                    frame, self.camera_matrix, self.dist_coeffs,
                    rvec, tvec, self.marker_size * 0.5)

        cv2.aruco.drawDetectedMarkers(frame, corners, ids)
        self.debug_pub.publish(self.bridge.cv2_to_imgmsg(frame, encoding='bgr8'))

    # ------------------------------------------------------------------
    def publish_tf(self, marker_id, rvec, tvec, stamp):
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.target_frame
        t.child_frame_id = 'aruco_%d' % marker_id
        t.transform.translation.x = float(tvec[0][0])
        t.transform.translation.y = float(tvec[1][0])
        t.transform.translation.z = float(tvec[2][0])
        qx, qy, qz, qw = rvec_tvec_to_quaternion(rvec)
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = ArucoNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    # try_shutdown is safe if Ctrl+C already shut rclpy down (no traceback on exit).
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
