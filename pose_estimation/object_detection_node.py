"""Untagged object pose estimation.

Three strategies, chosen per object in config/objects.yaml:

1. 'color'  : HSV threshold -> largest contour -> centroid + apparent size
             -> depth from similar-triangles (needs known real size).
2. 'ball'   : HSV mask + HoughCircles -> circle centre + radius -> depth.
3. 'texture': ORB feature match vs a reference photo of a flat object ->
             homography -> 4 corners -> solvePnP (needs real width/height).

Publishes TF <target_frame> -> <object name> while the object is visible;
stops publishing when it is lost so the frame disappears from RViz.

Targets OpenCV 4.6 (apt on Ubuntu 24.04). No pip OpenCV.
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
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
import yaml

# A real box fills most of its rotated bounding rectangle; LED strips and glare do not.
MIN_BOX_FILL_RATIO = 0.7
MAX_BOX_ASPECT_RATIO = 2.0


# ---------------------------------------------------------------------------
def load_objects(path):
    with open(path, 'r') as f:
        data = yaml.safe_load(f)
    return data.get('objects', []) if data else []


# ---------------------------------------------------------------------------
class ObjectDetectionNode(Node):

    def __init__(self):
        super().__init__('object_detection_node')

        self.declare_parameter('objects_file', '')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('target_frame', 'camera_optical_frame')
        self.declare_parameter('min_area_px', 400)
        self.declare_parameter('texture_match_ratio', 0.75)

        objects_file = str(self.get_parameter('objects_file').value)
        image_topic = str(self.get_parameter('image_topic').value)
        camera_info_topic = str(self.get_parameter('camera_info_topic').value)
        self.target_frame = str(self.get_parameter('target_frame').value)
        self.min_area_px = int(self.get_parameter('min_area_px').value)
        self.match_ratio = float(self.get_parameter('texture_match_ratio').value)

        # Default to the installed config, so launch does not pass a long path (crashes rclpy on Windows).
        if not objects_file:
            objects_file = os.path.join(
                get_package_share_directory('pose_estimation'), 'config', 'objects.yaml')
        if not os.path.isfile(objects_file):
            self.get_logger().error('objects_file not found: %r' % objects_file)
            raise RuntimeError('missing objects_file')
        self.objects = load_objects(objects_file)

        # Preload reference images for texture objects
        for obj in self.objects:
            if obj['type'] == 'texture':
                ref_path = obj.get('reference_image', '')
                # Relative paths are next to objects.yaml, so the same config works on PC and Pi.
                if ref_path and not os.path.isabs(ref_path):
                    ref_path = os.path.join(os.path.dirname(objects_file), ref_path)
                img = cv2.imread(ref_path, cv2.IMREAD_GRAYSCALE) if ref_path else None
                if img is None:
                    self.get_logger().error('cannot read reference image %r' % ref_path)
                obj['_ref'] = img
                obj['_orb'] = cv2.ORB_create(nfeatures=500)
                obj['_kp'], obj['_des'] = obj['_orb'].detectAndCompute(img, None) if img is not None else (None, None)
                obj['_matcher'] = cv2.BFMatcher(cv2.NORM_HAMMING)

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
            'object_detection_node ready with %d object(s): %s' %
            (len(self.objects), [o['name'] for o in self.objects]))

    # ------------------------------------------------------------------
    def camera_info_cb(self, msg):
        if self.camera_matrix is not None:
            return
        # fx or fy of 0 means the placeholder calibration, which would divide by zero.
        if len(msg.k) != 9 or msg.k[0] == 0.0 or msg.k[4] == 0.0:
            self.get_logger().warn('camera_info has empty K; is the calibration loaded?', once=True)
        else:
            self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.dist_coeffs = np.array(msg.d, dtype=np.float64)

    # ------------------------------------------------------------------
    def image_cb(self, msg):
        if self.camera_matrix is None:
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error('cv_bridge conversion failed: %s' % exc)
            return

        debug = frame.copy()
        for obj in self.objects:
            pose = self.estimate(obj, frame, debug)  # (x, y, z) or None
            if pose is not None:
                self.publish_tf(obj['name'], pose, msg.header.stamp)

        self.debug_pub.publish(self.bridge.cv2_to_imgmsg(debug, encoding='bgr8'))

    # ------------------------------------------------------------------
    def estimate(self, obj, frame, debug):
        otype = obj['type']
        if otype == 'color':
            return self.estimate_color(obj, frame, debug)
        if otype == 'ball':
            return self.estimate_ball(obj, frame, debug)
        if otype == 'texture':
            return self.estimate_texture(obj, frame, debug)
        self.get_logger().warn('unknown object type %r' % otype)
        return None

    # ------------------------------------------------------------------
    def hsv_mask(self, frame, obj):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        lower = np.array(obj['hsv_lower'], dtype=np.uint8)
        upper = np.array(obj['hsv_upper'], dtype=np.uint8)
        mask = cv2.inRange(hsv, lower, upper)
        # allow hue wrap-around if 'hsv_upper2' given (e.g. red near 0/180)
        if 'hsv_upper2' in obj and 'hsv_lower2' in obj:
            mask |= cv2.inRange(hsv, np.array(obj['hsv_lower2'], np.uint8),
                                np.array(obj['hsv_upper2'], np.uint8))
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        return mask

    def centroid_to_xyz(self, u, v, apparent_px, real_size_m):
        fx = self.camera_matrix[0, 0]
        fy = self.camera_matrix[1, 1]
        cx = self.camera_matrix[0, 2]
        cy = self.camera_matrix[1, 2]
        if apparent_px <= 0:
            return None
        z = real_size_m * fx / apparent_px
        x = (u - cx) * z / fx
        y = (v - cy) * z / fy
        return (x, y, z)

    # ------------------------------------------------------------------
    def estimate_color(self, obj, frame, debug):
        mask = self.hsv_mask(frame, obj)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        # Largest blob that is big enough and box-shaped, so red lights elsewhere are ignored.
        best_contour = None
        best_area = self.min_area_px
        for contour in contours:
            area = cv2.contourArea(contour)
            if area >= best_area and self.looks_like_box(contour):
                best_contour = contour
                best_area = area
        if best_contour is None:
            return None
        # Measure the box side, not its enclosing circle (the circle is the diagonal, 1.41x too big).
        (u, v), (rect_width, rect_height), _angle = cv2.minAreaRect(best_contour)
        apparent = max(rect_width, rect_height)
        radius = apparent / 2.0
        pose = self.centroid_to_xyz(u, v, apparent, float(obj['size']))
        if pose is None:
            return None
        cv2.circle(debug, (int(u), int(v)), int(radius), (0, 255, 0), 2)
        cv2.putText(debug, obj['name'], (int(u) - 30, int(v) - int(radius) - 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        return pose

    def looks_like_box(self, contour):
        """True if the blob is solid and roughly square (OpenCV docs, contour features)."""
        _centre, (rect_width, rect_height), _angle = cv2.minAreaRect(contour)
        if rect_width <= 0 or rect_height <= 0:
            return False
        fill_ratio = cv2.contourArea(contour) / (rect_width * rect_height)
        aspect_ratio = max(rect_width, rect_height) / min(rect_width, rect_height)
        return fill_ratio >= MIN_BOX_FILL_RATIO and aspect_ratio <= MAX_BOX_ASPECT_RATIO

    # ------------------------------------------------------------------
    def estimate_ball(self, obj, frame, debug):
        mask = self.hsv_mask(frame, obj)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        gray = cv2.bitwise_and(gray, gray, mask=mask)
        gray = cv2.medianBlur(gray, 5)
        circles = cv2.HoughCircles(
            gray, cv2.HOUGH_GRADIENT, dp=1.2, minDist=40,
            param1=80, param2=25, minRadius=8, maxRadius=200)
        if circles is None:
            return None
        u, v, radius = circles[0][0]
        pose = self.centroid_to_xyz(u, v, 2.0 * radius, float(obj['size']))
        if pose is None:
            return None
        cv2.circle(debug, (int(u), int(v)), int(radius), (255, 0, 0), 2)
        cv2.putText(debug, obj['name'], (int(u) - 30, int(v) - int(radius) - 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 1)
        return pose

    # ------------------------------------------------------------------
    def estimate_texture(self, obj, frame, debug):
        if obj.get('_ref') is None or obj.get('_des') is None:
            return None
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        orb = obj['_orb']
        kp, des = orb.detectAndCompute(gray, None)
        if des is None or len(kp) < 4:
            return None
        knn = obj['_matcher'].knnMatch(obj['_des'], des, k=2)
        good = [m for m, n in knn
                if m.distance < self.match_ratio * n.distance]
        min_matches = int(obj.get('min_matches', 12))
        if len(good) < min_matches:
            return None

        ref_pts = np.float32([obj['_kp'][m.queryIdx].pt for m in good]).reshape(-1, 1, 2)
        img_pts = np.float32([kp[m.trainIdx].pt for m in good]).reshape(-1, 1, 2)
        H, _ = cv2.findHomography(ref_pts, img_pts, cv2.RANSAC, 4.0)
        if H is None:
            return None

        h, w = obj['_ref'].shape
        ref_corners = np.float32([[0, 0], [w, 0], [w, h], [0, h]]).reshape(-1, 1, 2)
        corners = cv2.perspectiveTransform(ref_corners, H).reshape(-1, 2)

        w_m = float(obj['width'])
        h_m = float(obj['height'])
        objp = np.array(
            [[-w_m / 2,  h_m / 2, 0.0],
             [ w_m / 2,  h_m / 2, 0.0],
             [ w_m / 2, -h_m / 2, 0.0],
             [-w_m / 2, -h_m / 2, 0.0]], dtype=np.float32)
        ok, rvec, tvec = cv2.solvePnP(
            objp, corners.astype(np.float32),
            self.camera_matrix, self.dist_coeffs, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            return None

        for i in range(4):
            p1 = tuple(corners[i].astype(int))
            p2 = tuple(corners[(i + 1) % 4].astype(int))
            cv2.line(debug, p1, p2, (0, 0, 255), 2)
        cv2.putText(debug, obj['name'], tuple(corners[0].astype(int)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
        return (float(tvec[0][0]), float(tvec[1][0]), float(tvec[2][0]))

    # ------------------------------------------------------------------
    def publish_tf(self, name, xyz, stamp):
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.target_frame
        t.child_frame_id = name
        t.transform.translation.x = xyz[0]
        t.transform.translation.y = xyz[1]
        t.transform.translation.z = xyz[2]
        # position-only requirement (01-requirements sec. 6): identity rotation
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = 0.0
        t.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = ObjectDetectionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    # try_shutdown is safe if Ctrl+C already shut rclpy down (no traceback on exit).
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
