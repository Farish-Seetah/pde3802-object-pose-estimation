"""Full-system launch: camera (with calibration), static frames, detectors, RViz.

    ros2 launch pose_estimation pose_estimation.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('pose_estimation')
    default_calib = os.path.join(share, 'config', 'camera_calibration.yaml')
    default_rviz = os.path.join(share, 'rviz', 'pose_estimation.rviz')

    camera_device = LaunchConfiguration('camera_device')
    calibration_file = LaunchConfiguration('calibration_file')
    marker_size = LaunchConfiguration('marker_size')
    use_rviz = LaunchConfiguration('use_rviz')
    use_object_node = LaunchConfiguration('use_object_node')

    # v4l2_camera is Linux only, so Windows (os.name 'nt') uses image_publisher with a webcam index.
    if os.name == 'nt':
        default_device = '0'
        camera_node = Node(
            package='image_publisher', executable='image_publisher_node',
            namespace='camera',
            parameters=[{
                # Force a string, otherwise '0' is read as an int and the node rejects it.
                'filename': ParameterValue(camera_device, value_type=str),
                'publish_rate': 30.0,
                'frame_id': 'camera_optical_frame',
                # 'file://D:\...' is rejected on Windows, so load the package's calibration file.
                'camera_info_url': 'package://pose_estimation/config/camera_calibration.yaml',
            }],
            output='screen',
        )
    else:
        default_device = '/dev/video0'
        camera_node = Node(
            package='v4l2_camera', executable='v4l2_camera_node',
            namespace='camera',
            parameters=[{
                'video_device': camera_device,
                'image_size': [640, 480],
                'camera_frame_id': 'camera_optical_frame',
                'camera_info_url': ['file://', calibration_file],
            }],
            output='screen',
        )

    return LaunchDescription([
        DeclareLaunchArgument('camera_device', default_value=default_device),
        DeclareLaunchArgument('calibration_file', default_value=default_calib),
        DeclareLaunchArgument('marker_size', default_value='0.05'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('use_object_node', default_value='true'),

        # --- camera driver (on Linux, swap to usb_cam if v4l2_camera rejects the format) ---
        camera_node,

        # --- static frame: camera_link -> camera_optical_frame (REP-103) ----
        # optical: x right, y down, z forward  =>  Rx(-90) then Rz(-90)
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            arguments=['--x', '0', '--y', '0', '--z', '0',
                       '--qx', '-0.5', '--qy', '0.5', '--qz', '-0.5', '--qw', '0.5',
                       '--frame-id', 'camera_link',
                       '--child-frame-id', 'camera_optical_frame'],
            output='screen',
        ),

        # Python nodes use their built-in defaults (topics, IDs, config/objects.yaml) and only get
        # short '-p' values: on Windows (RoboStack) rclpy crashes on params files and long strings.

        # --- ArUco markers (IDs 3 and 7, set in aruco_node.py) --------------
        Node(
            package='pose_estimation', executable='aruco_node',
            ros_arguments=['-p', ['marker_size:=', marker_size]],
            output='screen',
        ),

        # --- untagged objects (reads config/objects.yaml) -------------------
        Node(
            package='pose_estimation', executable='object_detection_node',
            condition=IfCondition(use_object_node),
            output='screen',
        ),

        # --- RViz with saved config ----------------------------------------
        Node(
            package='rviz2', executable='rviz2',
            condition=IfCondition(use_rviz),
            arguments=['-d', default_rviz],
            output='screen',
        ),
    ])
