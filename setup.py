from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'pose_estimation'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Labcode Team',
    maintainer_email='lab@example.com',
    description='USB webcam pose estimation: ArUco markers and untagged objects',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'aruco_node = pose_estimation.aruco_node:main',
            'object_detection_node = pose_estimation.object_detection_node:main',
        ],
    },
)
