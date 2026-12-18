from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'arm_pose_goal'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pranav',
    maintainer_email='you@example.com',
    description='Send an (x, y, z) position goal, relative to the base frame, to the arm via MoveIt2',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'move_to_pose = arm_pose_goal.move_to_pose:main',
            'interactive_target = arm_pose_goal.interactive_pose_marker:main',
            'analytical_move_to_pose = arm_pose_goal.analytical_move_to_pose:main',
            'click_to_move = arm_pose_goal.click_to_move:main',
            'camera_calibration = arm_pose_goal.camera_calibration:main',
            'hand_plane_calibration = arm_pose_goal.hand_plane_calibration:main',
            'fist_hand_teleop = arm_pose_goal.fist_hand_teleop:main',
            'object_pickup = arm_pose_goal.object_pickup:main',
        ],
    },
)
