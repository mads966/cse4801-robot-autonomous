import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'project1_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AI Robotics Course',
    maintainer_email='msilaghi@fit.edu',
    description='CSE4801 project robot (URDF + Gazebo Harmonic), Milestone 2 SLAM / AMCL / Nav2 tools.',
    license='MIT',
    entry_points={'console_scripts': [
        'truth_pose = project1_bringup.truth_pose:main',
        'pose_logger = project1_bringup.pose_logger:main',
        'tour = project1_bringup.tour:main',
        'set_initial_pose = project1_bringup.set_initial_pose:main',
        'nav_goals = project1_bringup.nav_goals:main',
        'replan_test = project1_bringup.replan_test:main',
        'check_platform = project1_bringup.check_platform:main',
        'analyze = project1_bringup.analyze:main',
    ]},
)
