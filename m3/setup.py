# ----- [Step 8] setup.py: the ROS 2 package, so that "ros2 run m3e mission" works on the laptop -----
# Build from the workspace root:  colcon build --packages-select m3e && source install/setup.bash
# The mission finds provided/ and worlds/ next to its source file when run as python3 m3e/mission.py, and in
# share/m3e (installed below) when run as ros2 run m3e mission.
import glob

from setuptools import setup

setup(
    name='m3e',
    version='1.0.0',
    packages=['m3e'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/m3e']),
        ('share/m3e', ['package.xml'] + glob.glob('q206*.npy')),       # the tables of m3e/qlearn.py
        ('share/m3e/provided', glob.glob('provided/*.py')),
        ('share/m3e/worlds', glob.glob('worlds/*.csv') + glob.glob('worlds/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='Milestone 3E: reach the door of room 206 on the known map with a particle filter and a Q-table learned in the grid model',
    license='MIT',
    entry_points={'console_scripts': ['mission = m3e.mission:main']},
)
