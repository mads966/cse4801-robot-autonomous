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
    description='Shared diff-drive robot (URDF + Gazebo Harmonic) for the labs and project.',
    license='MIT',
    entry_points={'console_scripts': []},
)
