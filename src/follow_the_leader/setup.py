import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'follow_the_leader'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Follow the Leader Team',
    maintainer_email='maintainer@example.com',
    description='LiDAR-based autonomous Follow-the-Leader controller for two TurtleBot3 Burgers in ROS 2 Jazzy.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'follower_controller = follow_the_leader.follower_controller:main',
        ],
    },
)
