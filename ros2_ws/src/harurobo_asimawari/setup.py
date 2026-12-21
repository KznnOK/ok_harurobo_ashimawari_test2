from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'harurobo_asimawari'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'web'), glob('web/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='ubuntu@example.com',
    description='4-wheel omni field-centric teleop, IMU serial receiver, and CAN velocity driver for Harurobo 2026.',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'imu_serial_node = harurobo_asimawari.imu_serial_node:main',
            'field_teleop_node = harurobo_asimawari.field_teleop_node:main',
            'omni_drive_node = harurobo_asimawari.omni_drive_node:main',
            'web_visualizer_node = harurobo_asimawari.web_visualizer_node:main',
            'wheel_diag_node = harurobo_asimawari.wheel_diag_node:main',
        ],
    },
)
