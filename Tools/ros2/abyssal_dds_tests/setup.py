# Copyright (C) 2026 Ali Berrehail
import os

from glob import glob

from setuptools import setup

package_name = 'abyssal_dds_tests'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.parm")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='maintainer',
    maintainer_email='maintainer@abyssal.org',
    description='Tests for the Abyssal AP_DDS library',
    license='GPL-3.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            "time_listener = abyssal_dds_tests.time_listener:main",
            "plane_waypoint_follower = abyssal_dds_tests.plane_waypoint_follower:main",
            "pre_arm_check = abyssal_dds_tests.pre_arm_check_service:main",
            "copter_takeoff = abyssal_dds_tests.copter_takeoff:main",
        ],
    },
)
