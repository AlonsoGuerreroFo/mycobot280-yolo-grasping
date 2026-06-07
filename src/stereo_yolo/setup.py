from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'stereo_yolo'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='alonso',
    maintainer_email='darthetter@gmail.com',
    description='YOLO detection with 3D depth estimation from a stereo camera',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'stereo_yolo_node   = stereo_yolo.stereo_yolo_node:main',
            'camera_viewer      = stereo_yolo.test.camera_viewer:main',
            'conveyor_roi_node  = stereo_yolo.conveyor_roi_node:main',
            'camera_watchdog    = stereo_yolo.camera_watchdog_node:main',
            'image_relay        = stereo_yolo.image_relay_node:main',
        ],
    },
)
