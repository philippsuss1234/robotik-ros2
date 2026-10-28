
from setuptools import find_packages, setup

package_name = 'cube_detection'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/models', ['models/cube_detector_best.pt']),
        (
            'share/' + package_name + '/launch',
            ['launch/cube_detection.launch.py'],
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Robotikprojekt Team',
    maintainer_email='robotik-team@example.com',
    description='ROS 2 node for camera-based cube detection using YOLO',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'detector = cube_detection.detector_node:main',
        ],
    },
)
