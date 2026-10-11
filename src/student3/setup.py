from glob import glob

from setuptools import find_packages, setup


package_name = 'project_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Robotikprojekt Team',
    maintainer_email='robotik-team@example.invalid',
    description='State machine and dashboard for the UR pick-and-place project.',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'state_machine = project_control.state_machine_node:main',
            'dashboard = project_control.dashboard_node:main',
            'mock_robot = project_control.mock_robot:main',
        ],
    },
)