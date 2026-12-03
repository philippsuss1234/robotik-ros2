from glob import glob
from setuptools import find_packages, setup

package_name = 'project_hardware'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/description', glob('description/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Robotikprojekt Team',
    maintainer_email='246079605+philippsuss1234@users.noreply.github.com',
    description='Isolated UR5e motion and optional Robotiq 2F-85 URCap adapters.',
    license='TODO',
    entry_points={
        'console_scripts': [
            'ur5e_motion_server = project_hardware.ur5e_motion_server:main',
            'robotiq_2f85_urcap_server = project_hardware.robotiq_2f85_urcap_server:main',
        ],
    },
)
