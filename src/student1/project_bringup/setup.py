from glob import glob
from setuptools import find_packages, setup


setup(name='project_bringup', version='0.1.0', packages=find_packages(),
      data_files=[('share/ament_index/resource_index/packages', ['resource/project_bringup']),
                  ('share/project_bringup', ['package.xml']),
                  ('share/project_bringup/launch', glob('launch/*.launch.py'))],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='Robotikprojekt Team',
      maintainer_email='246079605+philippsuss1234@users.noreply.github.com',
      description='Shared hardware-first UR5e bringup with an integration-test mock.', license='TODO',
      entry_points={'console_scripts': ['camera_mock = project_bringup.camera_mock:main', 'control_mock_bridge = project_bringup.control_mock_bridge:main']})