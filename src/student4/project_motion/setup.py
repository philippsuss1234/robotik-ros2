from glob import glob
from setuptools import find_packages, setup
setup(name='project_motion', version='0.1.0', packages=find_packages(),
      data_files=[('share/ament_index/resource_index/packages', ['resource/project_motion']),
                  ('share/project_motion', ['package.xml']),
                  ('share/project_motion/launch', glob('launch/*.launch.py'))],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='Robotikprojekt Team',
      maintainer_email='246079605+philippsuss1234@users.noreply.github.com',
      description='Vision motion planning and gated UR5e position testing.', license='TODO',
      entry_points={'console_scripts': [
          'calibration_node = project_motion.calibration_node:main',
          'vision_motion_planner = project_motion.vision_motion_planner:main',
          'cube_position_test = project_motion.cube_position_test:main',
          'robot_motion = project_motion.robot_motion_node:main',
          'actuators_mock = project_motion.actuators_mock:main',
      ]})
