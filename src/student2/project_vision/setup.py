from glob import glob
from setuptools import find_packages, setup
setup(name='project_vision', version='0.1.0', packages=find_packages(),
      data_files=[('share/ament_index/resource_index/packages', ['resource/project_vision']),
                  ('share/project_vision', ['package.xml']),
                  ('share/project_vision/launch', glob('launch/*.launch.py'))],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='Robotikprojekt Team',
      maintainer_email='246079605+philippsuss1234@users.noreply.github.com',
      description='Team integration scaffold; mock data only.', license='TODO',
      entry_points={'console_scripts': ['vision_mock = project_vision.vision_mock:main']})
