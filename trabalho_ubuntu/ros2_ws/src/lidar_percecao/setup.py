from glob import glob
from setuptools import find_packages, setup
setup(name='lidar_percecao', version='0.1.0', packages=find_packages(),
      data_files=[('share/ament_index/resource_index/packages', ['resource/lidar_percecao']),
                  ('share/lidar_percecao', ['package.xml']),
                  ('share/lidar_percecao/launch', glob('launch/*.launch.py')),
                  ('share/lidar_percecao/config', glob('config/*.yaml'))],
      package_data={'lidar_percecao.vendor':['LICENSE_PythonRobotics']},
      install_requires=['setuptools'], zip_safe=True,
      maintainer='Grupo LiDAR ATLASCAR2', maintainer_email='grupo@example.invalid',
      description='Perceção e visualização separadas de LiDAR 2D.', license='MIT',
      entry_points={'console_scripts':[
          'percecao = lidar_percecao.node_percecao:main',
          'visualizacao = lidar_percecao.node_visualizacao:main']})
