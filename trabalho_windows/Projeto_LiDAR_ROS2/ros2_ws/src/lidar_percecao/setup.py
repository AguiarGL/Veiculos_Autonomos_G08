from setuptools import find_packages, setup
setup(name='lidar_percecao', version='0.1.0', packages=find_packages(),
      data_files=[('share/ament_index/resource_index/packages', ['resource/lidar_percecao']),
                  ('share/lidar_percecao', ['package.xml'])],
      package_data={'lidar_percecao.vendor':['LICENSE_PythonRobotics']},
      install_requires=['setuptools'], zip_safe=True,
      maintainer='Grupo LiDAR ATLASCAR2', maintainer_email='grupo@example.invalid',
      description='Perceção e visualização separadas de LiDAR 2D.', license='MIT',
      entry_points={'console_scripts':[
          'percecao = lidar_percecao.node_percecao:main',
          'visualizacao = lidar_percecao.node_visualizacao:main',
          'reprodutor = lidar_percecao.node_reprodutor:main',
          'verificar_ros = lidar_percecao.node_verificar:main']})
