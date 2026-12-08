from glob import glob

from setuptools import find_packages, setup

package_name = 'tb3_patrol'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ai-native-ros2',
    maintainer_email='noreply@example.com',
    description='PoC 1 reference solution: TurtleBot3 patrol with Nav2',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': ['patrol_node = tb3_patrol.patrol_node:main'],
    },
)
