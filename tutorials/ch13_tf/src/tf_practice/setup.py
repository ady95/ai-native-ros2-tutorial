from glob import glob

from setuptools import find_packages, setup

package_name = 'tf_practice'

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
    maintainer='reader',
    maintainer_email='reader@example.com',
    description='13장 예제: TF 발행과 조회',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'orbit_broadcaster = tf_practice.orbit_broadcaster:main',
            'frame_watcher = tf_practice.frame_watcher:main',
        ],
    },
)
