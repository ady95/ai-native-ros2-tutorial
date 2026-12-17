from glob import glob

from setuptools import find_packages, setup

package_name = 'multisim_ur'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/urdf', glob('urdf/*.xacro')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='reader',
    maintainer_email='reader@example.com',
    description='35장 예제: 같은 UR5e 애플리케이션을 Gazebo·MuJoCo·Isaac Sim에서 실행',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'contract_check = multisim_ur.contract_check:main',
            'app_cycle = multisim_ur.app_cycle:main',
        ],
    },
)
