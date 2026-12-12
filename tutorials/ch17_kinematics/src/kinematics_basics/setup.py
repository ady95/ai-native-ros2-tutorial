from glob import glob

from setuptools import find_packages, setup

package_name = 'kinematics_basics'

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
    description='17장 예제: 회전 표현, UR5e 기구학, 차동 구동 오도메트리',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'rotation_demo = kinematics_basics.rotation_demo:main',
            'ik_demo = kinematics_basics.ik_demo:main',
            'fk_vs_tf = kinematics_basics.fk_vs_tf:main',
            'odom_check = kinematics_basics.odom_check:main',
        ],
    },
)
