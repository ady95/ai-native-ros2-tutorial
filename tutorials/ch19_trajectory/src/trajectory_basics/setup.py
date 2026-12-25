from setuptools import find_packages, setup

package_name = 'trajectory_basics'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='reader',
    maintainer_email='reader@example.com',
    description='19장 예제: UR 관절 궤적과 추종 오차',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'send_trajectory = trajectory_basics.send_trajectory:main',
            'stop_test = trajectory_basics.stop_test:main',
        ],
    },
)
