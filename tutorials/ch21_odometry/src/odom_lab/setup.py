from setuptools import find_packages, setup

package_name = 'odom_lab'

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
    description='21장 예제: 바퀴 오도메트리 계산과 정확도 측정',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'wheel_odom = odom_lab.wheel_odom:main',
            'odom_accuracy = odom_lab.odom_accuracy:main',
        ],
    },
)
