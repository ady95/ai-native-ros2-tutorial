from setuptools import find_packages, setup

package_name = 'scan_guard'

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
    description='41장 예제: LiDAR 전처리 노드, 장애 주입, bag 분석',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'scan_guard = scan_guard.scan_guard:main',
            'fault_injector = scan_guard.fault_injector:main',
            'bag_report = scan_guard.bag_report:main',
        ],
    },
)
