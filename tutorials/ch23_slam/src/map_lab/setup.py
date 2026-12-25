from setuptools import find_packages, setup

package_name = 'map_lab'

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
    description='23장 예제: 탐색 주행, SLAM 지도 품질 측정',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'wander = map_lab.wander:main',
            'map_probe = map_lab.map_probe:main',
            'map_quality = map_lab.map_quality:main',
        ],
    },
)
