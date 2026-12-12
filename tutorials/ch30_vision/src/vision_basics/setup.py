from glob import glob

from setuptools import find_packages, setup

package_name = 'vision_basics'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='reader',
    maintainer_email='reader@example.com',
    description='30장 예제: 이미지 토픽 확인, 색 분할 인식, YOLO 추론 노드',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'image_probe = vision_basics.image_probe:main',
            'color_detector = vision_basics.color_detector:main',
            'yolo_detector = vision_basics.yolo_detector:main',
        ],
    },
)
