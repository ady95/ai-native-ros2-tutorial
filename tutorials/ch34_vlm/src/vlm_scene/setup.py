from setuptools import find_packages, setup

package_name = 'vlm_scene'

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
    description='34장 예제: 카메라 영상을 VLM에 질의하고 답을 ROS 2 메시지로 발행',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'vlm_node = vlm_scene.vlm_node:main',
        ],
    },
)
