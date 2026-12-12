from setuptools import find_packages, setup

package_name = 'service_action_basics'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='reader',
    maintainer_email='reader@example.com',
    description='Chapter 08 example: service and action servers and clients',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'stats_server = service_action_basics.stats_server:main',
            'stats_client = service_action_basics.stats_client:main',
            'move_server = service_action_basics.move_server:main',
            'move_client = service_action_basics.move_client:main',
            'sync_call_deadlock = service_action_basics.sync_call_deadlock:main',
        ],
    },
)
