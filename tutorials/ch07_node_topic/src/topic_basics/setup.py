from setuptools import find_packages, setup

package_name = 'topic_basics'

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
    description='Chapter 07 example: publisher, subscriber and a custom message',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'talker = topic_basics.talker:main',
            'listener = topic_basics.listener:main',
            'status_publisher = topic_basics.status_publisher:main',
        ],
    },
)
