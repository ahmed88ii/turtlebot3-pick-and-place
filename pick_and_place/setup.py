from setuptools import find_packages, setup

package_name = 'pick_and_place'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/simulation.launch.py']),
        ('share/' + package_name + '/worlds', ['worlds/three_tables.world']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ahmed Abdelkader',
    maintainer_email='222726145+ahmed88ii@users.noreply.github.com',
    description='Three-table TurtleBot3 pick-and-place simulation using MoveIt 2 and Gazebo.',
    license='All rights reserved',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': ['pick_and_place = pick_and_place.pick_and_place_node:main',
        ],
    },
)
