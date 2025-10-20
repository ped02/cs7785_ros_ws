from setuptools import find_packages, setup

import os
from glob import glob

package_name = 'wachakorn_maze_action'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        (
            os.path.join('share', package_name, 'models'),
            glob(os.path.join('models', '*')),
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*launch.[pxy][yma]*')),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rachanon',
    maintainer_email='ped02@me.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'wall_in_front = wachakorn_maze_action.wall_in_front:main',
            'test_command_nav2 = wachakorn_maze_action.test_command_nav2:main',
            'maze = wachakorn_maze_action.maze:main',
            'read_sign = wachakorn_maze_action.read_sign:main',
        ],
    },
)
