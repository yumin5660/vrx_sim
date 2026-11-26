import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'rolling_window_planner_pkg'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.launch.py'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.yaml'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ansl',
    maintainer_email='ansl@todo.todo',
    description='Rolling-window occupancy grid + A*/RRT* local planner for USV (standalone test controller)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'rw_planner_node = rolling_window_planner_pkg.planner_node:main',
        ],
    },
)
