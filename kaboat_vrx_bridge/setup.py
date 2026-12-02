from glob import glob
from setuptools import setup

package_name = 'kaboat_vrx_bridge'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='KABOAT buoy_avoidance_pkg 를 VRX 에 붙이는 어댑터',
    license='MIT',
    entry_points={
        'console_scripts': [
            'vrx_state_bridge = kaboat_vrx_bridge.vrx_state_bridge:main',
            'vfh_test_follower = kaboat_vrx_bridge.vfh_test_follower:main',
            'vrx_cloud_leveler = kaboat_vrx_bridge.vrx_cloud_leveler:main',
            'vrx_placard_detector = kaboat_vrx_bridge.vrx_placard_detector:main',
            'vrx_docking_detector = kaboat_vrx_bridge.vrx_docking_detector:main',
            'vrx_simulink_bridge = kaboat_vrx_bridge.vrx_simulink_bridge:main',
            'vrx_rw_front = kaboat_vrx_bridge.vrx_rw_front:main',
            'vrx_search_target = kaboat_vrx_bridge.vrx_search_target:main',
            'vrx_jev_supervisor = kaboat_vrx_bridge.vrx_jev_supervisor:main',
            'vrx_trap_injector = kaboat_vrx_bridge.vrx_trap_injector:main',
        ],
    },
)
