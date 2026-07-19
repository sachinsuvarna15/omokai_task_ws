from setuptools import find_packages, setup

package_name = 'omokai_multi_robot_exploration'

setup(
    name=package_name,
    version='0.3.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        (
            'share/' + package_name + '/launch',
            ['launch/slam_toolbox_pose_correction.launch.py'],
        ),
        (
            'share/' + package_name + '/config',
            [
                'config/coordinator.yaml',
                'config/slam_safety.yaml',
                'config/post_exploration.yaml',
            ],
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Sachin Suvarna',
    maintainer_email='sachinsuvarna155@gmail.com',
    description=(
        'One shared multi-robot occupancy map, dynamic scan filtering, '
        'and centralized frontier allocation for Omokai.'
    ),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'slam_loop_safety_supervisor = omokai_multi_robot_exploration.slam_loop_safety_supervisor:main',
            'multi_robot_frontier_coordinator = '
            'omokai_multi_robot_exploration.'
            'multi_robot_frontier_coordinator:main',
            'post_exploration_manager = '
            'omokai_multi_robot_exploration.'
            'post_exploration_manager:main',
            'dynamic_scan_filter = '
            'omokai_multi_robot_exploration.'
            'dynamic_scan_filter:main',
        ],
    },
)
