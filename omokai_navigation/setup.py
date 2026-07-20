import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'omokai_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'behavior_trees'), glob('behavior_trees/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sachin',
    maintainer_email='sachinsuvarna155@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'robot_direct_nav_manager = omokai_navigation.robot_direct_nav_manager:main',
        	'human_marker_publisher = omokai_navigation.human_marker_publisher:main',
        	'bookstore_dynamic_object_tracker = omokai_navigation.bookstore_dynamic_object_tracker:main',
        	'odom_tf_broadcaster = omokai_navigation.odom_tf_broadcaster:main',
        	'human_actor_tf_broadcaster = omokai_navigation.human_actor_tf_broadcaster:main',
        	'human_occupancy_grid = omokai_navigation.human_occupancy_grid:main',
        	'human_actor_odom_publisher = omokai_navigation.human_actor_odom_publisher:main',
        	'human_nav2_goal_bridge = omokai_navigation.human_nav2_goal_bridge:main',
        	'robot_localization_recovery_supervisor = omokai_navigation.robot_localization_recovery_supervisor:main',
        	'robot_route_manager = omokai_navigation.robot_route_manager:main',
        	'agent_docking_manager = omokai_navigation.agent_docking_manager:main',
        	'human_route_manager = omokai_navigation.human_route_manager:main',
        	'agent_navigation_arbiter = omokai_navigation.agent_navigation_arbiter:main',
        	'agent_auto_dock_manager = omokai_navigation.agent_auto_dock_manager:main',
        	'agent_stay_manager = omokai_navigation.agent_stay_manager:main',
        ],
    },
)
