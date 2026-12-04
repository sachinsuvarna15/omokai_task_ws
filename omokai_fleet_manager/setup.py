import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'omokai_fleet_manager'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sachin',
    maintainer_email='sachinsuvarna155@gmail.com',
    description=(
        'Omokai fleet foundation plus safe router-owned column formation movement.'
    ),
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'fleet_state_manager = omokai_fleet_manager.fleet_state_manager:main',
            'resource_reservation_manager = omokai_fleet_manager.resource_reservation_manager:main',
            'column_formation_coordinator = omokai_fleet_manager.column_formation_coordinator:main',
        ],
    },
)
