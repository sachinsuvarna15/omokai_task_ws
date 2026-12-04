from setuptools import setup

package_name = 'omokai_formation_control'

setup(
    name=package_name,
    version='7.1.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sachin',
    maintainer_email='sachinsuvarna155@gmail.com',
    description='Isolated continuous formation controller V7.1.1 using live map-to-base TF control pose.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'formation_follower = omokai_formation_control.formation_follower:main',
            'entry_pace_proxy = omokai_formation_control.entry_pace_proxy:main',
            'predictive_formation_entry_manager = omokai_formation_control.predictive_formation_entry_manager:main',
            'formation_cmd_status_mux = omokai_formation_control.formation_cmd_status_mux:main',
        ],
    },
)
