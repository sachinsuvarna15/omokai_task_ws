from setuptools import find_packages, setup

package_name = 'omokai_github_f2_trial'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'numpy', 'scipy'],
    zip_safe=True,
    maintainer='Omokai trial',
    maintainer_email='noreply@example.com',
    description='Strict upstream-behavior ROS 2 standalone F2 trial with direct three-robot command ownership.',
    license='Research trial; upstream algorithm attribution in README.',
    entry_points={
        'console_scripts': [
            'github_f2_trial = omokai_github_f2_trial.github_f2_trial_node:main',
        ],
    },
)
