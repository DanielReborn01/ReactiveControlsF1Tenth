import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'follow_the_gap_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='DanielReborn01',
    maintainer_email='williamamaya@espol.edu.ec',
    description='Reactive Follow the Gap controllers for F1TENTH',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'gap_node = follow_the_gap_pkg.gap_node:main',
            'gap_obs_node = follow_the_gap_pkg.gap_obs_node:main',
            'opp_gap_node = follow_the_gap_pkg.opp_gap_node:main',
        ],
    },
)
