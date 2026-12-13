import os
from glob import glob

from setuptools import setup

package_name = 'cafe_butler'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mithill Prabhu',
    maintainer_email='mithill@example.com',
    description='Cafe butler robot for the French Door cafe: order handling on Nav2',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'butler_node = cafe_butler.butler_node:main',
            'run_tests = cafe_butler.test_scenarios:main',
        ],
    },
)
