from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'restaurant_butler'

setup(
    name=package_name,
    version='1.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
         glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sedhu',
    maintainer_email='sedhu@example.com',
    description='ROS 2 Restaurant Butler Robot Delivery System for The French Door Cafe',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'order_manager = restaurant_butler.order_manager:main',
            'robot_controller = restaurant_butler.robot_controller:main',
            'kitchen_manager = restaurant_butler.kitchen_manager:main',
            'butler_cli = restaurant_butler.butler_cli:main',
        ],
    },
)
