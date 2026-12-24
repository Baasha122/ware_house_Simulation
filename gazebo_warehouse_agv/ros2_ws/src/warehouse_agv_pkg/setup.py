from setuptools import setup
import os
from glob import glob

package_name = 'warehouse_agv_pkg'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Smart Warehouse Team',
    maintainer_email='owner@example.com',
    description='Smart Warehouse Digital Twin ROS 2 Jazzy package for AGV-EB300.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'warehouse_mission_node = warehouse_agv_pkg.warehouse_mission_node:main',
        ],
    },
)
