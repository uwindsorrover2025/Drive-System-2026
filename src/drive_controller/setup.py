from setuptools import setup, find_packages
import os
from glob import glob

package_name = 'drive_controller'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'python-can'],
    zip_safe=True,
    maintainer='UWR Team',
    maintainer_email='rover@uwindsor.ca',
    description='Production-grade 6-motor differential drive controller for UWR Mars Rover',
    license='MIT',
    entry_points={
        'console_scripts': [
            'drive_controller = drive_controller.drive_controller_node:main',
        ],
    },
)
