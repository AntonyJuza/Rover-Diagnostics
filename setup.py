from setuptools import setup
import os
from glob import glob

package_name = 'rover_diagnostics'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'web'), glob('web/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Juza',
    maintainer_email='Antonyjuza@gmail.com',
    description='Wheel encoder and IMU diagnostics with real-time web dashboard',
    license='MIT',
    entry_points={
        'console_scripts': [
            'diagnostics_node = rover_diagnostics.diagnostics_node:main',
        ],
    },
)
