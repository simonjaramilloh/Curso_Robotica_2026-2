import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'autel_stn_inspector'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='simonjaramilloh',
    maintainer_email='simonjaramilloh@unal.edu.co',
    description='Controlador de navegacion autonoma por waypoints para Autel EVO Max 4T en STN 500 kV',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'clean_waypoint_navigator = autel_stn_inspector.clean_waypoint_navigator:main',
            'mission_keyboard_controller = autel_stn_inspector.mission_keyboard_controller:main',
            'sensor_monitor = autel_stn_inspector.sensor_monitor:main',
            'hybrid_line_inspector = autel_stn_inspector.hybrid_line_inspector:main',
        ],
    },
)
