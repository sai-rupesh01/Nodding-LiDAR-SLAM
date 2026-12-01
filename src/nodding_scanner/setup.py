from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'nodding_scanner'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        
        # --- FIXED BLOCK: Installs BOTH Python and XML launch files ---
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.xml')),
        
        # This line installs your URDF files
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='orangepi',
    maintainer_email='orangepi@todo.todo',
    description='3D scanning using a nodding 2D RPLidar and IMU',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # Link the command 'assembler' to the main function in your script
            'assembler = nodding_scanner.assembler:main',
            # Link the command 'arduino_bridge' to the newly moved Python script
            'arduino_bridge = nodding_scanner.arduino_bridge:main',
        ],
    },
)
