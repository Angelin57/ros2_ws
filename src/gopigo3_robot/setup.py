from setuptools import setup
import os
from glob import glob

package_name = 'gopigo3_robot'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('lib', package_name, 'web'), glob('gopigo3_robot/web/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pi',
    maintainer_email='your@email.com',
    description='GoPiGo3 controller with web interface and autonomous cube pusher',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'gopigo3_controller = gopigo3_robot.gopigo3_controller:main',
            'autonomous_cube_pusher = gopigo3_robot.autonomous_cube_pusher:main',
        ],
    },
)