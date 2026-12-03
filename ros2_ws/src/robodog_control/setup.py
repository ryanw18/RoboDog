from glob import glob
from setuptools import setup

package_name = 'robodog_control'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='DC motor model, wheel speed loop, wheel odometry, and handle-pull test forces for the RoboDog sim',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'motor_driver = robodog_control.motor_driver_node:main',
            'wheel_odometry = robodog_control.wheel_odometry_node:main',
            'handle_pull = robodog_control.handle_pull_node:main',
            'dob = robodog_control.dob_node:main',
            'admittance = robodog_control.admittance_node:main',
            'force_arrows = robodog_control.force_arrow_node:main',
        ],
    },
)
