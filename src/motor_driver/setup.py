from setuptools import setup
from glob import glob
import os

package_name = 'motor_driver'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name, ['launch/motor_driver.launch.py']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.launch.py')))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@example.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'can_test = motor_driver.can_test:main',
            'RobStrite_Motor = motor_driver.RobStrite_Motor:main',
            'Wheel_Motor_Driver = motor_driver.motor_driver',
            'robot_keyboard = motor_driver.scripts.robot_keyboard'
        ],
    },
)