from setuptools import find_packages, setup

package_name = 'arm_hardware'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@example.com',
    description='Serial bridge from ROS 2 to servo motors',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'serial_bridge = arm_hardware.serial_bridge:main',
        ],
    },
)
