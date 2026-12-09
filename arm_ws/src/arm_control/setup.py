from setuptools import find_packages, setup

package_name = 'arm_control'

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
    description='Trajectory publisher and slider GUI',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'trajectory_publisher = arm_control.trajectory_publisher:main',
            'slider_gui = arm_control.slider_gui:main',
            'pick_and_place_server = arm_control.pick_and_place_server:main',
        ],
    },
)
