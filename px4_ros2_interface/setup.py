from setuptools import find_packages, setup

package_name = 'px4_ros2_interface'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='J2MIN',
    maintainer_email='J2MIN@users.noreply.github.com',
    description='ROS 2 nodes for reading PX4 state and testing the Offboard message path',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
		'px4_subscriber = px4_ros2_interface.px4_subscriber:main',
        'offboard_test = px4_ros2_interface.offboard_test:main',
        ],
    },
)
