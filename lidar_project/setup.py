from setuptools import find_packages, setup

package_name = 'lidar_project'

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
    maintainer='teo',
    maintainer_email='beo.orfeus@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
		'motor_controller = lidar_project.motor_controller:main',
        'battery_publisher = lidar_project.battery_publisher:main',
        'battery_subscriber = lidar_project.battery_subscriber:main',
        'odometry_publisher = lidar_project.odometry_publisher:main',
        'odom_plotter = lidar_project.odom_plotter:main',
        'drive = lidar_project.drive:main',
        'drive_publisher = lidar_project.drive_publisher:main',
        'drive_subscriber = lidar_project.drive_subscriber:main',
        'odometry_subscriber = lidar_project.odometry_subscriber:main',
        ],
    },
)
