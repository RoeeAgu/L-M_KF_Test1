from setuptools import find_packages, setup

package_name = 'my_subscriber_pkg'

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
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'listener_noisy = my_subscriber_pkg.gps_imu_subscriber:main',
            'listener_ground = my_subscriber_pkg.ground_truth_subscriber:main',
            'listener_wheels = my_subscriber_pkg.wheel_subscriber:main',
            'dummy_sender = my_subscriber_pkg.dummy_sender:main',
            'ekf_node = my_subscriber_pkg.ekf_node:main',
            'plotter = my_subscriber_pkg.real_time_plotter:main',
        ],
    },
)
