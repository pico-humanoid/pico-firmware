from setuptools import find_packages, setup

package_name = 'pico_ros2'

setup(
    name=package_name,
    version='0.3.2',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
            ['launch/bringup.launch.py', 'launch/_bringup_logging.py']),
        ('share/' + package_name + '/config', ['config/imu.yaml', 'config/mcu.yaml', 'config/ranges.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jetson',
    maintainer_email='jetson@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'imu_driver = scripts.imu_driver:main',
            'mcu_driver = scripts.mcu_driver:main',
            'pid_sim_bridge = scripts.pid_sim_bridge:main',
        ],
    },
)
