from setuptools import setup

package_name = 'go2_imu_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jaewoong',
    maintainer_email='you@example.com',
    description='Bridge from unitree_go/SportModeState IMU to sensor_msgs/Imu',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # 여기!
            'go2_imu_bridge_node = go2_imu_bridge.go2_imu_bridge_node:main',
            'go2_imu_tf_broadcaster = go2_imu_bridge.go2_imu_tf_broadcaster:main',
        ],
    },
)

