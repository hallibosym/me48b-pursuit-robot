from setuptools import setup

package_name = 'pursuit_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ME48B Team',
    maintainer_email='team@example.com',
    description='Person detectors (camera, LiDAR, thermal), security-camera monitor and target EKF',
    license='MIT',
    entry_points={
        'console_scripts': [
            'camera_detector = pursuit_perception.camera_detector:main',
            'lidar_detector = pursuit_perception.lidar_detector:main',
            'thermal_detector = pursuit_perception.thermal_detector:main',
            'target_ekf = pursuit_perception.target_ekf:main',
            'security_monitor = pursuit_perception.security_monitor:main',
        ],
    },
)
