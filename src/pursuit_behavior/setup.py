from setuptools import setup

package_name = 'pursuit_behavior'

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
    description='Pursuit state machine, turret control, simulated person and shot referee',
    license='MIT',
    entry_points={
        'console_scripts': [
            'pursuit_manager = pursuit_behavior.pursuit_manager:main',
            'turret_controller = pursuit_behavior.turret_controller:main',
            'person_mover = pursuit_behavior.person_mover:main',
            'shot_referee = pursuit_behavior.shot_referee:main',
        ],
    },
)
