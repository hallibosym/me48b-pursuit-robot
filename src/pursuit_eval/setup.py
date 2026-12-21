from setuptools import setup

package_name = 'pursuit_eval'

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
    description='Run logger and KPI analysis',
    license='MIT',
    entry_points={
        'console_scripts': [
            'run_logger = pursuit_eval.run_logger:main',
            'mapping_tour = pursuit_eval.mapping_tour:main',
            'watch_events = pursuit_eval.watch_events:main',
        ],
    },
)
