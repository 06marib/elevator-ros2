from setuptools import find_packages, setup

package_name = 'elevator_control'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='EOII',
    maintainer_email='todo@example.com',
    description='Nodos de control del ascensor simulado para el trabajo de EOII',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'run_elevator = elevator_control.elevator_node:main',
            'run_monitor = elevator_control.monitor_node:main',
            'call_elevator = elevator_control.call_elevator:main',
        ],
    },
)
