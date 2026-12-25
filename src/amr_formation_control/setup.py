from setuptools import find_packages, setup

package_name = 'amr_formation_control'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='son',
    maintainer_email='son@todo.todo',
    description='Multi-AMR formation control algorithms and geometry observer',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'formation_node = amr_formation_control.formation_node:main',
            'formation_observer = amr_formation_control.formation_observer:main',
            'actuator_sim_node = amr_formation_control.actuator_sim_node:main',
            'odom_realism_node = amr_formation_control.odom_realism_node:main',
            'lidar_realism_filter = amr_formation_control.lidar_realism_filter:main',
        ],
    },
)
