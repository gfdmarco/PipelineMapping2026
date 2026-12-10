from glob import glob

from setuptools import find_packages, setup

package_name = 'autonomous_vehicle'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # planner_sim.yaml (padrao do params:= do sim.launch.py), odom2d.yaml e
        # cloud_leveler.yaml (sim.launch.py e replay.launch.py, mapping_simulacao)
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gfdmarco',
    maintainer_email='gfdmarco@users.noreply.github.com',
    description='TODO: Package description',
    license='AGPL-3.0-only',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            "CarNode=autonomous_vehicle.carNode:main",
            "odom2d=autonomous_vehicle.odom2d:main",
            "cloud_leveler=autonomous_vehicle.cloud_leveler:main",
        ],
    },
)
