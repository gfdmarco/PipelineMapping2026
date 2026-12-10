from glob import glob

from setuptools import setup

package_name = 'mapping_simulacao'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/sbg_mock.yaml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gfdmarco',
    maintainer_email='gfdmarco@users.noreply.github.com',
    description='Simulacao no FSDS: ponte do FSDS (LiDAR, cones, GT, referee) e INS simulada (sbg_mock)',
    license='AGPL-3.0-only',
    entry_points={
        'console_scripts': [
            'fsds_bridge=mapping_simulacao.main:main',
            'sbg_mock=mapping_simulacao.sbg_mock:main',
        ],
    },
)
