from glob import glob

from setuptools import setup

package_name = 'mapping_slam'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.lua') + glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gfdmarco',
    maintainer_email='gfdmarco@users.noreply.github.com',
    description='SLAM: configuracao do Cartographer (.lua) e troca para localizacao pura (A10 v2)',
    license='AGPL-3.0-only',
    entry_points={
        'console_scripts': [
            'troca_v2=mapping_slam.troca_v2:main',
            'fase_b_start=mapping_slam.fase_b_start:main',
            'esperar_topico=mapping_slam.esperas:main_esperar_topico',
            'fim_troca=mapping_slam.esperas:main_fim_troca',
        ],
    },
)
