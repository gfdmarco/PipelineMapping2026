"""slam.launch.py -- pilha de SLAM do Mapeamento: Cartographer 2D + troca_v2 (A10 v2).

O Cartographer le /v2/odom_2d e /v2/points_level, que o troca_v2 repassa de
/mapping/odom_2d e /mapping/points_level (a "porta"); depois da volta 3 o
troca_v2 troca sozinho para localizacao pura (modo b: finish + start_trajectory
no mesmo no, lua de localizacao). Detalhes: src/slam/README.md.

Incluido pelo sim.launch.py (mapping_simulacao). Quem inclui ja definiu o run
(launch_util.preparar_run): run_dir e as variaveis de ambiente. Os dois nos sao
essenciais: se um terminar, o launch inteiro encerra.

Foxy e Humble: so APIs conferidas no ros:foxy (10/12/2026).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from mapping_slam.launch_util import essencial


def generate_launch_description():
    cfg = LaunchConfiguration
    args = [
        DeclareLaunchArgument('config_dir',
                              default_value=os.path.join(get_package_share_directory('mapping_slam'), 'config'),
                              description='pasta dos .lua'),
        DeclareLaunchArgument('map_lua', default_value='fsds_cartographer_janela25.lua',
                              description='lua de mapeamento (voltas 1-3)'),
        DeclareLaunchArgument('loc_lua', default_value='fsds_cartographer_localization.lua',
                              description='lua de localizacao pura (depois da troca)'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='true no replay (bag com --clock)'),
        DeclareLaunchArgument('run_dir', description='pasta do run (sentinelas e eventos do troca_v2)'),
        DeclareLaunchArgument('ao_vivo', default_value='true',
                              description='troca_v2 ao vivo (true) ou replay (false)'),
        DeclareLaunchArgument('troca_max_s', default_value='1.0',
                              description='prazo de cada passo da troca ao vivo (s)'),
        # tem que andar junto com o freeze_after_laps do CarNode e o n_laps do
        # troca_v2.yaml (hoje os tres = 3)
        DeclareLaunchArgument('esperar_voltas_carnode', default_value='3',
                              description='troca so depois de N voltas do CarNode (0 = sem CarNode); '
                                          '= freeze_after_laps do CarNode e n_laps do troca_v2.yaml'),
    ]
    use_sim_time = ParameterValue(cfg('use_sim_time'), value_type=bool)

    cartographer = Node(
        package='cartographer_ros', executable='cartographer_node', exec_name='cartographer',
        arguments=['-configuration_directory', cfg('config_dir'),
                   '-configuration_basename', cfg('map_lua')],
        remappings=[('odom', '/v2/odom_2d'), ('points2', '/v2/points_level'), ('imu', '/imu/data')],
        parameters=[{'use_sim_time': use_sim_time}],
        output='own_log',
    )
    # ajuste (far_m, n_laps, reta...) no troca_v2.yaml; a fiacao do launch vem
    # depois e passa por cima dele
    troca = Node(
        package='mapping_slam', executable='troca_v2', exec_name='troca_v2',
        parameters=[os.path.join(get_package_share_directory('mapping_slam'), 'config', 'troca_v2.yaml'), {
            'use_sim_time': use_sim_time,
            'modo': 'b',
            'out_dir': cfg('run_dir'),
            'loc_config_dir': cfg('config_dir'),
            'loc_config_basename': cfg('loc_lua'),
            'ao_vivo': ParameterValue(cfg('ao_vivo'), value_type=bool),
            'troca_max_s': ParameterValue(cfg('troca_max_s'), value_type=float),
            'esperar_voltas_carnode': ParameterValue(cfg('esperar_voltas_carnode'), value_type=int),
        }],
        output='own_log',
    )
    return LaunchDescription(args + [
        cartographer, essencial(cartographer, 'cartographer_node'),
        troca, essencial(troca, 'troca_v2'),
    ])
