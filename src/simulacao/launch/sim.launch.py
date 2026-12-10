"""sim.launch.py -- pipeline completo de SLAM no FSDS (Fase 6, item 3).

Pre-requisito: FSDS aberto com a pista carregada (mapping_engine/abrir_fsds.sh).
O jeito de sempre e o tests/rodar_simulacao.sh, que valida as opcoes, confere
que o install esta em dia, cria o run e chama este launch. Avulso:

    ros2 launch mapping_simulacao sim.launch.py mapa:=TrainingMap

Ordem (a mesma do script de antes): TFs estaticas, ponte do FSDS, sbg_mock 4 s
depois (YOLO carregando), espera a 1a /imu/odometry (ate 60 s; o Cartographer
so sobe com a INS alinhada) e entao odom2d, cloud_leveler, slam.launch.py
(Cartographer + troca_v2), rosbag, monitores, CarNode e map_viewer.

Encerramento:
  - fechar o map_viewer -> fim_troca (consulta final da trajetoria 0) -> Shutdown;
  - um no essencial terminar (ponte, sbg_mock, odom2d, cloud_leveler, TFs,
    Cartographer, troca_v2, rosbag, CarNode) -> Shutdown. O CarNode freia no
    finally (brake=1.0) ao receber o SIGINT;
  - Ctrl+C no ros2 launch avulso: SIGINT em todos juntos, sem a consulta final.
    O rodar_simulacao.sh roda o fim_troca antes.

Logs: cada processo grava o log proprio na pasta de log do launch (no script,
<run>/ros_log/); <run>/<nome>.log e um symlink para ele (bridge.log,
cartographer.log, troca_v2.log, carnode.log...). Cada linha vem prefixada por
'[<nome>-<N>] '.

Foxy e Humble: so APIs conferidas no ros:foxy (10/12/2026); por isso as TFs
estaticas usam a forma posicional (x y z yaw pitch roll pai filho).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, Shutdown, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

from mapping_slam.launch_util import (achar_raiz, depois_de, essencial, ligar_logs,
                                      preparar_run)

# os mesmos do bag_volta_gt (bag_to_offline.py / carto_offline usam esse conjunto).
# /tf fica de fora de proposito: no replay o Cartographer publica o map->odom de
# novo e o /tf gravado brigaria com ele.
BAG_TOPICS = ['fsdsLidar3D', '/mapping/points_level', '/mapping/odom_2d', '/imu/odometry',
              '/imu/data', '/imu/velocity', '/imu/nav_sat_fix', '/sbg_mock/odom_in_world',
              '/gt/odom', '/gt/cones', '/lidar_node/cones', 'fsdsCones', '/tf_static']


def _config(pacote, arquivo):
    return os.path.join(get_package_share_directory(pacote), 'config', arquivo)


def _yamls_dos_nos():
    """YAML de cada no (Fase 6, item 4): passados aos nos e copiados para o run."""
    return [_config('autonomous_vehicle', 'odom2d.yaml'),
            _config('autonomous_vehicle', 'cloud_leveler.yaml'),
            _config('mapping_slam', 'troca_v2.yaml'),
            _config('mapping_simulacao', 'fsds_bridge.yaml')]


def _verdade(valor):
    return str(valor).strip().lower() in ('true', '1', 'yes', 'on')


def _preparar(context):
    lc = context.launch_configurations
    arquivos = [os.path.join(lc['config_dir'], lc['map_lua']),
                os.path.join(lc['config_dir'], lc['loc_lua']),
                lc['sbg_params']] + _yamls_dos_nos()
    if _verdade(lc['carro']):
        arquivos.append(lc['params'])
    return preparar_run(context, arquivos)


def generate_launch_description():
    cfg = LaunchConfiguration
    share = get_package_share_directory
    args = [
        DeclareLaunchArgument('mapping_root',
                              default_value=EnvironmentVariable('MAPPING_ROOT',
                                                                default_value=achar_raiz(__file__)),
                              description='raiz do mapping_cartographer (padrao: MAPPING_ROOT ou .mapping_root)'),
        DeclareLaunchArgument('run_dir', default_value='',
                              description="pasta do run ('' = cria <raiz>/runs/<data_hora>)"),
        DeclareLaunchArgument('mapa', default_value='desconhecido',
                              description='nome do mapa aberto no FSDS (parametro mapa do CarNode)'),
        DeclareLaunchArgument('params',
                              default_value=os.path.join(share('autonomous_vehicle'), 'config', 'planner_sim.yaml'),
                              description='YAML do CarNode (planner.* e os parametros de ajuste do no)'),
        DeclareLaunchArgument('sbg_params',
                              default_value=os.path.join(share('mapping_simulacao'), 'config', 'sbg_mock.yaml'),
                              description='YAML do sbg_mock (o mesmo formato do driver do SBG)'),
        DeclareLaunchArgument('ins_error', default_value='ins',
                              description='modelo de erro da INS: ins | drift | gt'),
        DeclareLaunchArgument('carro', default_value='true', description='sobe o CarNode'),
        DeclareLaunchArgument('viewer', default_value='true',
                              description='sobe o map_viewer (fechar a janela encerra o run)'),
        DeclareLaunchArgument('gravar_bag', default_value='true',
                              description='grava o rosbag em <run>/bag (~0,5 MB/s)'),
        DeclareLaunchArgument('monitores', default_value='true',
                              description='sobe o loop_monitor e o viz_node'),
        DeclareLaunchArgument('config_dir',
                              default_value=os.path.join(share('mapping_slam'), 'config'),
                              description='pasta dos .lua'),
        DeclareLaunchArgument('map_lua', default_value='fsds_cartographer_janela25.lua',
                              description='lua de mapeamento (voltas 1-3)'),
        DeclareLaunchArgument('loc_lua', default_value='fsds_cartographer_localization.lua',
                              description='lua de localizacao pura (depois da troca)'),
    ]
    raiz = cfg('mapping_root')
    run_dir = cfg('run_dir')

    tf_lidar = Node(  # Lidar1 do settings.json: x=0.45 z=0.55
        package='tf2_ros', executable='static_transform_publisher', exec_name='tf_lidar',
        arguments=['0.45', '0', '0.55', '0', '0', '0', 'base_link', 'lidar_link'], output='own_log')
    tf_imu = Node(  # identidade: a TF odom->base_link da INS ja e no ponto da IMU
        package='tf2_ros', executable='static_transform_publisher', exec_name='tf_imu',
        arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'imu_link'], output='own_log')
    bridge = Node(package='mapping_simulacao', executable='fsds_bridge', exec_name='bridge',
                  parameters=[_config('mapping_simulacao', 'fsds_bridge.yaml')], output='full')
    sbg_mock = Node(package='mapping_simulacao', executable='sbg_mock', exec_name='sbg_mock',
                    parameters=[cfg('sbg_params'), {'mock.error_model': cfg('ins_error')}],
                    output='full')
    esperar_ins = Node(package='mapping_slam', executable='esperar_topico', exec_name='esperar_ins',
                       arguments=['--topico', '/imu/odometry', '--tipo', 'nav_msgs/msg/Odometry',
                                  '--timeout', '60'],
                       output='full')

    # a variacao de roll/pitch da INS fazia o Cartographer 2D inclinar a nuvem
    # (run 20261023_111513): odometria 2D, so yaw, z=0
    odom2d = Node(package='autonomous_vehicle', executable='odom2d', exec_name='odom2d',
                  parameters=[_config('autonomous_vehicle', 'odom2d.yaml')], output='own_log')
    # a ponte publica a nuvem CRUA em fsdsLidar3D (como um LiDAR real). O lidar_z
    # vem so do YAML: um valor inline aqui passaria por cima dele em silencio.
    cloud_leveler = Node(package='autonomous_vehicle', executable='cloud_leveler',
                         exec_name='cloud_leveler',
                         parameters=[_config('autonomous_vehicle', 'cloud_leveler.yaml'),
                                     {'in_topic': 'fsdsLidar3D'}],
                         output='own_log')
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share('mapping_slam'), 'launch', 'slam.launch.py')),
        launch_arguments={
            'config_dir': cfg('config_dir'), 'map_lua': cfg('map_lua'), 'loc_lua': cfg('loc_lua'),
            'use_sim_time': 'false', 'run_dir': run_dir, 'ao_vivo': 'true', 'troca_max_s': '1.0',
            # sem CarNode nao ha /mapping/lap_closed: a troca decide so pelos cruzamentos.
            # O 3 tem que andar junto com o freeze_after_laps do CarNode
            # (planner_sim.yaml) e o n_laps do troca_v2.yaml (mapping_slam)
            'esperar_voltas_carnode': PythonExpression(
                ["'3' if '", cfg('carro'), "'.strip().lower() in ('true', '1', 'yes', 'on') else '0'"]),
        }.items())
    # sigterm_timeout: o rosbag precisa de alguns segundos depois do SIGINT para
    # fechar o arquivo e escrever o metadata.yaml
    bag = ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', [run_dir, '/bag']] + BAG_TOPICS,
                         name='bag', output='own_log', sigterm_timeout='15',
                         condition=IfCondition(cfg('gravar_bag')))
    loop_monitor = ExecuteProcess(cmd=['python3', [raiz, '/tests/monitores/loop_monitor.py']],
                                  name='loop_monitor', output='full',
                                  condition=IfCondition(cfg('monitores')))
    viz = ExecuteProcess(cmd=['python3', [raiz, '/tests/monitores/viz_node.py']],
                         name='viz', output='own_log', condition=IfCondition(cfg('monitores')))
    carnode = Node(package='autonomous_vehicle', executable='CarNode', exec_name='carnode',
                   parameters=[cfg('params'), {'mapa': cfg('mapa')}], output='full',
                   condition=IfCondition(cfg('carro')))
    viewer = ExecuteProcess(cmd=['python3', [raiz, '/tests/monitores/map_viewer.py']],
                            name='map_viewer', output='full', condition=IfCondition(cfg('viewer')))
    fim = ExecuteProcess(cmd=['ros2', 'run', 'mapping_slam', 'fim_troca', run_dir, '--timeout', '5'],
                         name='fim_troca', output='full')

    return LaunchDescription(args + [
        OpaqueFunction(function=_preparar),
        ligar_logs(),
        LogInfo(msg=['=== mapa: ', cfg('mapa'), ' | INS: ', cfg('ins_error'),
                     ' | CarNode: ', cfg('carro'), ' | params: ', cfg('params'), ' ===']),
        tf_lidar, essencial(tf_lidar, 'TF base_link->lidar_link'),
        tf_imu, essencial(tf_imu, 'TF base_link->imu_link'),
        bridge, essencial(bridge, 'ponte do FSDS'),
        TimerAction(period=4.0, actions=[sbg_mock, esperar_ins]),
        essencial(sbg_mock, 'sbg_mock'),
        depois_de(esperar_ins, [
            odom2d, cloud_leveler, slam, bag, loop_monitor, viz, carnode, viewer,
        ]),
        essencial(odom2d, 'odom2d'),
        essencial(cloud_leveler, 'cloud_leveler'),
        essencial(bag, 'rosbag'),
        essencial(carnode, 'CarNode'),
        # fechar o viewer: consulta final da trajetoria 0 ANTES do SIGINT em todos
        depois_de(viewer, [LogInfo(msg='map_viewer fechado: encerrando o run'), fim]),
        depois_de(fim, [Shutdown(reason='map_viewer fechado')]),
    ])
