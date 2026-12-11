"""replay.launch.py -- replay da A10 v2 a partir de um bag do FSDS (Fase 6, item 3).

A mesma pilha de SLAM do run ao vivo (slam.launch.py: Cartographer + troca_v2),
alimentada por `ros2 bag play --clock`, com use_sim_time em todos os nos. Faz o
mesmo que o tests/rodar_replay_localizacao.sh --modo b --lua <map_lua>: mapeia,
troca sozinho para localizacao pura depois da volta 3 (modo b) e faz a consulta
final da trajetoria 0 quando o bag acaba. O run sai com o mesmo nome e os mesmos
arquivos, entao o compare_v2.py e o compare_runs.py (docs/TESTES.md, T2) leem os
dois do mesmo jeito.

    ros2 launch mapping_simulacao replay.launch.py bag:=<raiz>/runs/20261107_145701/bag

Ordem: odom_tf_replay (TF odom->base_link a partir de /imu/odometry; o bag nao
tem /tf), static_tf_replay (/tf_static do bag inteiro), odom2d, cloud_leveler,
slam.launch.py, cartographer_occupancy_grid_node, loop_monitor e a gravacao de
/tf e /tracked_pose em <run>/v2_tf. Depois, fim_troca --esperar-pronto (o
V2_READY: o Cartographer ja assina a porta, ate 20 s) e o `ros2 bag play`. No
fim do play, fim_troca --exigir-troca (BAG_ENDED -> FINAL_DONE, ate 20 s) e
Shutdown.

Encerramento: um no essencial terminar (todos, menos o occupancy grid e o
loop_monitor, que so registram) -> Shutdown; o troca_v2 sai sozinho num
V2_ERROR. Sem a troca ou sem a consulta final, o fim_troca registra ERRO no log
do launch. So o modo b (o modo a continua no script).

So no PC (Humble): o `ros2 bag play --clock` nao existe no Foxy. No Foxy o
launch so compila e responde ao --show-args. Rode sozinho: este launch nao
encerra sobras de outros runs (cartographer_node de outro replay publicaria
map->odom junto).

Logs: como no sim.launch.py, <run>/<nome>.log e um symlink para o log proprio de
cada processo (cartographer.log, troca_v2.log, bag_play.log...).
"""
import datetime
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, Shutdown)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node

from mapping_slam.launch_util import (achar_raiz, depois_de, essencial, ligar_logs,
                                      preparar_run)

# os mesmos do tests/rodar_replay_localizacao.sh (o /tf do bag fica de fora: o
# Cartographer publica map->odom de novo e o odom_tf_replay, odom->base_link)
PLAY_TOPICS = ['/fsdsLidar3D', '/imu/odometry', '/imu/data', '/imu/velocity', '/imu/nav_sat_fix',
               '/sbg_mock/odom_in_world', '/gt/odom', '/gt/cones', '/lidar_node/cones',
               '/fsdsCones', '/tf_static']
ESPERA_S = '20'


def _config(pacote, arquivo):
    return os.path.join(get_package_share_directory(pacote), 'config', arquivo)


def _yamls_dos_nos():
    """YAML de cada no que o replay sobe (Fase 6, item 4): passados e copiados para o run."""
    return [_config('autonomous_vehicle', 'odom2d.yaml'),
            _config('autonomous_vehicle', 'cloud_leveler.yaml'),
            _config('mapping_slam', 'troca_v2.yaml')]


def _preparar(context):
    lc = context.launch_configurations
    bag = os.path.realpath(lc['bag']) if lc.get('bag') else ''
    if not os.path.isfile(os.path.join(bag, 'metadata.yaml')):
        raise RuntimeError("bag:=%s nao e uma pasta de bag (sem metadata.yaml)" % lc.get('bag', ''))
    lc['bag'] = bag
    if not lc.get('run_dir'):
        # v2_b_<run do bag>_<data_hora>_<lua sem .lua>, como o rodar_replay_localizacao.sh --lua
        raiz = os.path.realpath(lc.get('mapping_root') or '.')
        lua = os.path.splitext(lc['map_lua'])[0]
        lc['run_dir'] = os.path.join(raiz, 'runs', 'v2_b_%s_%s_%s' % (
            os.path.basename(os.path.dirname(bag)),
            datetime.datetime.now().strftime('%Y%m%d_%H%M%S'), lua))
    arquivos = [os.path.join(lc['config_dir'], lc['map_lua']),
                os.path.join(lc['config_dir'], lc['loc_lua'])] + _yamls_dos_nos()
    return preparar_run(context, arquivos) + [
        LogInfo(msg='=== replay de %s, taxa %s, lua de mapeamento %s ===' % (
            bag, lc['taxa'], lc['map_lua']))]


def generate_launch_description():
    cfg = LaunchConfiguration
    share = get_package_share_directory
    args = [
        DeclareLaunchArgument('mapping_root',
                              default_value=EnvironmentVariable('MAPPING_ROOT',
                                                                default_value=achar_raiz(__file__)),
                              description='raiz do mapping_cartographer (padrao: MAPPING_ROOT ou .mapping_root)'),
        DeclareLaunchArgument('bag', description='pasta do bag (a que tem o metadata.yaml)'),
        DeclareLaunchArgument('taxa', default_value='1.0', description='--rate do ros2 bag play'),
        DeclareLaunchArgument('run_dir', default_value='',
                              description="pasta do run ('' = <raiz>/runs/v2_b_<run>_<data_hora>_<lua>)"),
        DeclareLaunchArgument('config_dir',
                              default_value=os.path.join(share('mapping_slam'), 'config'),
                              description='pasta dos .lua'),
        DeclareLaunchArgument('map_lua', default_value='fsds_cartographer_janela25.lua',
                              description='lua de mapeamento (voltas 1-3)'),
        DeclareLaunchArgument('loc_lua', default_value='fsds_cartographer_localization.lua',
                              description='lua de localizacao pura (depois da troca)'),
        DeclareLaunchArgument('monitores', default_value='true', description='sobe o loop_monitor'),
        DeclareLaunchArgument('occupancy_grid', default_value='true',
                              description='sobe o cartographer_occupancy_grid_node (/map)'),
    ]
    raiz = cfg('mapping_root')
    run_dir = cfg('run_dir')
    sim_time = {'use_sim_time': True}
    ros_sim_time = ['--ros-args', '-p', 'use_sim_time:=true']

    odom_tf = ExecuteProcess(
        cmd=['python3', [raiz, '/tests/replay/odom_tf_replay.py']] + ros_sim_time,
        name='odom_tf_replay', output='own_log')
    # TFs estaticas do bag inteiro num StaticTransformBroadcaster (transient_local)
    static_tf = ExecuteProcess(
        cmd=['python3', [raiz, '/tests/replay/static_tf_replay.py']] + ros_sim_time
        + ['-p', ['bag_dir:=', cfg('bag')]],
        name='static_tf_replay', output='own_log')
    odom2d = Node(package='autonomous_vehicle', executable='odom2d', exec_name='odom2d',
                  parameters=[_config('autonomous_vehicle', 'odom2d.yaml'), sim_time],
                  output='own_log')
    # lidar_z so do YAML (um valor inline passaria por cima dele em silencio)
    cloud_leveler = Node(package='autonomous_vehicle', executable='cloud_leveler',
                         exec_name='cloud_leveler',
                         parameters=[_config('autonomous_vehicle', 'cloud_leveler.yaml'),
                                     {'in_topic': 'fsdsLidar3D', 'use_sim_time': True}],
                         output='own_log')
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share('mapping_slam'), 'launch', 'slam.launch.py')),
        launch_arguments={
            'config_dir': cfg('config_dir'), 'map_lua': cfg('map_lua'), 'loc_lua': cfg('loc_lua'),
            'use_sim_time': 'true', 'run_dir': run_dir, 'ao_vivo': 'false',
            'esperar_voltas_carnode': '0',
        }.items())
    occupancy = Node(package='cartographer_ros', executable='cartographer_occupancy_grid_node',
                     exec_name='occupancy_grid', arguments=['--resolution', '0.05'],
                     parameters=[sim_time], output='own_log',
                     condition=IfCondition(cfg('occupancy_grid')))
    loop_monitor = ExecuteProcess(
        cmd=['python3', [raiz, '/tests/monitores/loop_monitor.py']] + ros_sim_time,
        name='loop_monitor', output='own_log', condition=IfCondition(cfg('monitores')))
    # map->odom gravado para o compare_v2.py (buraco na troca); sigterm_timeout:
    # o rosbag precisa de alguns segundos depois do SIGINT para fechar o arquivo
    tf_record = ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '-o', [run_dir, '/v2_tf'], '/tf', '/tracked_pose'],
        name='tf_record', output='own_log', sigterm_timeout='15')
    pronto = ExecuteProcess(
        cmd=['ros2', 'run', 'mapping_slam', 'fim_troca', run_dir, '--esperar-pronto',
             '--timeout', ESPERA_S],
        name='esperar_pronto', output='full')
    play = ExecuteProcess(
        cmd=['ros2', 'bag', 'play', cfg('bag'), '--clock', '--rate', cfg('taxa'),
             '--qos-profile-overrides-path', [raiz, '/tests/replay/qos_overrides.yaml'],
             '--topics'] + PLAY_TOPICS,
        name='bag_play', output='own_log')
    fim = ExecuteProcess(
        cmd=['ros2', 'run', 'mapping_slam', 'fim_troca', run_dir, '--exigir-troca',
             '--timeout', ESPERA_S],
        name='fim_troca', output='full')

    return LaunchDescription(args + [
        OpaqueFunction(function=_preparar),
        ligar_logs(),
        odom_tf, essencial(odom_tf, 'odom_tf_replay'),
        static_tf, essencial(static_tf, 'static_tf_replay'),
        odom2d, essencial(odom2d, 'odom2d'),
        cloud_leveler, essencial(cloud_leveler, 'cloud_leveler'),
        slam,
        occupancy, loop_monitor,
        tf_record, essencial(tf_record, 'gravacao de /tf (v2_tf)'),
        pronto,
        depois_de(pronto, [LogInfo(msg='=== tocando o bag; a troca acontece sozinha depois da volta 3 ==='),
                           play], exigir_ok=True),
        depois_de(play, [LogInfo(msg='=== bag terminou: consulta final da trajetoria 0 ==='), fim]),
        depois_de(fim, [Shutdown(reason='replay terminou')]),
    ])
