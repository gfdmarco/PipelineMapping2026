"""esperas.py -- passos de orquestracao dos launch files (Fase 6, item 3).

esperar_topico: espera a 1a mensagem de um topico, com prazo. No sim.launch.py,
    o Cartographer so sobe depois da 1a /imu/odometry (INS alinhada; sem isso a
    trajetoria comecava so com LiDAR, run 20261023_105905). Substitui o
    `ros2 topic echo --once`, que nao existe no Foxy. Assina com
    qos_profile_sensor_data (best_effort): recebe de publicador reliable
    (sbg_mock) e best_effort. No prazo, avisa e sai 0, como o script fazia:
    o Cartographer sobe mesmo assim.

        esperar_topico --topico /imu/odometry --tipo nav_msgs/msg/Odometry --timeout 60

fim_troca: encerramento ordenado da A10 v2. Se a troca para localizacao pura
    aconteceu (V2_SWITCH_DONE), cria BAG_ENDED e espera o troca_v2 escrever
    FINAL_DONE (consulta final da trajetoria 0). Tem de rodar ANTES do SIGINT no
    Cartographer e no troca_v2. Usado pelo sim.launch.py (ao fechar o viewer) e
    pelo tests/rodar_simulacao.sh (cleanup). Sem ROS.

        fim_troca <run_dir> [--timeout 5]
"""
import argparse
import os
import sys
import time


def esperar_topico(argv=None):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.utilities import remove_ros_args
    from rosidl_runtime_py.utilities import get_message

    argv = sys.argv if argv is None else argv
    ap = argparse.ArgumentParser(prog='esperar_topico')
    ap.add_argument('--topico', required=True)
    ap.add_argument('--tipo', required=True, help='ex.: nav_msgs/msg/Odometry')
    ap.add_argument('--timeout', type=float, default=60.0, help='s; <= 0 = sem prazo')
    a = ap.parse_args(remove_ros_args(args=argv)[1:])

    rclpy.init(args=argv)
    node = rclpy.create_node('esperar_topico')
    recebeu = []
    node.create_subscription(get_message(a.tipo), a.topico,
                             lambda _msg: recebeu.append(True), qos_profile_sensor_data)
    print('esperando %s (%s, ate %.0f s)' % (a.topico, a.tipo, a.timeout), flush=True)
    t0 = time.monotonic()
    try:
        while not recebeu and (a.timeout <= 0 or time.monotonic() - t0 < a.timeout):
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        return 130
    except Exception:  # noqa: BLE001
        # SIGINT no Humble: ExternalShutdownException (classe que o Foxy nao tem)
        if rclpy.ok():
            raise
        return 130
    finally:
        try:
            node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        rclpy.try_shutdown()
    if recebeu:
        print('%s chegou em %.1f s' % (a.topico, time.monotonic() - t0), flush=True)
    else:
        print('AVISO: %s nao apareceu em %.0f s; seguindo mesmo assim' % (a.topico, a.timeout),
              flush=True)
    return 0


def fim_troca(argv=None):
    argv = sys.argv if argv is None else argv
    ap = argparse.ArgumentParser(prog='fim_troca')
    ap.add_argument('run_dir')
    ap.add_argument('--timeout', type=float, default=5.0, help='s esperando o FINAL_DONE')
    a = ap.parse_args(argv[1:])

    def tem(nome):
        return os.path.exists(os.path.join(a.run_dir, nome))

    if not tem('V2_SWITCH_DONE') or tem('FINAL_DONE'):
        return 0       # sem troca, nada a consultar; ou a consulta final ja foi feita
    open(os.path.join(a.run_dir, 'BAG_ENDED'), 'a').close()
    fim = time.monotonic() + a.timeout
    while not tem('FINAL_DONE') and time.monotonic() < fim:
        time.sleep(0.2)
    if tem('FINAL_DONE'):
        print('consulta final da trajetoria 0 registrada', flush=True)
    else:
        print('(consulta final da trajetoria 0 nao terminou em %.0f s)' % a.timeout, flush=True)
    return 0


def main_esperar_topico():
    sys.exit(esperar_topico())


def main_fim_troca():
    sys.exit(fim_troca())
