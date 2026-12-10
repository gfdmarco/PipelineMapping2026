"""launch_util.py -- ajudantes dos launch files do Mapeamento (Fase 6, item 3).

Usado pelo slam.launch.py (deste pacote) e pelo sim.launch.py e replay.launch.py
(mapping_simulacao).
Sem rclpy: so a biblioteca launch. Tudo aqui existe no Foxy (carro) e no Humble (PC),
conferido no contener ros:foxy em 10/12/2026.

  achar_raiz      -- raiz do mapping_cartographer (MAPPING_ROOT ou .mapping_root)
  preparar_run    -- pasta do run, runs/CURRENT, copias dos configs, variaveis de ambiente
  essencial       -- o processo terminou -> encerra o launch inteiro (Shutdown)
  depois_de       -- sobe entidades quando um processo termina, nunca durante o shutdown
  ligar_logs      -- <run>/<nome>.log -> log proprio do processo (nomes de antes da Fase 6)
"""
import datetime
import os
import shutil
import subprocess

import launch.logging
from launch.actions import (LogInfo, RegisterEventHandler, SetEnvironmentVariable,
                            SetLaunchConfiguration, Shutdown)
from launch.event_handlers import OnProcessExit, OnProcessStart


def achar_raiz(*inicios):
    """MAPPING_ROOT; senao, a 1a pasta com .mapping_root subindo a partir de cada
    inicio (passe o __file__ do launch: com --symlink-install ele aponta para o src/)
    e do diretorio atual. '' se nao achar (o preparar_run da o erro)."""
    if os.environ.get('MAPPING_ROOT'):
        return os.environ['MAPPING_ROOT']
    for inicio in inicios + (os.getcwd(),):
        d = os.path.realpath(inicio)
        while True:
            if os.path.exists(os.path.join(d, '.mapping_root')):
                return d
            pai = os.path.dirname(d)
            if pai == d:
                break
            d = pai
    return ''


def _git(raiz, *args):
    try:
        return subprocess.run(['git', '-C', raiz] + list(args), capture_output=True,
                              text=True, timeout=10).stdout
    except (OSError, subprocess.SubprocessError):
        return ''


def preparar_run(context, arquivos=(), prefixo=''):
    """Pasta do run e ambiente dos nos. Chame dentro de um OpaqueFunction.

    Le as configuracoes de launch 'mapping_root' e 'run_dir'. run_dir vazio ->
    cria <raiz>/runs/<prefixo><data_hora>. Grava <raiz>/runs/CURRENT (o rodar_lote.sh
    acha o run por ele), copia `arquivos` para o run (os configs que valem neste
    run) e define MAPPING_ROOT, MAPPING_RUN_DIR, MAPPING_COMMIT, MAPPING_DIRTY e
    PYTHONUNBUFFERED (sem ele, o print dos nos Python chega ao log em blocos).
    MAPPING_COMMIT/MAPPING_DIRTY que ja vierem do ambiente (rodar_simulacao.sh)
    sao mantidos."""
    lc = context.launch_configurations
    raiz = lc.get('mapping_root', '')
    if not raiz or not os.path.isdir(raiz):
        raise RuntimeError(
            "raiz do mapping_cartographer nao encontrada: passe mapping_root:=<raiz> "
            "ou defina MAPPING_ROOT (mapping_root='%s')" % raiz)
    raiz = os.path.realpath(raiz)
    run_dir = lc.get('run_dir', '')
    if not run_dir:
        run_dir = os.path.join(raiz, 'runs',
                               prefixo + datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
    os.makedirs(run_dir, exist_ok=True)
    run_dir = os.path.realpath(run_dir)
    with open(os.path.join(raiz, 'runs', 'CURRENT'), 'w') as f:
        f.write(run_dir + '\n')
    for a in arquivos:
        if not os.path.isfile(a):
            raise RuntimeError('arquivo de configuracao nao encontrado: %s' % a)
        shutil.copy(a, run_dir)

    commit = os.environ.get('MAPPING_COMMIT')
    dirty = os.environ.get('MAPPING_DIRTY')
    if commit is None:
        commit = _git(raiz, 'rev-parse', '--short', 'HEAD').strip() or 'desconhecido'
        if commit == 'desconhecido':
            dirty = ''
        else:
            dirty = '1' if _git(raiz, 'status', '--porcelain').strip() else '0'
    return [
        SetLaunchConfiguration('mapping_root', raiz),
        SetLaunchConfiguration('run_dir', run_dir),
        SetEnvironmentVariable('MAPPING_ROOT', raiz),
        SetEnvironmentVariable('MAPPING_RUN_DIR', run_dir),
        SetEnvironmentVariable('MAPPING_COMMIT', commit),
        SetEnvironmentVariable('MAPPING_DIRTY', dirty or ''),
        SetEnvironmentVariable('PYTHONUNBUFFERED', '1'),
        LogInfo(msg='=== RUN_DIR: %s | codigo: %s (alterado: %s) ===' % (run_dir, commit, dirty or '?')),
    ]


def essencial(acao, nome):
    """O processo `acao` terminou (por qualquer motivo) -> Shutdown do launch.
    Durante o shutdown nao faz nada: todos estao saindo."""
    def ao_sair(evento, context):
        if context.is_shutdown:
            return []
        return [LogInfo(msg='%s terminou (codigo %s): encerrando o launch' % (nome, evento.returncode)),
                Shutdown(reason='%s terminou' % nome)]
    return RegisterEventHandler(OnProcessExit(target_action=acao, on_exit=ao_sair))


def depois_de(acao, entidades, exigir_ok=False):
    """Sobe `entidades` quando `acao` terminar, a nao ser que o launch ja esteja
    encerrando: um processo iniciado depois do evento de shutdown nao recebe o
    SIGINT dele e ficaria orfao. exigir_ok: se `acao` sair com codigo != 0, encerra
    o launch (Shutdown) em vez de subir `entidades`."""
    entidades = list(entidades)

    def ao_sair(evento, context):
        if context.is_shutdown:
            return []
        if exigir_ok and evento.returncode != 0:
            nome = evento.action.process_details['name']
            return [LogInfo(msg='%s falhou (codigo %s): encerrando o launch' % (nome, evento.returncode)),
                    Shutdown(reason='%s falhou' % nome)]
        return entidades
    return RegisterEventHandler(OnProcessExit(target_action=acao, on_exit=ao_sair))


def ligar_logs():
    """A cada processo iniciado, cria <run_dir>/<nome>.log como symlink para o log
    proprio dele (output own_log/full: <log_dir>/<nome>-<N>.log, com cada linha
    prefixada por '[<nome>-<N>] '). <nome> e o `name` do ExecuteProcess ou o
    `exec_name` do Node. Mantem os nomes de antes (cartographer.log, troca_v2.log,
    carnode.log...). Nao sobrescreve um arquivo que ja exista no run."""
    def ao_iniciar(evento, context):
        nome = evento.action.process_details['name']
        run_dir = context.launch_configurations.get('run_dir', '')
        if not run_dir:
            return []
        alvo = os.path.join(launch.logging.launch_config.log_dir, nome + '.log')
        link = os.path.join(run_dir, nome.rsplit('-', 1)[0] + '.log')
        if not os.path.lexists(link):
            os.symlink(os.path.relpath(alvo, run_dir), link)
        return []
    return RegisterEventHandler(OnProcessStart(on_start=ao_iniciar))
