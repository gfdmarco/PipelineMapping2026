"""svc_util_mt.py -- esperas com timeout e erro claro para o troca_v2.py (A10 v2).

Mesma semantica do ../localizacao/rcl_timeout_util.py (v1), mas para uso de
uma thread COMUM enquanto um MultiThreadedExecutor gira o no em outra thread.
O rcl_timeout_util da v1 chama rclpy.spin_once(node), o que daria conflito com
o executor (o no ja esta sendo girado). Aqui ninguem chama spin: a resposta do
servico e processada pelo executor (cliente num ReentrantCallbackGroup) e a
thread que chamou so espera o future com prazo medido em time.monotonic().
"""
import threading
import time


class StepError(RuntimeError):
    """Falha de um passo da troca, com mensagem dizendo qual passo."""


def _wait_future(future, timeout_s):
    done = threading.Event()
    future.add_done_callback(lambda _f: done.set())
    return done.wait(timeout_s)


def _drop(client, future):
    future.cancel()
    try:
        client.remove_pending_request(future)
    except Exception:  # noqa: BLE001 -- nao existe em toda versao; so limpeza
        pass


def call(client, name, request, timeout_s):
    """Espera o servico aparecer (ate timeout_s) e a resposta (ate timeout_s).

    wait_for_service so prova que ALGUM servidor esta no grafo DDS (pode ser
    um processo morto cujo lease ainda nao expirou) -- quem precisa provar que
    o no novo esta no ar usa call_once em laco (ver troca_v2.py)."""
    if not client.wait_for_service(timeout_sec=timeout_s):
        raise StepError(f"servico {name} nao apareceu em {timeout_s:.0f} s")
    future = client.call_async(request)
    if not _wait_future(future, timeout_s):
        _drop(client, future)
        raise StepError(f"chamada a {name} nao respondeu em {timeout_s:.0f} s")
    exc = future.exception()
    if exc is not None:
        raise StepError(f"chamada a {name} falhou: {exc}")
    return future.result()


def call_once(client, request, timeout_s):
    """Uma requisicao NOVA, sem wait_for_service; devolve None se nao vier
    resposta em timeout_s (para repetir em laco)."""
    future = client.call_async(request)
    if not _wait_future(future, timeout_s):
        _drop(client, future)
        return None
    if future.exception() is not None:
        return None
    return future.result()


def wait_until(predicate, description, timeout_s, period_s=0.01):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(period_s)
    if not predicate():
        raise StepError(f"{description} nao aconteceu em {timeout_s:.0f} s")
