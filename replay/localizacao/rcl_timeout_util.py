"""rcl_timeout_util.py -- esperas de servico/condicao com timeout e erro claro,
compartilhado por lap3_cutover.py e fase_b_start.py (A10 v1)."""
import time

import rclpy


class TimeoutError_(RuntimeError):
    pass


def wait_service(node, client, name, timeout_s):
    if not client.wait_for_service(timeout_sec=timeout_s):
        raise TimeoutError_(f"servico {name} nao apareceu em {timeout_s:.0f} s")


def call_service(node, client, name, request, timeout_s):
    wait_service(node, client, name, timeout_s)
    future = client.call_async(request)
    deadline = time.monotonic() + timeout_s
    while rclpy.ok() and not future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not future.done():
        raise TimeoutError_(f"chamada a {name} nao respondeu em {timeout_s:.0f} s")
    exc = future.exception()
    if exc is not None:
        raise TimeoutError_(f"chamada a {name} falhou: {exc}")
    return future.result()


def wait_condition(node, predicate, description, timeout_s):
    """Gira rclpy.spin_once ate predicate() virar True, ou estoura o timeout."""
    deadline = time.monotonic() + timeout_s
    while rclpy.ok() and not predicate() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not predicate():
        raise TimeoutError_(f"{description} nao aconteceu em {timeout_s:.0f} s")
