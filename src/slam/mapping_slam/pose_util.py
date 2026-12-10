"""pose_util.py -- conta de poses 3D (posicao + quaternio [x, y, z, w]) do Cartographer.

Movido sem mudanca do fase_b_start.py (Fase 6, item 2): o troca_v2.py usa estas
funcoes e importava o fase_b_start inteiro, que puxa o rosbag2_interfaces (servicos
do player que nao existem no Foxy). Aqui so ha numpy, entao o troca_v2 roda no carro.
Nao confundir com o frames.py do autonomous_vehicle (convencao 2D carro <-> mundo).
"""
import numpy as np


def quat_mul(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return np.array([
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    ])


def quat_conj(q):
    x, y, z, w = q
    return np.array([-x, -y, -z, w])


def quat_rotate(q, v):
    x, y, z, w = q
    qv = np.array([x, y, z])
    t = 2.0 * np.cross(qv, v)
    return v + w * t + np.cross(qv, t)


def pose_inverse(pos, quat):
    qi = quat_conj(quat) / np.dot(quat, quat)
    return -quat_rotate(qi, pos), qi


def pose_compose(pos1, quat1, pos2, quat2):
    """retorna pose1 * pose2 (aplica pose2, depois pose1)."""
    return quat_rotate(quat1, pos2) + pos1, quat_mul(quat1, quat2)


def pose_msg_to_arrays(p):
    pos = np.array([p.position.x, p.position.y, p.position.z])
    quat = np.array([p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w])
    return pos, quat
