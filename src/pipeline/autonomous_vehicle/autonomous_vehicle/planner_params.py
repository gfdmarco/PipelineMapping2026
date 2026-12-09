"""Parametros ajustaveis do planejador global (GlobalPlanner).

Objeto Python puro (sem ROS): o CarNode, o sim2d e os testes offline montam o
PlannerParams cada um do seu jeito e o entregam ao GlobalPlanner. Os padroes
abaixo sao os valores em uso; o globalPlanning.py reexporta cada um com o nome
antigo em maiusculas (SAFETY_MARGIN, ...) para quem ainda le as constantes do
modulo. Este arquivo nao importa nada do pacote (sem import circular).

Ficam FORA daqui (constantes do globalPlanning.py): CAR_HALF_WIDTH, a montagem
do laco (BRIDGE_*, MAX_CHAIN_STEP, ...), SMOOTH_ITERATIONS, SMOOTH_ALPHA e
RESAMPLE_STEP.

Imutavel (frozen): o mesmo objeto e lido pelo Mission e pelo build_planner
do CarNode (thread do cg_slam, sem lock). Para mudar um valor, crie um novo
com dataclasses.replace(p, campo=valor) e troque a referencia sob o lock.
"""
import math
from dataclasses import dataclass, fields


@dataclass(frozen=True)
class PlannerParams:
    # Folga
    safety_margin: float = 0.9         # m   -> distancia minima ate o cone alem do carro
                                       #        (0.5 ate 17/10, depois 0.7)
    min_traj_clearance: float = 0.9    # m   -> trajetoria com ponto mais perto que isso de um
                                       #        cone e rejeitada (o Mission mantem a anterior
                                       #        e tenta de novo)
    min_smooth_corridor: float = 0.4   # m   -> mesmo com agressividade 0 a linha pode se mover
                                       #        ate isso: tira o ziguezague da corrente de
                                       #        midpoints sem buscar a linha de corrida

    # Perfil de velocidade
    max_lat_acc: float = 6.0           # m/s^2 -> aceleracao lateral maxima admitida
    max_lon_acc: float = 4.0           # m/s^2 -> aceleracao para frente
    max_lon_dec: float = 6.0           # m/s^2 -> frenagem
    min_speed: float = 4.5             # m/s
    max_speed: float = 12.0            # m/s   -> teto com agressividade maxima

    # Progressao por volta: comeca conservador e libera a cada volta completada.
    # aggressiveness 0 = linha central e min_speed; 1 = linha otimizada e max_speed
    aggressiveness_per_lap: float = 0.25

    def __post_init__(self):
        """Recusa valores incoerentes (ValueError): com o YAML, um erro de digitacao
        derruba o no na subida em vez de gerar trajetoria/velocidade estranha."""
        erros = []
        for f in fields(self):
            v = getattr(self, f.name)
            if not math.isfinite(v) or v < 0:
                erros.append(f"{f.name}={v} (tem que ser finito e >= 0)")
        # zero aqui zera o perfil de velocidade inteiro (v = sqrt(acc/kappa)) e o
        # carro para no TRACK sem erro nenhum
        for nome in ("max_lat_acc", "max_lon_acc", "max_lon_dec", "max_speed"):
            if getattr(self, nome) == 0:
                erros.append(f"{nome}=0 (tem que ser > 0)")
        if self.min_speed > self.max_speed:
            erros.append(f"min_speed={self.min_speed} > max_speed={self.max_speed}")
        if not 0.0 < self.aggressiveness_per_lap <= 1.0:
            erros.append(f"aggressiveness_per_lap={self.aggressiveness_per_lap} fora de (0, 1]")
        if erros:
            raise ValueError("PlannerParams incoerente: " + "; ".join(erros))
