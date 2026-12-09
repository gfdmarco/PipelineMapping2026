"""Resumo por volta a partir do referee do FSDS: cones derrubados e tempo de cada volta.

Logica pura (sem FSDS, sem ROS), testada em tests/unitarios/test_lap_summary.py.
O bridge (main.py) chama update() a cada leitura do referee e grava cada evento
devolvido como "lap_summary". O sim2d grava o MESMO evento (fonte="sim2d").

Evento: lap (1, 2, ...), lap_time (s), doo_lap (cones derrubados nesta volta),
doo_total (acumulado no run), fonte; ambiguo=True quando a volta fechou junto
com outra entre duas leituras (ver update).

A volta incompleta no fim do run nao gera lap_summary: o run_end grava o doo
final e doo_apos_ultima_volta (ver apos_ultima_volta), para a soma fechar.

Limitacao: o referee so diz o doo ACUMULADO no instante da leitura (10 Hz no
bridge, GT_FREQUENCY). Um cone derrubado perto da linha de chegada pode cair na
volta vizinha.
"""


class LapSummarizer:
    def __init__(self, fonte="fsds_referee"):
        self.fonte = fonte
        self.n_laps = 0         # voltas ja resumidas
        self.doo_prev = 0       # doo acumulado no fim da ultima volta resumida

    def update(self, doo, lap_times):
        """doo: cones derrubados acumulados no run; lap_times: tempo de cada volta
        completada (lista do referee). Devolve a lista de eventos novos (dicts).

        Lista que nao cresce: nada. Duas ou mais voltas novas na mesma leitura: todos
        os cones vao para a primeira e as seguintes saem com doo_lap 0; TODAS saem com
        ambiguo=True (nao da para saber em qual delas cada cone caiu, entao nenhuma
        das contagens e confiavel).
        """
        lap_times = list(lap_times or [])
        doo = int(doo)
        if len(lap_times) <= self.n_laps:
            return []
        eventos = []
        ambiguo = len(lap_times) - self.n_laps > 1
        for i in range(self.n_laps, len(lap_times)):
            primeira = i == self.n_laps
            ev = {"lap": i + 1, "lap_time": float(lap_times[i]),
                  "doo_lap": doo - self.doo_prev if primeira else 0,
                  "doo_total": doo, "fonte": self.fonte}
            if ambiguo:
                ev["ambiguo"] = True
            eventos.append(ev)
        self.n_laps = len(lap_times)
        self.doo_prev = doo
        return eventos

    def apos_ultima_volta(self, doo):
        """Cones derrubados depois da ultima volta resumida (a volta incompleta no
        fim do run): soma dos doo_lap + isto = doo final."""
        return int(doo) - self.doo_prev
