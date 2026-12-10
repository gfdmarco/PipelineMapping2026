"""Opcoes do tests/rodar_simulacao.sh que saem com erro ANTES de subir qualquer coisa
(sem ROS, sem FSDS).

Uso: python3 -m pytest tests/unitarios/test_rodar_simulacao_opcoes.py -q
"""
import subprocess
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[1] / "rodar_simulacao.sh"


def test_localizacao_nao_existe_mais():
    # Fase 6: a troca para localizacao pura e o padrao. A opcao antiga nao pode ser
    # ignorada em silencio: quem passa precisa saber que o comportamento mudou
    r = subprocess.run(["bash", str(SCRIPT), "--localizacao"], capture_output=True,
                       text=True, timeout=30)
    assert r.returncode == 1
    assert "--localizacao nao existe mais" in r.stdout and "padrao" in r.stdout
