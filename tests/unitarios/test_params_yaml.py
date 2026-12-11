#!/usr/bin/env python3
"""test_params_yaml.py -- confere os YAML de parametros dos nos contra o codigo
(Fase 6, item 4).

Para cada YAML em config/ dos 3 pacotes:
(a) toda chave e um parametro declarado no no (um nome errado seria ignorado
    em silencio pelo ROS: o no seguiria com o padrao do codigo);
(b) o tipo e o mesmo do padrao no codigo (o Humble recusa 6 num parametro
    double e o no nao sobe; bool, int, double e string nao se misturam).
Os valores podem diferir do padrao do codigo: o YAML existe para isso (e o
sbg_mock.yaml traz a configuracao do carro, nao os padroes do driver). As
chaves planner.* do CarNode ficam com o test_planner_yaml.py.

O padrao de cada parametro sai do codigo-fonte por AST (sem ROS e sem importar
os nos): chamadas declare_parameter(nome, padrao) / p(nome, padrao), com o
padrao literal ou uma constante do modulo, e os dicionarios de parametros
(DRIVER_PARAMS, MOCK_PARAMS, defaults).

Uso:
    python3 -m pytest tests/unitarios/test_params_yaml.py -q
    python3 tests/unitarios/test_params_yaml.py
"""
import ast
import os
import sys

sys.dont_write_bytecode = True

import pytest
import yaml


def _raiz():
    """Raiz do mapping_cartographer: MAPPING_ROOT ou a pasta acima que tem .mapping_root."""
    if os.environ.get("MAPPING_ROOT"):
        return os.environ["MAPPING_ROOT"]
    d = os.path.dirname(os.path.abspath(__file__))
    while d != os.path.dirname(d):
        if os.path.exists(os.path.join(d, ".mapping_root")):
            return d
        d = os.path.dirname(d)
    raise RuntimeError("Raiz do mapping_cartographer nao encontrada: defina MAPPING_ROOT")


ROOT = _raiz()
AV = os.path.join(ROOT, "src", "pipeline", "autonomous_vehicle")
SIM = os.path.join(ROOT, "src", "simulacao")
SLAM = os.path.join(ROOT, "src", "slam")

# (yaml, no no YAML, codigo do no). Todo YAML em config/ tem que estar aqui
# (test_todo_yaml_tem_no).
CASOS = [
    (os.path.join(AV, "config", "planner_sim.yaml"), "CarNode",
     os.path.join(AV, "autonomous_vehicle", "carNode.py")),
    (os.path.join(AV, "config", "odom2d.yaml"), "odom2d",
     os.path.join(AV, "autonomous_vehicle", "odom2d.py")),
    (os.path.join(AV, "config", "cloud_leveler.yaml"), "cloud_leveler",
     os.path.join(AV, "autonomous_vehicle", "cloud_leveler.py")),
    (os.path.join(SLAM, "config", "troca_v2.yaml"), "troca_v2",
     os.path.join(SLAM, "mapping_slam", "troca_v2.py")),
    (os.path.join(SIM, "config", "sbg_mock.yaml"), "/**",
     os.path.join(SIM, "mapping_simulacao", "sbg_mock.py")),
    (os.path.join(SIM, "config", "fsds_bridge.yaml"), "fsdsNode",
     os.path.join(SIM, "mapping_simulacao", "main.py")),
]
DICTS = ("DRIVER_PARAMS", "MOCK_PARAMS", "defaults")


def declarados(arquivo):
    """{nome: padrao} dos parametros declarados no codigo do no."""
    arvore = ast.parse(open(arquivo).read(), arquivo)
    consts = {}
    for n in arvore.body:                      # constantes do modulo (NOME = literal)
        if isinstance(n, ast.Assign) and len(n.targets) == 1 and isinstance(n.targets[0], ast.Name):
            try:
                consts[n.targets[0].id] = ast.literal_eval(n.value)
            except ValueError:
                pass

    def valor(no):
        if isinstance(no, ast.Name) and no.id in consts:
            return consts[no.id]
        return ast.literal_eval(no)

    out = {}
    for n in ast.walk(arvore):
        if isinstance(n, ast.Call) and len(n.args) >= 2 and isinstance(n.args[0], ast.Constant) \
                and isinstance(n.args[0].value, str):
            f = n.func
            nome = f.attr if isinstance(f, ast.Attribute) else getattr(f, "id", None)
            if nome in ("declare_parameter", "p"):
                try:
                    out[n.args[0].value] = valor(n.args[1])
                except ValueError:
                    pass
        alvo = None
        if isinstance(n, ast.Assign) and len(n.targets) == 1 and isinstance(n.targets[0], ast.Name):
            alvo = n.targets[0].id
        if alvo in DICTS and isinstance(n.value, ast.Dict):
            out.update(ast.literal_eval(n.value))
    return out


def chaves_yaml(arquivo, no):
    """{nome.com.pontos: valor} de <no>.ros__parameters no YAML."""
    doc = yaml.safe_load(open(arquivo)) or {}
    params = ((doc.get(no) or {}).get("ros__parameters")) or {}
    out = {}

    def andar(d, prefixo):
        for k, v in d.items():
            if isinstance(v, dict):
                andar(v, prefixo + k + ".")
            else:
                out[prefixo + k] = v
    andar(params, "")
    return out


@pytest.mark.parametrize("yml,no,codigo", CASOS, ids=[os.path.basename(c[0]) for c in CASOS])
def test_chaves_declaradas_com_o_mesmo_tipo(yml, no, codigo):
    decl = declarados(codigo)
    assert decl, f"nenhum parametro achado em {codigo} (o AST do teste ficou velho?)"
    chaves = chaves_yaml(yml, no)
    assert chaves, f"{yml}: nada sob {no}.ros__parameters"
    erros = []
    for k, v in sorted(chaves.items()):
        if no == "CarNode" and k.startswith("planner."):
            continue                           # test_planner_yaml.py
        if k not in decl:
            erros.append(f"{k}: nao e declarado em {os.path.basename(codigo)}")
        elif type(v) is not type(decl[k]):
            erros.append(f"{k}: {v!r} ({type(v).__name__}) no YAML, mas o padrao no codigo e "
                         f"{decl[k]!r} ({type(decl[k]).__name__})")
    assert not erros, f"{os.path.basename(yml)}:\n  " + "\n  ".join(erros)


def test_todo_yaml_tem_no():
    """Um YAML novo em config/ sem caso aqui passaria sem conferencia."""
    conhecidos = {os.path.realpath(c[0]) for c in CASOS}
    soltos = []
    for pasta in (os.path.join(AV, "config"), os.path.join(SIM, "config"), os.path.join(SLAM, "config")):
        for f in os.listdir(pasta):
            caminho = os.path.realpath(os.path.join(pasta, f))
            if f.endswith(".yaml") and caminho not in conhecidos:
                soltos.append(caminho)
    assert not soltos, f"YAML sem caso no test_params_yaml.py: {soltos}"


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-q"]))
