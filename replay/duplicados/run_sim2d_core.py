#!/usr/bin/env python3
"""run_sim2d_core.py -- roda o sim2d com o core.py do Pipeline (antigo) ou com o
core_novo.py desta pasta, sem tocar em Pipeline/ (nem .pyc).

Uso: python3 run_sim2d_core.py antigo|novo <argumentos do sim2d.py>
"""
import sys
sys.dont_write_bytecode = True

import importlib.util
import os
import runpy
import types

HERE = os.path.dirname(os.path.abspath(__file__))
PKG_DIR = os.path.expanduser('~/Mapping2026/Pipeline/src/autonomous_vehicle/autonomous_vehicle')
SIM2D = os.path.expanduser('~/Mapping2026/Tests/Tests/sim2d/sim2d.py')

which = sys.argv[1]
if which not in ('antigo', 'novo'):
    sys.exit("uso: run_sim2d_core.py antigo|novo <args do sim2d>")
pkg = types.ModuleType('autonomous_vehicle')
pkg.__path__ = [PKG_DIR]
sys.modules['autonomous_vehicle'] = pkg
core_file = os.path.join(PKG_DIR, 'core.py') if which == 'antigo' else os.path.join(HERE, 'core_novo.py')
spec = importlib.util.spec_from_file_location('autonomous_vehicle.core', core_file)
mod = importlib.util.module_from_spec(spec)
sys.modules['autonomous_vehicle.core'] = mod
spec.loader.exec_module(mod)
print(f"core: {core_file}", flush=True)
sys.argv = [SIM2D] + sys.argv[2:]
runpy.run_path(SIM2D, run_name='__main__')     # Pool com fork: os filhos herdam o core escolhido
