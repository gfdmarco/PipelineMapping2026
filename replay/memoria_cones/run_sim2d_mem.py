#!/usr/bin/env python3
"""run_sim2d_mem.py -- roda o sim2d com o core.py do Pipeline (antigo) ou com o
core.py + localMemory.py desta pasta (novo, local_memory_s padrao = 0), sem
tocar em Pipeline/ (nem .pyc).

Uso: python3 run_sim2d_mem.py antigo|novo <argumentos do sim2d.py>
"""
import sys
sys.dont_write_bytecode = True

import importlib
import os
import runpy
import types

HERE = os.path.dirname(os.path.abspath(__file__))
PKG_DIR = os.path.expanduser('~/Mapping2026/Pipeline/src/autonomous_vehicle/autonomous_vehicle')
SIM2D = os.path.expanduser('~/Mapping2026/Tests/Tests/sim2d/sim2d.py')

which = sys.argv[1]
if which not in ('antigo', 'novo'):
    sys.exit("uso: run_sim2d_mem.py antigo|novo <args do sim2d>")
pkg = types.ModuleType('autonomous_vehicle')
pkg.__path__ = [PKG_DIR] if which == 'antigo' else [HERE, PKG_DIR]
sys.modules['autonomous_vehicle'] = pkg
core = importlib.import_module('autonomous_vehicle.core')
print(f"core: {core.__file__}", flush=True)
sys.argv = [SIM2D] + sys.argv[2:]
runpy.run_path(SIM2D, run_name='__main__')     # Pool com fork: os filhos herdam o core escolhido
