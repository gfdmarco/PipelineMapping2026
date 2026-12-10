# Testes T0 a T4

Definições e critérios dos testes T0 a T4. Eles foram criados para validar a migração (Etapa 6, Fase 5) e continuam valendo: **cada item da Fase 6 pede o T2 e um run ao vivo**, e uma mudança de comportamento precisa de validação no FSDS, no replay ou nos dois (`CLAUDE.md`).

Origem: `PLANO_MIGRACAO.md`, seção "Fase 5: testes". Esse arquivo é local e fica fora do git, no `.gitignore`. Esta cópia já está atualizada para a localização pura como padrão (Fase 6, item 1): a opção `--localizacao` não existe mais, e todo run ao vivo troca sozinho para localização pura depois da volta 3.

Os termos (err_map, modo b, Fase B, RMSE...) estão no [glossário](GLOSSARIO.md).

## Antes

Os runs de referência precisam estar em `runs/`:
- `20261107_145701`
- `20261122_100543`
- `20261207_222014`
- `fase_b_20261107_145701_20261122_014626`
- `v2_b_20261107_145701_20261207_231539_fsds_cartographer_janela25`

Como baixar: [`tests/README.md`](../tests/README.md), seção "Runs para debug".

Os comandos abaixo partem da raiz do `mapping_cartographer`.

## T0: pastas antigas desligadas

Vale durante **todos** os testes, num terminal novo:

```bash
mv ~/Mapping2026 ~/Mapping2026_DESLIGADO
mv ~/Formula-Student-Driverless-Simulator ~/FSDS_DESLIGADO
mv ~/16_01 ~/16_01_DESLIGADO
```

No fim, desfaça com os `mv` ao contrário. Se algo quebrar com "arquivo não encontrado", o teste cumpriu o papel dele.

## T1: sem simulador

```bash
source /opt/ros/humble/setup.bash
cd src/pipeline/autonomous_vehicle && python3 -m pytest test/test_conventions.py -q
```

**Passa se:** 9 passed, e os testes de `tests/unitarios/` rodam contra o código real. Os comandos deles estão no [`tests/README.md`](../tests/README.md), seção "Testes sem simulador".

## T2: replay

```bash
cd tests
./rodar_replay_localizacao.sh --modo b --lua fsds_cartographer_janela25.lua ../runs/20261107_145701/bag
python3 replay/compare_v2.py ../runs/<run_novo> ../runs/fase_b_20261107_145701_20261122_014626 ../runs/20261107_145701/bag
python3 replay/compare_runs.py ../runs/v2_b_20261107_145701_20261207_231539_fsds_cartographer_janela25 ../runs/<run_novo>
```

O `<run_novo>` é a pasta `v2_b_20261107_145701_<data_hora>_fsds_cartographer_janela25` que o replay acabou de criar.

Variante pelo launch (Fase 6), com o workspace compilado: troque a primeira linha por `ros2 launch mapping_simulacao replay.launch.py bag:=../runs/20261107_145701/bag` (depois de `source ../install/setup.bash`). O run sai com o mesmo nome e as comparações são as mesmas. Confira também que o log do launch não tem `ERRO` (troca ou consulta final faltando).

**Passa se:** nenhuma volta de 4 a 17 piora mais de 0,5 m na mediana, nas duas comparações. Esse é o ruído entre replays iguais. Se uma volta falhar, repita uma vez antes de concluir.

O replay não sobe o CarNode nem o `rodar_simulacao.sh`. Ele só roda o Cartographer, o `troca_v2.py`, o `odom2d` e o `cloud_leveler`. Por isso, uma mudança só no CarNode ou nos scripts ao vivo passa no T2 por construção, e quem a valida é o T3.

## T3: ao vivo, 5 voltas cada

| Run | Pista | Comando (de `tests/`) |
|---|---|---|
| 1 | TrainingMap | `./rodar_simulacao.sh` |
| 2 | CompetitionMap1 | `./rodar_simulacao.sh` |

Abra o FSDS na pista e espere ela carregar antes de cada run. Para registrar o nome do mapa no `run_start`, acrescente `--mapa <nome>` (nomes válidos no `tests/README.md`). Deixe completar 5 voltas e encerre fechando a janela do map_viewer. O workspace precisa estar compilado (`colcon build --symlink-install` na raiz; ver `tests/README.md`).

**Passa se, nos dois:**
- completa as 5 voltas e entra em TRACK;
- a troca para localização pura acontece sozinha depois da volta 3, sem `V2_ERROR` nem `V2_ABORTADA` na pasta do run;
- mapa final com 0 duplicados e RMSE de até 0,17 m (`python3 replay/refaz_mapa.py --snapshot 5 --live <run>`);
- até 14 cones derrubados (os runs de 08/12 com todas as voltas ficaram entre 4 e 14);
- o bag abre com `ros2 bag info`;
- `FINAL_DONE` na pasta do run (a consulta final da trajetória 0 rodou no encerramento);
- depois de encerrar, isto não mostra nada:
  ```bash
  pgrep -af "ros2 launch|cartographer_node|lib/autonomous_vehicle|lib/mapping_simulacao|lib/mapping_slam|monitores/|static_transform|ros2 bag record"
  ```

Os números de referência (faixa de cones derrubados e RMSE) vêm dos runs de 08/12, todos com a troca para localização pura, o mesmo comportamento padrão de hoje.

## T4: Arthur

Ele clona os dois repositórios, instala e roda a simulação e um replay **sem perguntar nada**. Cada pergunta vira uma linha no README. Não trava a Etapa 4, mas faça antes de 11/01.
