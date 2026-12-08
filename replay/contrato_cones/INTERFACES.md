# Interface Percepção → Mapeamento: cones

Contrato decidido na ata de 12/11. Implementado no CarNode pela Etapa 5
(`contrato_cones.patch`, ainda não aplicado no Pipeline).

## Contrato

| item | valor |
|---|---|
| tipo | `geometry_msgs/PoseArray` |
| tópico | `/lidar_node/final_array` (no CarNode: `cones_topic:=/lidar_node/final_array`; o padrão `/lidar_node/cones` é o do FSDS) |
| `header.frame_id` | `base_link` |
| `header.stamp` | instante da **captura** do sensor, não o do envio |
| `poses[i].position.x` | frente (m) |
| `poses[i].position.y` | **esquerda** (m), REP-103 |
| `poses[i].position.z` | cor: `0` azul, `1` amarelo, `2` laranja grande |
| `poses[i].orientation` | ignorada |
| sem cones | publica a mensagem com `poses` **vazio** (não deixa de publicar) |
| QoS | `qos_profile_sensor_data`: BEST_EFFORT, VOLATILE, KEEP_LAST |
| frequência | 10 Hz |

O código `3` (laranja pequeno) é aceito só porque o FSDS o usa; a Percepção não precisa
publicá-lo.

## Como o CarNode trata a entrada

- Assina com `qos_profile_sensor_data`. Uma assinatura BEST_EFFORT recebe tanto o publicador
  best_effort da Percepção quanto o reliable do bridge do FSDS.
- Cone com NaN ou ±inf em x, y ou z: **descartado** antes de qualquer arredondamento.
- Cor = `z` arredondado ao inteiro mais próximo. O cone é **descartado** se a cor sair de
  {0, 1, 2, 3} ou se `z` estiver a mais de 0,1 de um inteiro (|z − rint(z)| > 0,1). Assim,
  z = 0,98 vira amarelo, mas 0,49 e 2,9 são descartados. Motivo: se a Percepção publicar no
  eixo óptico, z é uma distância, e 2,9 m viraria laranja. A regra só pega parte desses
  casos: uma distância como 2,05 m ainda passaria como laranja. A proteção de verdade é o
  contrato. Os descartes (não finito e cor) são contados na telemetria.
- Mensagem vazia (ou com todos os cones descartados) conta como "não há cones" e mantém o
  watchdog vivo (o carro não freia por falta de percepção).
- `stamp` = 0: usa a hora de chegada e registra `cones_no_stamp` (modo degradado).
- `frame_id` diferente de `base_link`: converte pela TF no horário do carimbo, aplicando só
  yaw e translação em x/y.

### Telemetria (`carNode.jsonl`, evento `cones_contrato`, a cada 5 s e no fim do run com `final: true`)

`n_msgs`, `n_vazias`, `n_nao_finito`, `n_cor_invalida` (da janela) e `total_nao_finito`,
`total_cor_invalida` (do run). Também a idade = chegada − carimbo: `idade_med_s`,
`idade_max_s`, `idade_min_s`, `n_idade_neg`, `n_idade_gt_0_5`.
Como ler a idade:
- **Esperada:** o tempo de processamento da Percepção (captura → publicação) mais o
  transporte. No FSDS (bag 20261208_142237), a mediana é 0,135 s e o máximo 0,257 s, sem
  nenhum descarte.
- **Acima de 0,5 s** (aviso no log): atraso no pipeline ou relógios Jetson/PC fora de
  sincronia. O atraso pode ser do próprio CarNode: a "chegada" é lida quando o callback
  roda, não quando o DDS entrega. O callback divide o grupo padrão do executor com o
  controle do TRACK (20 Hz), o watchdog e as publicações, e o `process()` disputa o lock
  com o reproject. Se o executor estiver ocupado (na Jetson, por exemplo), a idade cresce
  sem nada errado na Percepção. Antes de culpar a Percepção, veja se há `cones_stale` ou
  reprojects longos (`map_reprojected.duracao_ms`) no mesmo horário.
- **Negativa** (aviso no log): carimbo no futuro, quase sempre relógios fora de sincronia.
- **Perto de 0:** sinal de que o carimbo é o do **envio**, não o da captura, porque só sobra
  o transporte. **Esse caso não gera aviso no log**: é preciso olhar `idade_med_s` no
  `cones_contrato` e compará-la com o tempo de processamento da Percepção.

## Obsoleto

**`std_msgs/Float32MultiArray` (`cones_msg:=array`)**: triplas achatadas
`[lateral (+DIREITA), frente, classe]`, sem carimbo. **Obsoleto, a remover na Etapa 6.**
Continua aceito até lá, sem mudança (inclusive a assinatura reliable). Hoje o
`/lidar_node/final_array` da Jetson ainda publica nesse formato: a troca de tipo no mesmo
nome de tópico tem que ser feita junto com a Percepção.

## A confirmar com a Percepção (perguntado em 08/12)

1. **Origem das posições**: os x, y saem medidos a partir do `base_link` ou a partir do
   sensor (LiDAR/ZED)? Se for do sensor, o `frame_id` tem que ser o do sensor (e a TF
   `base_link → sensor` tem que existir), ou a Percepção soma o offset antes de publicar.
2. **`blue_class_id`**: qual código o detector da Percepção usa para azul. O contrato exige
   `0` azul e `1` amarelo; se o modelo usar outra ordem, o mapeamento é feito na Percepção.

## Validação (FSDS, depois de aplicar o patch)

Rodar `run.sh` e conferir:
- mapa da volta 5 com até 2 duplicados e RMSE de até 0,20 m
  (`Tests/Tests/replay/duplicados/refaz_mapa.py --snapshot 5 --live <run>`);
- `total_nao_finito` = `total_cor_invalida` = 0 no último `cones_contrato`;
- nenhum aviso de idade no `carnode.log`.

Testes offline desta pasta: `test_contrato_offline.py --alvo orig|novo`, `regressao_bag.py`.
Foxy e Humble: só usa `rclpy.qos.qos_profile_sensor_data`, `Time.from_msg` e `logger.warning`,
que existem nas duas. Testado só no Humble.
