-- COPIA (07/12) do lua de mapeamento src/slam/config/fsds_cartographer.lua
-- (md5 b104eecdd71fbedfd15c36d6b6d9470a, o mesmo arquivado nos runs v2_* de 07/12),
-- com UMA mudanca: fast_correlative_scan_matcher.linear_search_window 7 -> 2.5 m (ver abaixo).
-- Lua de mapeamento de TODO run ao vivo desde a Fase 6 (tests/rodar_simulacao.sh, voltas 1-3,
-- antes da troca para localizacao pura). Replay: ./rodar_replay_localizacao.sh --modo b --lua fsds_cartographer_janela25.lua <bag>
include "map_builder.lua"
include "trajectory_builder.lua"

-- Frames: map (Cartographer) -> odom (INS: sbg_mock no FSDS, sbg_device no
--         carro; odometria = /imu/odometry, TF odom->base_link do driver)
--         -> base_link (pawn center do FSDS, NO CHAO) -> lidar_link
--         (TF estatica do rodar_simulacao.sh: x=0.45, z=0.55, igual ao Lidar1 do settings.json)
--         base_link -> imu_link (identidade): o child_frame_id do
--         /imu/odometry e o frame da IMU, e o Cartographer precisa dessa TF.
options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "base_link",
  published_frame = "odom",
  odom_frame = "odom",
  provide_odom_frame = false,
  publish_frame_projected_to_2d = true,
  use_odometry = true,
  use_nav_sat = false,
  -- Landmarks DESLIGADOS: o id era o indice do cone no frame ("azul_0"),
  -- entao cones diferentes viravam o mesmo landmark -> restricoes erradas
  -- no grafo. Religar so com ID persistente por cone.
  use_landmarks = false,
  num_laser_scans = 0,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 1,
  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true

TRAJECTORY_BUILDER_2D.min_range = 0.5
TRAJECTORY_BUILDER_2D.max_range = 35.0
-- IMU DESLIGADA: a do FSDS mistura convencoes de eixo (acc z invertido,
-- outros certos) e, com um sinal errado, a previsao de movimento achava que o
-- carro capotava nas curvas (pose saltando 100 m). Em 2D ela e opcional: a
-- odometria da o movimento. Religar no carro real depois de conferir a SBG.
-- (23/10: a IMU agora vem do sbg_mock em /imu/data, ENU/FLU como o Ellipse;
-- o motivo que segue valendo e o de 17/10: o 2D estima a gravidade pelo
-- acelerometro e a aceleracao lateral nas curvas inclina essa estimativa.)
TRAJECTORY_BUILDER_2D.use_imu_data = false
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true

-- Ajustes para "so cones" (Lidar1 do FSDS: 4 feixes, ~15-40 pontos de cone
--   (settings.json atual: 32 feixes, +-15 graus, conferido no bag de 08/12/2026)
-- por scan). Escolhidos rodando a BIBLIOTECA do Cartographer offline com a
-- geometria real da pista/LiDAR, arfagem, ruido, deriva de odometria e
-- atraso de horario (tests/offline/). Com os valores padrao (janela de 20
-- graus, grade de 5 cm) o casamento de scans escolhe rotacoes erradas
-- quando o horario da nuvem atrasa; com estes, o erro do mapa (alinhado)
-- ficou em 0.2-0.3 m em todos os cenarios, contra 0.4 m da odometria crua.
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(5.)
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution = 0.1
-- Submapas curtos (30 scans = ~3 s) e celulas que "acendem" mais rapido com
-- poucos pontos de cone. Testado offline no bag REAL de 10/10 (volta_gt):
-- mapa final (apos loop closure) 3.3 m -> 0.14 m com odometria perfeita e
-- 1.9 m -> 0.43 m com deriva. Submapa longo (90) fica torto por dentro e o
-- loop closure nao consegue desentortar.
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 30
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.hit_probability = 0.65
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.miss_probability = 0.47

-- Filtro de altura, em tracking_frame (base_link, chao em z = 0).
-- O cloud_leveler (autonomous_vehicle) NIVELA a nuvem pelo plano do chao antes
-- daqui (no FSDS e no carro; /mapping/points_level): sem isso a
-- arfagem do carro jogava o chao a ~19 m para dentro desta faixa.
-- ANTES: min_z = 0.15 com TF do LiDAR em z = 0 -> todos os pontos (cones
-- ficam entre -0.55 e -0.22 no frame do LiDAR) eram descartados e o
-- Cartographer nao recebia NADA. Cones do FSDS tem 0.325 m.
TRAJECTORY_BUILDER_2D.min_z = 0.05
TRAJECTORY_BUILDER_2D.max_z = 0.6

POSE_GRAPH.constraint_builder.min_score = 0.80
-- TESTE A10 v2 (07/12): janela da busca local dos fechamentos 7 m (padrao) -> 2.5 m.
-- Nos 4 runs v2 de 07/12, 11-15% dos vinculos entre trajetorias discordavam da pose
-- em ~3.5-4.7 m ou ~7.3-8.7 m (1 e 2 espacamentos de cone: casamento deslocado);
-- o maior fechamento correto nas voltas 1-3 corrigiu 0.97 m. Risco: uma pose
-- inicial com erro > 2.5 m deixa de ser corrigida pela busca local.
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 2.5

-- Confianca odometria x scans (06/11): algoritmo genetico no replay offline das
-- pistas A/B/C (runs 20261106_152737/153358/153930) + run 145750 fora do ajuste.
-- Erro LATERAL da pose ao vivo (p95): A 1.11 -> 0.43, B 2.82 -> 0.67,
-- C 0.58 -> 0.50, 145750 0.84 -> 0.69 m; mapa final igual (0.10-0.17 m).
-- Valores sensiveis: arredondados pioram. O ganho principal e confiar muito
-- mais na rotacao da INS no grafo (odometry_rotation_weight).
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 8.3
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 78
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 0.022
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 0.078
POSE_GRAPH.optimization_problem.odometry_translation_weight = 1.35e4
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 7.2e6
POSE_GRAPH.constraint_builder.log_matches = true   -- loga cada loop closure aceito
POSE_GRAPH.optimize_every_n_nodes = 40
POSE_GRAPH.optimization_problem.local_slam_pose_translation_weight = 1e5
POSE_GRAPH.optimization_problem.local_slam_pose_rotation_weight = 1e5
POSE_GRAPH.log_residual_histograms = true

return options
