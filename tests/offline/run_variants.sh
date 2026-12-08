#!/bin/bash
# uso: [IMU=imu.csv] run_variants.sh <data_dir> <tag> "nome1|linhas lua" "nome2|..."
DATA=$1; TAG=$2; shift 2
for v in "$@"; do
  name="${v%%|*}"; extra="${v#*|}"
  cfg=configs/v_${TAG}_${name}.lua
  sed '/^return options/d' configs/base.lua > $cfg
  echo -e "$extra" >> $cfg
  echo "return options" >> $cfg
  ./build/carto_offline configs $(basename $cfg) $DATA/odom.csv $DATA/clouds.bin out/${TAG}_${name} 0.45 0.55 odom ${IMU:-} > out/${TAG}_${name}.log 2>&1
  python3 eval.py out/${TAG}_${name} $DATA "$name"
done
