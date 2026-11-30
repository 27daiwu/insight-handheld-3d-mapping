#!/bin/bash
# SIGABRT investigation: reproduction in a sandbox (ROS_DOMAIN_ID=77, localhost only; NEVER domain 9 / the real camera).
# Usage: bash repro.sh [sink|inject|matrix|all]     Needs: ROS 2 Humble, gcc. Scratch data: /tmp/sigabrt_lab/
H=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); source $H/env.sh || exit 99
mkdir -p $LAB; what=${1:-all}
if [ $what = sink ] || [ $what = all ]; then
  echo "### 1. sink-only: rosbag2_py writer + one empty payload"; python3 $H/min_sink_repro.py $LAB/min_sink
fi
if [ $what != sink ]; then
  gcc -shared -fPIC -O2 $H/inject_null_take.c -o $LAB/inject_null_take.so -L/opt/ros/humble/lib -Wl,-rpath,/opt/ros/humble/lib -lrcl -ldl \
      $(for p in rcl rmw rcutils rosidl_runtime_c rcl_yaml_param_parser rosidl_typesupport_interface rcl_logging_interface; do echo -I/opt/ros/humble/include/$p; done) || exit 1
  python3 $CAP/sim/sim_fw215.py --small > $LAB/sim.log 2>&1 & SIM=$!; sleep 6      # realistic background load, domain 77
  echo "### 2. production command + injected zero-length sample #29 (LD_PRELOAD on rcl_take_serialized_message)"
  d=$LAB/inject_repro; rm -rf $d; mkdir -p $d
  LD_PRELOAD=$LAB/inject_null_take.so SHIM_AT_TAKE=29 timeout -s INT 8 ros2 bag record -o $d/bag -s sqlite3 -b 2147483648 \
      --max-cache-size 268435456 --include-unpublished-topics $TOPICS > $d/rec.log 2>&1; echo "rc(shell)=$? (134 = 128+SIGABRT; python Popen shows -6)"
  grep -E "inject|terminate|what\(\)" $d/rec.log
  python3 -c "import sqlite3,glob;f=glob.glob('$d/bag/*.db3')[0];print('db3 rows:',sqlite3.connect('file:'+f+'?mode=ro',uri=True).execute('select count(*) from messages').fetchone()[0],'| metadata.yaml:',__import__('os').path.exists('$d/bag/metadata.yaml'))"
  [ $what = matrix ] || [ $what = all ] && { echo "### 3. option matrix"; bash $H/matrix.sh; }
  kill $SIM 2>/dev/null; pkill -P $SIM 2>/dev/null
fi
