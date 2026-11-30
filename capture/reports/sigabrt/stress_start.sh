#!/bin/bash
# stress_start.sh N SECS [extra recorder args]: start the exact production command N times against the running sim; report rc/terminate counts
source ~/insight-handheld-3d-mapping/capture/reports/sigabrt/env.sh || exit 99
N=${1:-10}; S=${2:-4}; shift 2
mkdir -p $LAB/stress; fails=0
for i in $(seq 1 $N); do
  d=$LAB/stress/r$i; rm -rf $d; mkdir -p $d
  timeout -s INT $S ros2 bag record -o $d/bag -s sqlite3 -b 2147483648 --max-cache-size 268435456 --include-unpublished-topics "$@" $TOPICS > $d/rec.log 2>&1; rc=$?
  t=$(grep -c "terminate called" $d/rec.log); echo "run $i rc=$rc terminate=$t"
  [ "$t" != 0 ] && fails=$((fails+1))
  rm -f $d/bag/*.db3
done
echo "FAILS=$fails/$N"
