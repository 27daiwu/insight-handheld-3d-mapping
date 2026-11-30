#!/bin/bash
# watchdog PoC (sandbox): restart the recorder into bag_part2 when it dies; measures the data gap. NOT recommended for production (breaks the single-bag contract).
source ~/insight-handheld-3d-mapping/capture/reports/sigabrt/env.sh || exit 99
d=$LAB/watchdog; rm -rf $d; mkdir -p $d
t0=$(date +%s.%N)
LD_PRELOAD=$LAB/inject_null_take.so SHIM_AT_TAKE=29 timeout -s INT 15 ros2 bag record -o $d/bag_part1 -s sqlite3 --include-unpublished-topics $TOPICS > $d/p1.log 2>&1; rc1=$?
t1=$(date +%s.%N)
timeout -s INT 6 ros2 bag record -o $d/bag_part2 -s sqlite3 --include-unpublished-topics $TOPICS > $d/p2.log 2>&1; rc2=$?
t2=$(date +%s.%N)
echo "part1 rc=$rc1 lived $(echo "$t1-$t0"|bc)s ; part2 rc=$rc2"
grep -m1 "Recording\.\.\." $d/p2.log | cut -c1-90
python3 - <<P
import sqlite3,glob
for n in ('bag_part1','bag_part2'):
    f=glob.glob('$d/%s/*.db3'%n)[0]; c=sqlite3.connect('file:%s?mode=ro'%f,uri=True)
    print(n, c.execute('select count(*),min(timestamp),max(timestamp) from messages').fetchone())
a=sqlite3.connect('file:'+glob.glob('$d/bag_part1/*.db3')[0]+'?mode=ro',uri=True).execute('select max(timestamp) from messages').fetchone()[0]
b=sqlite3.connect('file:'+glob.glob('$d/bag_part2/*.db3')[0]+'?mode=ro',uri=True).execute('select min(timestamp) from messages').fetchone()[0]
print('data gap between last row of part1 and first row of part2: %.2f s'%((b-a)/1e9))
P
