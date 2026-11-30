#!/bin/bash
# lab_run.sh <tag> <mode> [extra recorder args...]   (min. repro: record only /rawtest, rawpub publishes malformed payload)
# env RAWTOPIC (default /rawtest) RAWTYPE (default std_msgs/msg/String) RAWPUB_EXTRA (e.g. "tl")
source ~/insight-handheld-3d-mapping/capture/reports/sigabrt/env.sh || exit 99
tag=$1; mode=$2; shift 2
RAWTOPIC=${RAWTOPIC:-/rawtest}; RAWTYPE=${RAWTYPE:-std_msgs/msg/String}
out=$LAB/runs/$tag; rm -rf $out; mkdir -p $out
RECTOPICS=${RECTOPICS:-$RAWTOPIC}
ros2 bag record -o $out/bag -s sqlite3 -b 2147483648 --max-cache-size 268435456 --include-unpublished-topics "$@" $RECTOPICS > $out/rec.log 2>&1 &
rp=$!
sleep 2.5
$LAB/rawpub_build/rawpub $RAWTOPIC $RAWTYPE $mode ${RAWHZ:-10} ${RAWN:-20} $RAWPUB_EXTRA > $out/pub.log 2>&1
sleep 1
if kill -0 $rp 2>/dev/null; then kill -INT $rp; fi
wait $rp; rc=$?
echo "tag=$tag mode=$mode rc=$rc"
grep -m1 "terminate\|what()" $out/rec.log | head -2; grep -c "published" $out/pub.log | sed 's/^/pubs=/'
ls $out/bag 2>/dev/null | tr '\n' ' '; echo
python3 - "$out" <<'P'
import sqlite3,glob,sys
for f in glob.glob(sys.argv[1]+'/bag/*.db3'):
    c=sqlite3.connect('file:%s?mode=ro'%f,uri=True)
    print(f.split('/')[-1],'rows',c.execute('select count(*) from messages').fetchone(),'lens',c.execute('select length(data),count(*) from messages group by 1 limit 5').fetchall())
P
