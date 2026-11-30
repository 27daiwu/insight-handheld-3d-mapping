#!/bin/bash
# matrix.sh: run the production recorder command + fault injection (NULL sample #29) under different options.
source ~/insight-handheld-3d-mapping/capture/reports/sigabrt/env.sh || exit 99
AT=${AT:-29}
run() { # tag, extra args...
  tag=$1; shift; d=$LAB/matrix/$tag; rm -rf $d; mkdir -p $d
  python3 - "$d" "$AT" "$@" <<'P'
import subprocess,sys,os,sqlite3,glob,re
d,at,*extra=sys.argv[1:]
topics=os.environ['TOPICS'].split()
cmd=['ros2','bag','record','-o',d+'/bag','-s','sqlite3','-b','2147483648','--include-unpublished-topics']
if not any(e=='--max-cache-size' for e in extra): cmd+=['--max-cache-size','268435456']
cmd+=extra+topics
env=dict(os.environ,LD_PRELOAD=os.environ['LAB']+'/inject_null_take.so',SHIM_AT_TAKE=at)
import signal,time
p=subprocess.Popen(cmd,env=env,stdout=open(d+'/rec.log','w'),stderr=subprocess.STDOUT)
try: rc=p.wait(timeout=7)
except subprocess.TimeoutExpired:
    p.send_signal(signal.SIGINT); rc=p.wait(timeout=30)
log=open(d+'/rec.log').read()
rows=None
for f in glob.glob(d+'/bag/*.db3'):
    c=sqlite3.connect('file:%s?mode=ro'%f,uri=True); rows=(rows or 0)+c.execute('select count(*) from messages').fetchone()[0]
print(f"{os.path.basename(d):28s} rc={rc:4d} terminate={'terminate called' in log} sqlite1299={'1299' in log} rows={rows} metadata={os.path.exists(d+'/bag/metadata.yaml')}")
if rc not in (0,-6): print('   tail:',log.strip().splitlines()[-1][:160])
P
}
run default
run resilient --storage-preset-profile resilient
printf 'max_bytes_per_file: 0\n' > $LAB/sc.yaml
run cache_0 --max-cache-size 0
run cache_1MB --max-cache-size 1048576
run cache_64k --max-cache-size 65536
run snapshot --snapshot-mode
run compression_file --compression-mode file --compression-format zstd
run compression_msg --compression-mode message --compression-format zstd
run mcap -s mcap 2>&1 | tail -2
