#!/usr/bin/env bash
# C14 深探针：对 gz 服务端(ruby)做线程级取证 + 系统 UDP 计数器。
# 用法: bash deep_probe.sh <秒数> <输出目录>
# 每 2s: 各线程 CPU 增量（找烧 CPU 的线程）、wchan、线程名
# 每 5s: /proc/net/snmp 的 Udp 段（InDatagrams/InErrors 增速 → 是否有包风暴）
set -u
DUR=${1:?dur}
OUT=${2:?outdir}
mkdir -p "$OUT"

RP=$(pgrep -x ruby | head -1)
[ -n "$RP" ] || { echo "no ruby process"; exit 1; }
echo "[i] probing ruby pid=$RP for ${DUR}s -> $OUT"

prev_file="$OUT/.prev"
: > "$OUT/threads.log"
: > "$OUT/udp.log"
PREV_TOTAL=0

for i in $(seq 1 $((DUR / 2))); do
  ts=$(date +%H:%M:%S)
  # 每线程 CPU tick + wchan + comm
  while read -r tid; do
    stat="/proc/$RP/task/$tid/stat"
    [ -r "$stat" ] || continue
    set -- $(cat "$stat")
    utime=$14; stime=$15; state=$3
    wchan=$(cat "/proc/$RP/task/$tid/wchan" 2>/dev/null)
    comm=$(cat "/proc/$RP/task/$tid/comm" 2>/dev/null)
    echo "$ts tid=$tid comm=$comm state=$state utime=$utime stime=$stime wchan=$wchan" >> "$OUT/threads.log"
  done < <(ls "/proc/$RP/task" 2>/dev/null)
  echo "---" >> "$OUT/threads.log"

  # UDP 计数器快照
  grep -A1 '^Udp:' /proc/net/snmp | tail -1 | awk -v t="$ts" '{print t" Udp InDatagrams="$2" InErrors="$4" RcvbufErrors="$6}' >> "$OUT/udp.log"
  grep -A1 '^Ip:' /proc/net/snmp | tail -1 | awk -v t="$ts" '{print t" Ip InReceives="$2" InDiscards="$5}' >> "$OUT/udp.log"
  sleep 2
done

# 结束时：线程 CPU 排序总览（who burned the most）
ps -L -p "$RP" -o tid,comm,time,pcpu --sort=-time | head -20 > "$OUT/thread_time_final.txt"
echo "PROBE_DONE $OUT"
