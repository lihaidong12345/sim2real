#!/usr/bin/env bash
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
F=/home/dev/sim2real/m4f_ev/px4_in.fifo
L="$ROOT/.scratch/evidence/m4f_gps/px4.log"
echo 'param show EKF2_GPS_CTRL' > "$F"
sleep 3
echo 'commander check' > "$F"
sleep 6
echo "== EKF2_GPS_CTRL =="
grep -a 'EKF2_GPS_CTRL' "$L" | tr -d '\000-\010\013\014\016-\037' | grep -av 'pxh> ' | tail -3
echo "== warnings =="
grep -a 'WARN' "$L" | tr -d '\000-\010\013\014\016-\037' | grep -av 'pxh>' | sort | uniq -c | sort -rn | head -8
echo "== preflight lines =="
grep -a 'Preflight' "$L" | tr -d '\000-\010\013\014\016-\037' | grep -av 'pxh>' | sort | uniq -c | sort -rn | head -6
