#!/usr/bin/env bash
# 解析 deep_probe threads.log：按线程汇总 CPU、状态、wchan
# 用法: bash analyze_threads.sh <threads.log>
LOG=${1:?threads.log}
grep -v '^---' "$LOG" | awk '
{
  tid=""; comm=""; state=""; cpu=0; wchan="";
  for (i = 1; i <= NF; i++) {
    if ($i ~ /^tid=/)      { tid = substr($i, 5) }
    else if ($i ~ /^comm=/){ comm = substr($i, 6) }
    else if ($i ~ /^state=/){ state = substr($i, 7) }
    else if ($i ~ /^utime=/){ u = substr($i, 7) }
    else if ($i ~ /^stime=/){ s = substr($i, 7) }
    else if ($i ~ /^wchan=/){ wchan = substr($i, 7) }
  }
  cpu = u + s
  if (cpu > last[tid]) { last[tid] = cpu; cinfo[tid] = comm; sinfo[tid] = state; winfo[tid] = wchan }
}
END {
  for (t in last) printf "%6d %-16s state=%s cpu_ticks=%-8s wchan=%s\n", t, cinfo[t], sinfo[t], last[t], winfo[t]
}' | sort -t= -k4 -rn | head -15
