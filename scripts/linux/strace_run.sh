#!/usr/bin/env bash
# 对泄漏中的 gz 服务端(ruby)做 12s strace 直方图（sudo 附加，INT 优雅收尾）
RP=$(pgrep -x ruby | head -1)
echo "ruby=$RP"
[ -n "$RP" ] || exit 1
sudo strace -c -f -p "$RP" -o /tmp/strace_sum.txt 2>/tmp/strace_err.txt &
SPID=$!
sleep 12
sudo kill -INT "$SPID" 2>/dev/null
sleep 3
echo "=== stderr ==="
tail -3 /tmp/strace_err.txt
echo "=== summary ==="
head -30 /tmp/strace_sum.txt 2>/dev/null || echo "(no output file)"
sudo cp /tmp/strace_sum.txt /home/dev/sim2real/m2b_bisect/strace_summary.txt 2>/dev/null
echo "STRACE_DONE"
