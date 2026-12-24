#!/usr/bin/env bash
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
# C14 bisect 证据回拷（小文件；px4.log/gz.log 大文件留在 ext4）
EV=/home/dev/sim2real/m2b_bisect
DEST="$ROOT/.scratch/evidence/c14_bisect"
mkdir -p "$DEST"
for d in "$EV"/*/; do
  n=$(basename "$d")
  mkdir -p "$DEST/$n"
  for f in forensics.csv smaps.csv udp_sockets.txt fd_kinds.txt ros_nodes.txt avail.log gz.log ps_top.txt ps_top_end.txt; do
    [ -f "$d/$f" ] && cp "$d/$f" "$DEST/$n/"
  done
done
[ -f "$EV/strace_summary.txt" ] && cp "$EV/strace_summary.txt" "$DEST/"
echo "--- copied ---"
du -sh "$DEST"
ls "$DEST"
