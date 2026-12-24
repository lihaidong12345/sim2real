#!/usr/bin/env bash
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
# M3 run trace 分析：相位、高度、水平范围
set -u
T="${1:-$ROOT/.scratch/evidence/m3_ring_run1/trace.csv}"
python3 - "$T" <<'EOF'
import sys
import csv
rows = list(csv.DictReader(open(sys.argv[1])))
print("rows:", len(rows))
import collections
ph = collections.Counter(r["phase"] for r in rows)
print("phases:", dict(ph))
alts = [float(r["rel_alt_m"]) for r in rows]
lats = [float(r["lat_deg"]) for r in rows]
lons = [float(r["lon_deg"]) for r in rows]
seqs = sorted({r["mission_seq"] for r in rows})
print(f"rel_alt: first={alts[0]} last={alts[-1]} min={min(alts)} max={max(alts)}")
print(f"lat span: {min(lats):.7f}..{max(lats):.7f}  lon span: {min(lons):.7f}..{max(lons):.7f}")
print("mission_seq values:", seqs)
EOF
