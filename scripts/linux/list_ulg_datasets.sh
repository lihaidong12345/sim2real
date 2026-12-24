#!/usr/bin/env bash
# 列出指定 ulog 的完整数据集与样本数
set -u
U=$(ls -t ~/sim2real/third_party/PX4-Autopilot/build/px4_sitl_default/rootfs/log/*/*.ulg 2>/dev/null | head -1)
echo "ULG=$U"
python3 - "$U" <<'EOF'
import sys
import pyulog
u = pyulog.ULog(sys.argv[1])
items = sorted((d.name, len(d.data["timestamp"])) for d in u.data_list)
for n, c in items:
    print(f"  {c:>8d}  {n}")
print("total:", len(items))
EOF
