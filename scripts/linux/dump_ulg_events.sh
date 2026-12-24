#!/usr/bin/env bash
# dump ulog 事件流（PX4 event 文本）——找 EKF2 不启动的具体原因
set -u
M3_ULG=$(ls -t ~/sim2real/third_party/PX4-Autopilot/build/px4_sitl_default/rootfs/log/*/*.ulg 2>/dev/null | head -1)
python3 - "$M3_ULG" <<'EOF'
import sys
import pyulog

u = pyulog.ULog(sys.argv[1])
# 事件文本在 logged_messages / event 里
for d in u.data_list:
    if d.name in ("event", "logged_messages"):
        print(f"--- {d.name} ({len(d.data['timestamp'])} 条) ---")
        if d.name == "event":
            for i in range(min(len(d.data["timestamp"]), 200)):
                try:
                    msg = d.data["message"][i].tobytes().decode(errors="ignore").strip("\x00")
                    if msg:
                        print(f"  t={d.data['timestamp'][i]/1e6:.1f}s {msg}")
                except Exception:
                    pass
        else:
            for i in range(min(len(d.data["timestamp"]), 100)):
                try:
                    msg = d.data["message"][i].tobytes().decode(errors="ignore").strip("\x00")
                    if msg:
                        print(f"  t={d.data['timestamp'][i]/1e6:.1f}s {msg}")
                except Exception:
                    pass
EOF
