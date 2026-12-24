#!/usr/bin/env bash
set -u
P=$HOME/sim2real/third_party/PX4-Autopilot
FD="$P/src/modules/commander/failure_detector"
echo "== _motor_stop_mask usage in FailureInjector =="
grep -n "_motor_stop_mask\|test_motor\|publish" "$FD/FailureInjector.cpp" "$FD/FailureInjector.hpp" | head -20
echo "== who consumes test_motor topic =="
grep -rln "test_motor_s\|test_motor" "$P/src/modules/simulation/" 2>/dev/null | head -5
echo "== GzBridge test_motor? =="
grep -n "test_motor" "$P/src/modules/simulation/gz_bridge/GzBridge.cpp" "$P/src/modules/simulation/gz_bridge/GzBridge.hpp" 2>/dev/null | head -10
