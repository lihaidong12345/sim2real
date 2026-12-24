#!/usr/bin/env bash
ps aux | grep -aiE 'gz|ruby|px4|mavsdk' | grep -v grep | awk '{printf "%s %s %s %s %s\n", $2, $9, $11, $12, $13}' | head -20
