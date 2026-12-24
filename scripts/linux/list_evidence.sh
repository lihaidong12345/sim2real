#!/usr/bin/env bash
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
for c in gps battery motor; do
  echo "== $c =="
  ls -la --time-style=+%m%d_%H%M "$ROOT/.scratch/evidence/m4f_$c/" 2>/dev/null | grep -vE '^total|^d'
done
