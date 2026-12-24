#!/usr/bin/env bash
# 编译 CGAL Alpha Wrap CLI(票98 刀A;WSL Ubuntu 24.04,headers-only)。
# 依赖: sudo apt install libcgal-dev libeigen3-dev libboost-dev g++ cmake
set -euo pipefail
cd "$(dirname "$0")"
g++ -O3 -std=c++17 -Wall alpha_wrap_cli.cpp -o alpha_wrap_cli -lgmp -lmpfr
echo "built $(pwd)/alpha_wrap_cli"
