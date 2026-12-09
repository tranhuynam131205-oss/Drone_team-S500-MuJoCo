#!/bin/bash
# ============================================================
#  run.sh — build + chay simulator.
#
#  Dung:
#     ./run.sh                                 (main.c + ../../models/S500_test.xml)
#     ./run.sh ../../models/S500_test.xml      (doi model)
# ============================================================
set -e
cd "$(dirname "$0")"

SRC="main.c"
MODEL="../../models/S500_test.xml"

for arg in "$@"; do
  case "$arg" in
    *.c|*.cpp|*.cc)   SRC="$arg" ;;
    *.xml|*.mjb)      MODEL="$arg" ;;
    *) echo "Khong hieu tham so: $arg"; exit 1 ;;
  esac
done

./build.sh "$SRC"

"./${SRC%.*}" "$MODEL"
