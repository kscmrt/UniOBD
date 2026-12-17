#!/bin/sh
# Build the TCP simulator (Windows) with Zig's C compiler: sh test/sim/build.sh
set -e
cd "$(dirname "$0")/../.."
PY="${PYTHON:-python}"
mkdir -p build-host
"$PY" -m ziglang cc -std=c11 -O2 -Wall -Wextra -Werror \
    -Icomponents/elmcore/include -Icomponents/elmcore -Itest/common \
    components/elmcore/elm.c components/elmcore/elm_can.c components/elmcore/elm_kline.c components/elmcore/elm_kw1281.c components/elmcore/elm_j1850.c test/sim/obdsim.c test/common/kwecu.c \
    -lws2_32 -lwinmm -o "${OUT:-build-host/obdsim.exe}"
echo "built ${OUT:-build-host/obdsim.exe}"
