#!/bin/sh
# Build and run elmcore host tests with Zig's C compiler (pip install ziglang).
set -e
cd "$(dirname "$0")/../.."
PY="${PYTHON:-python}"
mkdir -p build-host
"$PY" -m ziglang cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined \
    -Icomponents/elmcore/include -Icomponents/elmcore -Itest/common \
    components/elmcore/elm.c components/elmcore/elm_can.c components/elmcore/elm_kline.c components/elmcore/elm_kw1281.c components/elmcore/elm_j1850.c components/elmcore/elm_stn.c test/host/test_elm.c test/common/kwecu.c \
    -o build-host/test_elm.exe
./build-host/test_elm.exe
