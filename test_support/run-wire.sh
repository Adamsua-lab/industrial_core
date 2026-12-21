#!/usr/bin/env bash
set -euo pipefail
s=$(realpath "$(dirname "$0")/../simple_message")
cd "$(dirname "$0")"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
for v in normal bswap float64; do
 flags=''
 if [ "$v" = bswap ]; then flags=-DBYTE_SWAPPING; fi
 if [ "$v" = float64 ]; then flags=-DFLOAT64; fi
 g++ -std=c++17 -I"$s/include" -DSIMPLE_MESSAGE_LINUX $flags -pthread -fsanitize=address,undefined -no-pie -fno-sanitize-recover=all wire.cpp "$s"/src/{,socket/,messages/}*.cpp -o "$tmp/$v"
 "$tmp/$v" | python3 wire.py "$v"
done
