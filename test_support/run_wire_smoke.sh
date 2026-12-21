#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
for variant in normal bswap float64; do
 flags=''
 [ "$variant" != bswap ] || flags=-DBYTE_SWAPPING
 [ "$variant" != float64 ] || flags=-DFLOAT64
 g++ -std=c++17 -DSIMPLE_MESSAGE_LINUX $flags -fsanitize=undefined -fno-sanitize-recover=all -I simple_message/include test_support/wire_smoke.cpp simple_message/src/byte_array.cpp simple_message/src/simple_message.cpp simple_message/src/smpl_msg_connection.cpp simple_message/src/socket/simple_socket.cpp -o "$out/$variant"
 "$out/$variant"
done
