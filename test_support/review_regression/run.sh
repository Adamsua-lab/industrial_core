#!/usr/bin/env bash
set -euo pipefail
if [[ $# != 1 ]]; then echo "Usage: bash run.sh /path/to/industrial_core" >&2; exit 2; fi
root=$(realpath "$1")
here=$(cd "$(dirname "$0")" && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cd "$root"
g++ -std=c++17 -DSIMPLE_MESSAGE_LINUX -pthread -fsanitize=undefined -fno-sanitize-recover=all -Isimple_message/include "$here/transport.cpp" simple_message/src/{message_handler,smpl_msg_connection,simple_message,byte_array,joint_data,joint_traj_pt,messages/joint_message,messages/joint_traj_pt_message,socket/tcp_socket,socket/simple_socket}.cpp -o "$tmp/probe"
"$tmp/probe"
cd "$tmp"
python3 "$here/check_helpers.py" "$root"
