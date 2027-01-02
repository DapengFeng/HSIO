#!/usr/bin/env bash
# Copyright 2026 HSIO contributors
# Only manage the ROS processes that this test starts, on a local namespace.
set -euo pipefail
api=$1
node=$2
driver=$3
work=$(mktemp -d)
export ROS_HOME="$work" ROS_LOG_DIR="$work/log"
mkdir -p "$ROS_LOG_DIR"
cleanup() {
    rc=$?
    trap - EXIT
    for child in "${node_pid:-}" "${master_pid:-}"; do
        if [[ -n "$child" ]]; then
            kill -TERM "$child" 2>/dev/null || true
            wait "$child" 2>/dev/null || true
        fi
    done
    if (( rc != 0 )); then
        echo "ROS test logs in $work" >&2
        tail -30 "$work"/*.log >&2 || true
    fi
    exit "$rc"
}
trap cleanup EXIT
ns="/hsio_check_$$"
if [[ "$api" == 1 ]]; then
    port=$((21000 + $$ % 9000))
    unset ROS_HOSTNAME
    export ROS_MASTER_URI="http://127.0.0.1:$port"
    export ROS_IP=127.0.0.1 ROS_NAMESPACE="$ns"
    roscore -p "$port" >"$work/master.log" 2>&1 &
    master_pid=$!
    for _ in {1..120}; do
        kill -0 "$master_pid" || exit 1
        if (echo >"/dev/tcp/127.0.0.1/$port") 2>/dev/null; then break; fi
        sleep 0.1
    done
    kill -0 "$master_pid"
    "$node" >"$work/node.log" 2>&1 &
    node_pid=$!
    "$driver"
elif [[ "$api" == 2 ]]; then
    unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export ROS_DOMAIN_ID=$((20 + $$ % 70))
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces><AllowMulticast>false</AllowMulticast></General></Domain></CycloneDDS>'
    "$node" --ros-args -r "__ns:=$ns" >"$work/node.log" 2>&1 &
    node_pid=$!
    "$driver" --ros-args -r "__ns:=$ns"
else
    exit 2
fi
kill -0 "$node_pid"
