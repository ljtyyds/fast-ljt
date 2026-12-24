#!/usr/bin/env bash
set -eo pipefail
source /home/fast/LJT_software/devel/setup.bash
set -u
mkdir -p "$HOME/LJT_software/results"
out=$(mktemp -d "$HOME/LJT_software/results/shuttle_cpp_$(date +%Y%m%d_%H%M%S)_XXXXXX")
echo "RESULT_DIR=$out"
export ROS_HOME="$out/ros" ROS_MASTER_URI=http://127.0.0.1:21457 ROS_IP=127.0.0.1
unset ROS_HOSTNAME
export ROS_LOG_DIR="$out/ros/log"
export LJT_SHUTTLE_RESULTS="$out"
export PARENT_NET=$(readlink /proc/self/ns/net)

# Isolated loopback-only namespace: real vendor binaries + C++ test harness never touch live master.
exec unshare --user --map-root-user --net bash -seu -o pipefail -- "$out" <<'ISOLATED'
test "$(readlink /proc/self/ns/net)" != "$PARENT_NET"
ip link set lo up
test "$(ip -o link show | cut -d: -f2 | xargs)" = lo
ip -brief addr | tee "$1/network.txt"
mkdir -p "$ROS_HOME"
roscore -p 21457 >"$1/core.log" 2>&1 &
core=$!
cleanup() {
    kill -TERM "$core" 2>/dev/null || true
    wait "$core" || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
for i in {1..25}; do
    if rosparam list >/dev/null 2>&1; then break; fi
    sleep .2
done
rosparam list >/dev/null
timeout 120 /home/fast/LJT_software/devel/lib/ljt_trajectory_demo/test_goal_shuttle_node "$1"
ISOLATED
