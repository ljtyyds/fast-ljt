#!/usr/bin/env bash
set -eo pipefail
source /home/fast/LJT_software/devel/setup.bash
set -u
shape=${1:-line}
case "$shape" in line|circle|eight|integration|dropout|shuttle) ;; *) echo "Expected line, circle, eight, integration, dropout or shuttle" >&2; exit 2;; esac
mkdir -p "$HOME/LJT_software/results"
out=$(mktemp -d "$HOME/LJT_software/results/${shape}_$(date +%Y%m%d_%H%M%S)_XXXXXX")
echo "RESULT_DIR=$out"
export ROS_HOME="$out/ros" ROS_MASTER_URI=http://127.0.0.1:21457 ROS_IP=127.0.0.1
unset ROS_HOSTNAME
export MPLCONFIGDIR="$out/mpl" ROS_LOG_DIR="$out/ros/log"
export PYTHONDONTWRITEBYTECODE=1
export LJT_SHUTTLE_RESULTS="$out"
export PARENT_NET=$(readlink /proc/self/ns/net)
# The ROS master, vendor binary and simulated endpoints share only loopback.
exec unshare --user --map-root-user --net bash -seu -o pipefail -- "$shape" "$out" <<'ISOLATED'
test "$(readlink /proc/self/ns/net)" != "$PARENT_NET"
ip link set lo up
test "$(ip -o link show | cut -d: -f2 | xargs)" = lo
ip -brief addr | tee "$2/network.txt"
mkdir -p "$ROS_HOME"
roscore -p 21457 >"$2/core.log" 2>&1 &
core=$!
ctrl=''
cleanup() {
    if [[ -n "$ctrl" ]]; then kill -TERM "$ctrl" 2>/dev/null || true; wait "$ctrl" || true; fi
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
if [[ $1 == shuttle ]]; then
    timeout 120 python3 /home/fast/LJT_software/src/ljt_trajectory_demo/scripts/test_goal_shuttle.py "$2"
    exit
fi
/home/fast/Rofly_Software2/devel/lib/posctrl/posctrl_node \
    __name:=ljt_test_controller /mavros/state:=/ljt_sim/state \
    /Odometry_imu:=/ljt_sim/odom /planner_state:=/ljt_sim/heartbeat \
    /setpoints_cmd:=/ljt_sim/reference /ctrl_state:=/ljt_sim/ctrl \
    /mavros/setpoint_raw/local:=/ljt_sim/target >"$2/ctrl.log" 2>&1 &
ctrl=$!
case "$1" in
    integration|dropout) timeout 42 rosrun ljt_trajectory_demo test_line.py "$2" "$1" ;;
    *) timeout 45 rosrun ljt_trajectory_demo sim.py "$1" "$2" ;;
esac
ISOLATED
