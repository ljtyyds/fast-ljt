#!/usr/bin/env bash
set -eo pipefail
source /home/fast/LJT_software/devel/setup.bash
BIN=/home/fast/LJT_software/devel/lib/ljt_trajectory_demo/goal_shuttle_node
action=${1:-go}
if (( $# )); then shift; fi
case "$action" in
  go|console|start|preview|status|watch|restore)
    exec "$BIN" "$action" "$@"
    ;;
  test)
    exec bash /home/fast/LJT_software/src/ljt_trajectory_demo/run_sim.sh
    ;;
  *)
    echo '用法: shuttle.sh [go [米(0.5~1.0)] [次数] [body|world] | console | preview | status | watch | restore | test]'
    exit 2
    ;;
esac
