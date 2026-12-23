#!/usr/bin/env bash
set -eo pipefail
cd /home/fast/LJT_software
source devel/setup.bash
cd src/ljt_trajectory_demo
export PYTHONDONTWRITEBYTECODE=1
action=${1:-go}
if (( $# )); then shift; fi
case "$action" in
  go) exec python3 scripts/goal_shuttle.py go "$@" ;;
  console|start) exec python3 scripts/goal_shuttle.py console "$@" ;;
  preview) exec python3 scripts/goal_shuttle.py preview "$@" ;;
  status|restore|demo) exec python3 scripts/goal_source_switch.py "$action" ;;
  watch) exec python3 scripts/height_watch.py ;;
  test) exec bash run_sim.sh shuttle ;;
  boot) exec python3 scripts/boot_shuttle.py ;;
  *) echo '用法: shuttle.sh [go [米] [次数] [body|world] | console | preview | status | watch | restore | test]'; exit 2 ;;
esac
