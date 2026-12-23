#!/usr/bin/env bash
set -eo pipefail
cd /home/fast/LJT_software
source devel/setup.bash
cd src/ljt_trajectory_demo
export PYTHONDONTWRITEBYTECODE=1
action=${1:-start}
if (( $# )); then shift; fi
case "$action" in
  boot) exec python3 scripts/boot_shuttle.py ;;
  start) python3 scripts/boot_shuttle.py --if-needed
         python3 scripts/goal_source_switch.py demo
         exec python3 scripts/goal_shuttle.py "$@" ;;
  console) exec python3 scripts/goal_shuttle.py "$@" ;;
  status|restore|demo) exec python3 scripts/goal_source_switch.py "$action" ;;
  watch) exec python3 scripts/height_watch.py ;;
  test) exec bash run_sim.sh shuttle ;;
  *) echo 'boot | start | console | status | watch | restore | test'; exit 2 ;;
esac
