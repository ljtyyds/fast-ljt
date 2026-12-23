#!/bin/bash
source /opt/ros/noetic/setup.bash
rosnode kill -a & sleep 2
terminator -e "cd /home/fast && bash /home/fast/Rofly_Software2/src/start_python.sh"

