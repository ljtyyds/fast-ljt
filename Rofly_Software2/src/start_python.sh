#!/bin/bash
rofly_start_sh="/home/fast/Rofly_Software2/src/rofly_start_parallel.py"

# mavros
sleep 1
xdotool key Shift+Ctrl+E
sleep 1
xdotool type "python3 "
xdotool type $rofly_start_sh
xdotool key Return
sleep 1

exit
