#!/bin/bash
log_downloader_sh="/home/fast/Rofly_Software2/src/log_downloader.py"

# mavros
sleep 1
xdotool key Shift+Ctrl+E
sleep 1
xdotool type "python3 "
xdotool type $log_downloader_sh
xdotool key Return
sleep 1

exit

