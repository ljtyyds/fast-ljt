#!/bin/bash

# URL="http://192.168.144.50:8080"

# firefox --new-window "$URL" &

# sleep 5

# xdotool search --sync --onlyvisible --class "firefox" key F11

firefox --kiosk "http://192.168.144.50:8080"&
